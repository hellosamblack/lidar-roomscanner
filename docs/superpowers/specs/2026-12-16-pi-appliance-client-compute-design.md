# Standalone Pi-hosted web appliance — browser WASM/WebGPU compute and RTX 4080 distilled ML priors

**Status:** Specced (priority/later)
**Date:** 2026-12-16
**Issues:** #231 (standalone Pi web appliance + browser WASM/WebGPU compute + distilled ML priors)
**Related:** #191 (Pi 3 bridge node), #217 (bounded transport queues), #226/#227/#228 (Pi webcam datastream & capture bundles), #112 (relocalization), #117 (RTX 4080 offload hardware), #132/#133 (offline 2DGS/3DGS program), #230 (`STSW-IMG056` C11 transform `1.8.0`)

## 1. Goal and architectural reframe

Today the scanner rig (`STM32H563ZI` + `VL53L9CX` + `LSM6DSV16X` + Raspberry Pi 3 bridge) requires `roomscanner-dev` (x86 + CUDA Open3D server) to be running even to view a live point cloud or build a live room map. Worse, centralizing compute on the server created the two dominant performance failure modes documented in `AGENTS.md` and `2026-08-27-rust-migration-feasibility.md`:

1. **Server-to-browser mesh bandwidth & head-of-line queueing (`BUG-061`, #190, #217):** shipping 735k-vertex / `38 MB` (up to `180 MB` in Detailed mode) extracted meshes over WebSockets to every connected client.
2. **CPython GIL starvation (`BUG-052`):** Open3D C++ raycast, NNS, and mesh preparation blocking the async server loop (`20.1%` unschedulable wall time on CUDA:0).

**Reframe:** Invert where compute lives. Make the **Raspberry Pi bridge node a standalone, zero-compute HTTPS appliance** (static asset server + `latest-wins` `RSCN` packet relay + capture/artifact file store), execute the live ToF transform and TSDF SLAM **on the client device's own CPU and GPU in the browser (`WebAssembly` + `WebGPU`)**, and allow any capable client (or an offline helper on the owner's **12 GB RTX 4080**) to save computed `.glb` meshes and `.spz` Gaussian splats **back onto the Pi** so lightweight devices (phones, tablets) can open the Pi's webpage and inspect finished 3D rooms with zero server running.

## 2. Hardware & bandwidth envelope (measured link and frame sizes; estimated compute)

> **Correction (2026-12-16):** the Pi daemon load (`<10%` of one core, `<40 MB`), the browser transform
> time (`~2–4 ms`) and the WebGPU SLAM time (`~1–3 ms`) are **estimates, not measurements**. Nothing has
> run in a browser or on the Pi yet; Stage P0 and the P1 coexistence gate exist to replace them.

From `2026-08-17-pi3-bridge-node-design.md`, `2026-08-27-rust-migration-feasibility.md`, and `2026-08-28-pi-bridge-webcam-datastream-design.md`:

- **Pi 3 Model B (`BCM2837`, 4× Cortex-A53 @ 1.2 GHz, 1 GB RAM, `wlan0` 72.2 Mbps @ −46 dBm):** too small for on-device TSDF/3DGS, **plenty** for static HTTPS + UDP→WebSocket packet relay + sequential disk writes (`<10%` of one A53 core, `<40 MB` RSS).
- **Wire rate (Pi → Browser):** raw `RSCN` (`RAW_3DMD` 14,842 B + IMU/env streams 9–13 at 30 Hz, plus periodic 2,332 B `CALIB`) is **~450–500 KB/s (~4 Mbps)** — **~18–20× smaller** than streaming extracted server meshes, and bounded per client via `latest-wins` frame slotting (#217).
- **Per-frame client compute size:** a `54×42` ToF frame has only **2,268 zones**.
  - `vl53l9-transform-c` (`1.5.0` or #230's `1.8.0`) is **15–22 files of pure portable C11 (`-lm` only)**; native x86 takes `1.3 ms/frame` and an unvectorized 250 MHz Cortex-M33 took `38 ms`, bounding Emscripten `WASM + SIMD128` in a browser Web Worker to **~2–4 ms/frame** on modern laptop/mobile CPUs.
  - Shipped SLAM (`Mapper.step`) is **SFLP IMU rotation prior + 2,268-ray TSDF raycast + 3×3 linear point-to-plane translation normal equations + hashed TSDF voxel update** — parallelizable across 36 WebGPU workgroups of 64 threads (`~1–3 ms/frame`), keeping vertices **zero-copy in client GPU buffers** for Three.js rendering.
  - **That summary is the tracking core only.** The shipped pipeline also applies bounded-authority barometer Z (`Mapper._apply_baro_z`, with outlier rejection), the accelerometer ZUPT + coherence veto (`slam/motion.py`, BUG-067) and magnetometer yaw fusion (`docs/yaw-fusion.md`). A port without them is not comparable to the Python baseline, so Stage P0 must either port them or disable them in **both** arms before applying the 10% drift criterion.
- **ML training / baking hardware:** owner's **i9-13900H + RTX 4080 (12 GB VRAM)** (`2026-08-19-slam-distributed-gpu-design.md`), well suited to (a) distilling compact `2M–15M`-parameter (`5–25 MB` FP16 `.onnx`) models for **ONNX Runtime Web (`ort-web` WebGPU execution provider)** and (b) running full `2M–3M`-splat `2DGS` / `MapAnything` reconstructions that OOM an 8 GiB card.

## 3. Hard platform constraint — Browser Secure Context (`https://`)

Browsers expose `navigator.gpu` (**WebGPU**) and multi-threaded `SharedArrayBuffer` WASM **only inside a Secure Context** (`https://` or `http://localhost`). Accessing `http://roomscanner.local` over plain LAN HTTP disables WebGPU in Chrome, Safari, and Edge.

- **Mandatory Stage P1 design requirement:** the Pi appliance serves HTTPS (`mkcert` local root CA installed once on client devices, or Tailscale HTTPS certificate when on tailnet), with `Cross-Origin-Opener-Policy: same-origin` and `Cross-Origin-Embedder-Policy: require-corp` headers enabled for WASM SIMD/threads. Plain HTTP redirects or degrades gracefully to view-only WebGL playback of saved `.glb`/`.spz` artifacts.

## 4. Where ML belongs vs. where classical WebGPU math wins

A core architectural invariant of this program is **never replacing fast, exact physics with an approximate neural network**:

| Pipeline stage | Mechanism | Why |
| --- | --- | --- |
| `RAW_3DMD` → Depth / IR / Confidence | **Classical C11 in WASM (`vl53l9-transform-c`)** | Factory OTP calibration + TNR + #230 pile-up/homogenizer is exact, 2–4 ms, zero training drift. |
| Inter-frame 3-DoF tracking & TSDF fusion | **Classical WGSL WebGPU compute shaders** | Hardware SFLP quaternion + 3×3 point-to-plane linear solve on 2,268 rays is ~2 ms, zero hallucination, and generalizes to every room. End-to-end neural odometry on 54×42 ToF is explicitly **out of scope**. |
| **ML Module M1:** Guided metric depth super-resolution (`54×42 → 256×192+`) | **RTX 4080 distilled FP16 ONNX → Browser `ort-web` WebGPU** | High-ROI ML fit: fuses coarse *true-metric* 54×42 ToF depth with sharp 720p Pi-webcam RGB edges (#226/#228) or multi-frame IR/depth bursts, trained on synthetic indoor RGB-D (Hypersim / ScanNet++ degraded to VL53L9CX optics/noise) + `Depth-Anything-3` teacher distillation. Sharpens furniture/doorframes before TSDF integration while preserving ToF metric scale. |
| **ML Module M2:** Place-recognition / loop-closure descriptor | **RTX 4080 contrastive CNN/PointNet (`<2 MB` ONNX) → Browser WebGPU @ 1–2 Hz** | Solves #112 where hand-crafted ORB on 54×42 IR failed: embeds flat-fielded IR + depth patches into a compact global descriptor for pose-graph loop-closure candidate detection. **Prior evidence is against the IR half:** ORB on this sensor's IR measured at the chance floor, and a static scene loses ~70% of correspondences per second to temporal noise (`2026-08-19-slam-relocalization-design.md`), so a learned descriptor must first pass that spec's revisit-vs-unrelated AUC test. |
| **ML Module M3:** Offline photorealistic `2DGS` / `MapAnything` baking | **RTX 4080 client / local worker pulling `GET /api/captures/<id>` from Pi** | Runs `MapAnything` / depth-regularized `gsplat` `2DGS` (#132/#133) on the 12 GB 4080 and `PUT`s compressed `.spz` (`~6–10 MB`, ~10× smaller than `.ply`) + `.glb` back to the Pi for instant viewing on any device. |

## 5. Staged execution plan (hard gates between stages)

### Stage P0 — Hardware-free browser WASM + WebGPU spike (on `localhost` against `.bin` replay)

Before touching the Pi image:
1. Compile `vl53l9-transform-c` (`VL53L9_TRANSFORM_LIGHT=0`) to `.wasm` via Emscripten; verify per-pixel float32 agreement against Python ctypes `roomscan_transform` on the committed 3-frame golden fixture and `roomSweepFull20260730.bin`.
2. Build a standalone browser replay harness loading a `.bin` capture into a Web Worker (RSCN decode + WASM transform) feeding a WebGPU WGSL hashed-TSDF + 3×3 IMU-translation ICP pipeline rendered zero-copy in Three.js.
3. Measure frame time (`ms/frame` p50/p95) and trajectory accuracy (`slam_ensemble`-equivalent endpoints on `imuTranslationError.bin` and `coffeeRoomCircuitNoMnt.bin`) against the Python/Open3D baseline.

### Stage P1 — Standalone Pi HTTPS appliance + artifact round-trip

Gated on Stage P0 passing:
1. Lightweight daemon on the Pi (`roomscan-appliance`, Go/Rust or bounded async Python) alongside `pi-bridge` (#191) and `roomscan-cam` (#226):
   - Serves static web app over HTTPS (`mkcert` / Tailscale TLS + COOP/COEP headers).
   - Terminates/relays scanner `RSCN` UDP frames (`172.31.100.20:5000`) to browser `/ws-raw` subscribers using a single-slot **latest-wins** ring per client + `get_write_buffer_size()`-equivalent byte cap (#217) — a slow phone never queues historical frames or backpressures recording.
   - Autonomous local `.bin` capture recording on the Pi (start/stop via lightweight REST/UI even if the browser tab disconnects mid-sweep), converging with #227's atomic capture-bundle manifest.
   - Artifact persistence API (`GET /api/captures`, `GET /api/captures/<id>/raw.bin`, `PUT /api/captures/<id>/artifacts/<name>.{glb,spz,json}` with atomic temp-file rename and SD/USB disk-headroom guard).
2. Coexistence gate on the real Pi 3: 5-minute simultaneous scanner streaming + local `.bin` recording + 2 connected WebGPU browser clients + optional Stage A webcam stream (#226) with **0% added scanner packet loss**, Pi CPU `<40%` total, no thermal throttling, and far-side browser canvas latency `p95 ≤ 150 ms` (`AGENTS.md` far-side pixel rule).

### Stage P2 — RTX 4080 distilled ML modules (independently gated)

Gated on Stage P0/P1 (and #228 camera extrinsics for RGB-guided M1; IR+depth-only burst super-res and M2 descriptor require no camera):
1. **M1 (Depth super-res):** train/distill on RTX 4080, export FP16 ONNX, benchmark in browser `ort-web` WebGPU (`≤15 ms/frame` inference budget; wall-plane flatness must not bow vs raw 54×42 ToF, and edge Chamfer distance against Scaniverse ground truth `tof-scan-diagnosis` must improve).
2. **M2 (Loop-closure descriptor):** evaluate precision@recall on revisited room captures at `100%` precision gate (zero false loop closures) before wiring into client pose-graph optimization.
3. **M3 (4080 `.spz` + `.glb` bake & upload):** one-command / browser-triggered fetch from Pi → 12 GB RTX 4080 `2DGS` build → `.spz` + `.glb` upload back to Pi → verified 60 fps playback on a mobile/laptop browser served directly from the Pi while `roomscanner-dev` is powered off.

## 6. Kill criteria

- **Stage P0 (in-browser WebGPU SLAM) killed** if WGSL hashed-TSDF + WASM transform cannot sustain `≥25 fps` (`≤40 ms` p95) on the owner's primary client laptop/browser or fails to match Python/Open3D trajectory drift within `10%` on `imuTranslationError.bin` and `coffeeRoomCircuitNoMnt.bin`. If P0's SLAM half fails while WASM transform passes, narrow P1 to live raw-cloud preview + Pi capture storage + M3 offline RTX 4080 bake-and-save.
- **Stage P1 (Pi 3 hosting) escalated to Pi 4/5 or killed** if the Pi 3's single shared USB2/Wi-Fi bus or 1 GB RAM cannot serve TLS WebSockets + `.bin` disk writes without inducing scanner frame drops or thermal throttling during the 5-minute coexistence gate.
- **Stage P2 M1 (depth super-res) killed** if the distilled ONNX model introduces metric scale bias / bowed walls (>1.5% dimensional error vs raw ToF TSDF) or exceeds client WebGPU frame budget without improving `splat_compare` / `tof-scan-diagnosis` surface error.
- **Stage P2 M2 (learned loop closure) killed** if revisit-vs-unrelated AUC is below 0.8 on the relocalization spec's control-arm protocol (run before any training investment beyond a spike), or if any false-positive loop closure survives thresholding on multi-room / repetitive-corner captures.
