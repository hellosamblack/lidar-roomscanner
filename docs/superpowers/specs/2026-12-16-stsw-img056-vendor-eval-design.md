# STSW-IMG056 vendor drop evaluation — transform 1.8.0 homogenizer/pile-up and VL53L9 driver 1.1.3

**Status:** Specced (priority/next)
**Date:** 2026-12-16
**Issues:** #230 (evaluate STSW-IMG056 transform 1.8.0 + VL53L9 driver 1.1.3 / patch v0.181)
**Related:** #231 (browser WASM transform target), `docs/transform-streams.md` (1.3.1 → 1.5.0 upgrade gate), `docs/deprojector-validation.md` (`ZAPC` confidence divisor root cause)

## Audit baseline — what `STSW-IMG056` is and is not

`firmware/vendor/stsw-img056/STSW-IMG056.zip` (`tof_lab_v1.0.1`, Dec 2026; read-only reference, never edited in place) ships **ST ToF Lab**, a single-sensor desktop evaluation GUI (`PySide6` + `PyQtGraph` `GLViewWidget`, with ST headers noting AI-generated application/wrapper code) paired with `NUCLEO-H563ZI` / `NUCLEO-N657X0-Q` USB Vendor Bulk firmware (`stm32-mw-usb-device` + `libusb`).

- **No 3D tracking or SLAM:** `pointcloud_viewer.py` renders **one unaccumulated ToF frame at a time** in sensor coordinates (`(X, Y, Z) = (x_tof, z_tof, -y_tof)` mm) and logs per-frame `.bin` + `.ply` pairs. There is zero ICP, odometry, pose estimation, wire timestamping, IMU integration, or Ethernet transport. Functionally, the host GUI sits behind our retired Phase 3.5 desktop panel.
- **Substantial C middleware and firmware upgrades underneath:** the package carries newer releases of all three ST sensor components than both `firmware/vendor/53L9A1/` and `firmware/vendor/stsw-img053/`:

| Component | `53L9A1` | `stsw-img053` (shipped host) | `stsw-img056` (candidate) | Key delta |
| --- | --- | --- | --- | --- |
| `vl53l9-transform-c` | `1.3.1` | `1.5.0` | **`1.7.4b` / `1.8.0`** (CMake cache `1.7.4b`; release notes `1.8.0`) | Split into `-lib` + `-algos`; adds **`homogenizer.c` (`homogenizer` + SPAD photon pile-up correction)** after `TNR`; replaces `dmax.c` with `dss.c` + `replace-distance`; adds `108×84` and `3DMX` (no-DSS raw) support; ships standalone C11 wrapper `l9_transform_lib.h`. |
| `VL53L9` MCU Driver | `1.0.0` | `1.0.0` | **`1.1.3`** | Adds Dynamic SPAD Selection APIs (`vl53l9_get_dss`, `vl53l9_set_dss` with `VL53L9_DSS_DISABLE`, `VL53L9_DSS_LONG`, `VL53L9_DSS_SHORT`; `vl53l9_get/set_dss_default_index`); renames `VL53L9_DEFAULT_ADDRESS (0x52)` → `VL53L9_DEFAULT_7BIT_ADDRESS (0x29)`; widens `vl53l9_get_raw_buffer_size(binning, dss_mode, &size)`. |
| `VL53L9CX` FW Patch | initial `vl53l9_patch.h` | same as `53L9A1` | **Patch `v0.181`** | Updated sensor boot RAM patch (`vl53l9_patch.h` 557 → 592 lines). |

## Critical traps identified during audit

1. **`VL53L9_TRANSFORM_LIGHT` default-ON trap expanded:** `vl53l9_transform.h` *still* self-defines `VL53L9_TRANSFORM_LIGHT (1)` when left undefined by the build system. In `1.8.0`, `LIGHT=1` silently flips **both** `bypass-tnr-algo` **and** `bypass-homogenizer-algo` to `true` (confirmed in `transform/README.md` line 44). Any build — native Ctypes or Emscripten WASM (#231) — **must** continue pinning `-DVL53L9_TRANSFORM_LIGHT=0`.
2. **`ZAPC` confidence channel remains non-discriminating:** `ToF_Lab_App/RELEASE_NOTES.md` explicitly lists under Known Issues that `ZAPC` point-cloud confidence reads `1.0` for all valid pixels and `0.0` for invalid pixels under default configuration — independent vendor confirmation of our uninitialized/default `conf_scaling` finding in `docs/deprojector-validation.md`. Continue gating on the `CF32` auxiliary confidence stream + depth sentinel (`12000.0 mm`), never `ZAPC` column 4.
3. **No dynamic TNR/homogenizer toggling mid-stream:** `RELEASE_NOTES.md` notes `vl53l9-transform-c 1.8.0` crashes if `bypass-tnr-algo` is toggled while streaming (`transform_finalize()` → control update → `transform_prepare()` + stream capability reconfiguration is mandatory between frames).
4. **Raw wire contract is unchanged for `3DMD` 54×42:** `RAW_3DMD` remains `14,842` bytes (`100×149`) and `CALIB` remains `2,332` bytes, so `1.8.0` **should** replay every existing `.bin` capture without touching STM32 firmware. This is inferred from matching sizes and has **not been run**; Stage T1's parity check is what establishes it.

5. **Driver `1.1.3` changes behavior as well as signatures:**
   - `vl53l9_set_com_config()` / `vl53l9_get_com_config()` now take and return a **7-bit** address (`1.0.0` shifted an 8-bit one internally), matching the `0x52` → `0x29` default. A stale 8-bit caller still compiles. #229 hit the same class of bug in the LSM6DSV16X driver, where it built and initialized cleanly.
   - `vl53l9_set_binning()` no longer writes the DSS mode. `scanner-stream` is covered because `rs_ranging_write_profile()` always calls `rs_ranging_apply_dss()` afterwards, but the comments there that describe the vendor overwrite become stale, and any caller using only `vl53l9_utils_set_profile()` must set DSS explicitly.

## Decisions (staged, each gated)

- **Stage T1 — Host-only `vl53l9-transform-c 1.8.0` A/B (zero firmware flash):**
  - Unpack or reference the read-only `vl53l9-transform-c` tree under `RS_TRANSFORM_PKG=STSW-IMG056` in `host/transform/CMakeLists.txt` (updating the source list for the `-lib` / `-algos` directory split, `dss.c` + `homogenizer.c` replacing `dmax.c`, and `vl53l9_calib.c` replacing `vl53l9_calib_utils.c`), keeping `RS_TRANSFORM_PKG=STSW-IMG053` (`1.5.0`) as the default until T1 passes.
  - Expose `bypass-homogenizer-algo` and `homogenizer-mode` (`0` = pile-up model only, `1` = spatial homogenizer only, `2` = both) on the shim so `compare_transform_versions.py` and `slam_ensemble` can sweep all four arms cleanly.
  - Why pile-up + homogenizer matters: SPAD photon pile-up makes high-reflectance patches on a flat wall range systematically closer/farther than dark patches at the exact same physical plane, introducing curvature into point-to-plane ICP normals and TSDF surfaces.
- **Stage T2 — Firmware `VL53L9 MCU-Driver 1.1.3` + `Patch v0.181` + `DSS` mode probe (hardware-gated):**
  - Entered only after T1 completes (so host and firmware variables are never confounded in one measurement).
  - Port `firmware/scanner-stream/` to compile against `1.1.3` + `Patch v0.181` behind a CMake option (`RS_VL53L9_DRIVER_PKG`, matching our `engineering-practices.md` CMake-option rule — never a hand-edited `#define`), adapting the two signature deltas (`vl53l9_get_raw_buffer_size` `dss_mode` argument and `VL53L9_DEFAULT_7BIT_ADDRESS`) and auditing every caller for the two behavior changes in trap 5.
  - Verify shared-bus I3C1 coexistence with the stacked `LSM6DSV16X` (`docs/iks4a1-stacking.md` — 27.85 fps, 0 CRC) and benchmark `VL53L9_DSS_LONG` vs `VL53L9_DSS_SHORT` on indoor room sweeps (`needs/operator`, `needs/hardware` + `needs/capture` before closing T2).
- **Stage T3 — Reuse `l9_transform_lib.h` pattern for Browser WASM (#231):**
  - When #231's Stage P0 compiles `vl53l9-transform-c` to Emscripten WebAssembly, target whichever of `1.5.0` or `1.8.0` won Stage T1; both are pure C11 + `-lm` with zero OS dependencies.

## Benchmark plan

1. **Regression / parity check (`compare_transform_versions.py`):** across the three reference captures (`1800` frames, both ranging modes, all four output planes), compare `1.5.0` vs `1.8.0` with `bypass-homogenizer-algo=true` first (isolating non-homogenizer changes in `dss.c` / `sharpener.c` / `tnr.c`), then record per-zone depth & reflectance deltas for `homogenizer-mode` `0`, `1`, and `2`.
2. **Plane-flatness & SLAM ensemble gate (`slam_ensemble`, n=10):** run the four `1.8.0` arms (`bypass`, `mode=0`, `mode=1`, `mode=2`) against `1.5.0` on:
   - Null / stationary-rotation capture (`imuTranslationError.bin` — fabricated-path assassin);
   - Circuit captures (`coffeeRoomCircuitNoMnt.bin`, `roomSweepFull20260730.bin` — paired CI on `horizontal_closure_m`, Z drift, and wall-plane residual RMS);
   - Per-frame host C transform wall time (`ms/frame` — `homogenizer_context_static_t` adds two float buffers per frame; verify throughput stays well inside the ~1.5 ms reader-thread budget).

## Kill criteria

- **Default switch to `1.8.0` homogenizer killed** if every `homogenizer-mode` (`0`, `1`, `2`) either degrades `slam_ensemble` paired-CI loop closure, increases null-capture fabricated path, or fails to reduce wall-plane depth residual RMS over high/low-reflectance boundaries on existing captures. (Keep `RS_TRANSFORM_PKG=STSW-IMG056` selectable for #231 / future drops, leave `1.5.0` or `bypass-homogenizer-algo=true` as default, and record the negative result on #230.)
- **Stage T2 firmware bump killed** if `Patch v0.181` / `Driver 1.1.3` regresses shared-I3C1 multi-device ENTDAA stability with the `LSM6DSV16X` or reduces sustained frame rate / increases CRC errors on the rig without a compensating ranging-noise or max-range win.
