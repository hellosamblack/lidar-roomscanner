"""Bounded view mesh for the Detailed (offline) viewer, built OUT OF PROCESS.

The Detailed build saves a full-resolution `.ply` sidecar (millions of vertices
for a big room, #190: 4.2 M vertices -> a 180 MB `/ws-mesh` packet). The sidecar
is the artefact and is never touched here; this module produces only the mesh
the *browser* is sent, bounded by a vertex budget and a byte ceiling.

`MeshPrep` deliberately leaves decimation off on the web path because
`simplify_quadric_decimation` is C++ that holds the GIL for seconds (BUG-060,
14x regression on live SLAM). The answer here is not to flip that flag but to
run the whole chain -- read, simplify, `prepare_packet`, pack -- in a freshly
SPAWNED interpreter (`python -m roomscan.slam.viewmesh`), so no heavy call
shares the web process's GIL, and to hand back finished packed bytes through a
file. A fresh interpreter, never `fork`: forking after Open3D has run deadlocks
the child (measured 2026-09-02).
"""
from __future__ import annotations

import argparse
import json
import os
import subprocess
import sys
import tempfile
import threading
import time
from pathlib import Path

import numpy as np

DEFAULT_VERTEX_BUDGET = 500_000
DEFAULT_BYTE_CEILING = 40 * 1024 * 1024
DEFAULT_METHOD = "cluster"
METHODS = ("cluster", "quadric")
_MAX_ATTEMPTS = 4


class ViewMeshError(RuntimeError):
    """The child could not produce a view mesh (message is operator-facing)."""


def simplify_quadric(legacy, budget: int):
    """Quadric decimation to ~`budget` vertices (triangle target scaled by the
    vertex ratio). High fidelity, slow on millions of triangles."""
    n_v, n_t = len(legacy.vertices), len(legacy.triangles)
    if n_v <= budget or n_t == 0:
        return legacy
    return legacy.simplify_quadric_decimation(
        target_number_of_triangles=max(4, int(n_t * budget / n_v)))


def simplify_cluster(legacy, budget: int):
    """Vertex clustering on a grid sized to land at or under `budget` vertices.

    Occupied-cell count scales ~ voxel^-2 for a surface, so the grid size is
    estimated from the bounding-box surface, then grown geometrically until the
    result fits. Fast (linear) and keeps colours by averaging; slightly lossier
    than quadric on thin features."""
    import open3d as o3d
    n_v = len(legacy.vertices)
    if n_v <= budget or len(legacy.triangles) == 0:
        return legacy
    verts = np.asarray(legacy.vertices)
    mn = verts.min(axis=0)
    extent = np.maximum(verts.max(axis=0) - mn, 1e-6)

    def cells(v: float) -> int:
        # Clustering emits ~one vertex per occupied cell, and counting cells is
        # far cheaper than a clustering pass over millions of triangles.
        idx = np.floor((verts - mn) / v).astype(np.int64)
        span = idx.max(axis=0) + 1
        return int(np.unique((idx[:, 0] * span[1] + idx[:, 1]) * span[2] + idx[:, 2]).size)

    area = extent[0] * extent[1] + extent[1] * extent[2] + extent[0] * extent[2]
    lo = hi = float(np.sqrt(area / max(budget, 1)))     # seed from surface-area proxy
    if cells(hi) > budget:                               # bracket: lo too fine, hi fits
        while cells(hi) > budget and hi < extent.max():
            lo, hi = hi, hi * 1.5
    else:
        while cells(lo) <= budget and lo > 1e-4:
            hi, lo = lo, lo / 1.5
    for _ in range(5):                                   # bisect on the cell count
        mid = (lo * hi) ** 0.5
        if cells(mid) > budget:
            lo = mid
        else:
            hi = mid
    voxel, best = hi, None
    for _ in range(6):
        out = legacy.simplify_vertex_clustering(
            voxel_size=voxel,
            contraction=o3d.geometry.SimplificationContraction.Average)
        best = out
        if len(out.vertices) <= budget:
            return out
        voxel *= max(1.05, (len(out.vertices) / budget) ** 0.5)
    return best


def simplify(legacy, budget: int, method: str):
    if method == "cluster":
        return simplify_cluster(legacy, budget)
    if method == "quadric":
        return simplify_quadric(legacy, budget)
    raise ValueError(f"unknown view-mesh method {method!r}; expected one of {METHODS}")


def build_view_bytes(ply: Path, *, wall_mode: str, mesh_seq: int,
                     vertex_budget: int = DEFAULT_VERTEX_BUDGET,
                     byte_ceiling: int = DEFAULT_BYTE_CEILING,
                     method: str = DEFAULT_METHOD, up=None) -> tuple[bytes, dict]:
    """Read `ply`, simplify to the budget, shade, pack. Returns `(bytes, info)`.

    If the packed bytes exceed `byte_ceiling` the budget is scaled down by the
    overshoot and the build repeated (`budget -> budget * ceiling/size * 0.9`),
    so the ceiling is a guarantee, not a hope. Raises `ViewMeshError` if it
    cannot be met or the mesh is empty."""
    import open3d as o3d

    t0 = time.perf_counter()
    legacy = o3d.io.read_triangle_mesh(str(ply))
    if len(legacy.vertices) == 0 or len(legacy.triangles) == 0:
        raise ViewMeshError(f"saved mesh {Path(ply).name} is empty")
    read_s = time.perf_counter() - t0
    data, info = pack_view(legacy, wall_mode=wall_mode, mesh_seq=mesh_seq,
                           vertex_budget=vertex_budget, byte_ceiling=byte_ceiling,
                           method=method, up=up)
    return data, {**info, "read_s": round(read_s, 2),
                  "total_s": round(time.perf_counter() - t0, 2)}


def pack_view(legacy, *, wall_mode: str, mesh_seq: int,
              vertex_budget: int = DEFAULT_VERTEX_BUDGET,
              byte_ceiling: int = DEFAULT_BYTE_CEILING,
              method: str = DEFAULT_METHOD, up=None) -> tuple[bytes, dict]:
    """`build_view_bytes` for a mesh already in memory."""
    import open3d as o3d
    from .meshprep import prepare_packet
    from ..server.session import pack_mesh

    source_vertices, source_triangles = len(legacy.vertices), len(legacy.triangles)

    # The bound is on what is DELIVERED. A split-wall packet duplicates the
    # vertices shared by wall and non-wall triangles (~15-25% measured on the AshOffice mesh), so aim a
    # little under and let the loop below correct from the real counts.
    target = int(vertex_budget * (0.8 if wall_mode == "split" else 1.0))
    attempts = 0
    while True:
        attempts += 1
        t1 = time.perf_counter()
        small = simplify(legacy, target, method)
        simplify_s = time.perf_counter() - t1
        t2 = time.perf_counter()
        tmesh = o3d.t.geometry.TriangleMesh.from_legacy(small)
        pkt = prepare_packet(tmesh, wall_mode=wall_mode, glow_origin=None,
                             mesh_seq=mesh_seq, vertex_budget=target,
                             decimate=False, up=up)
        pkt.decimated = len(small.vertices) < source_vertices
        pkt.source_vertex_count = source_vertices
        data = pack_mesh(pkt)
        pack_s = time.perf_counter() - t2
        delivered = len(pkt.non_wall_verts) + len(pkt.wall_verts)
        if len(data) <= byte_ceiling and delivered <= vertex_budget:
            break
        if attempts >= _MAX_ATTEMPTS:
            raise ViewMeshError(
                f"view mesh is {delivered} vertices / {len(data)} bytes, over the "
                f"{vertex_budget}-vertex / {byte_ceiling}-byte ceiling after "
                f"{attempts} attempts")
        scale = min(vertex_budget / max(delivered, 1), byte_ceiling / len(data))
        target = max(1000, int(target * scale * 0.95))
    info = {"method": method, "source_vertices": source_vertices,
            "source_triangles": source_triangles,
            "view_vertices": delivered,
            "view_triangles": len(small.triangles),
            "simplified": bool(pkt.decimated), "vertex_budget": int(vertex_budget),
            "attempts": attempts, "bytes": len(data), "byte_ceiling": byte_ceiling,
            "simplify_s": round(simplify_s, 2), "prep_pack_s": round(pack_s, 2)}
    return data, info


class ViewMeshJob:
    """One view-mesh build in a spawned child (`python -m roomscan.slam.viewmesh`).

    `run()` blocks the CALLING thread on the child (a thread waiting on a pipe
    holds no GIL), then fills `data`/`info` or `error`; `start()` runs it on a
    daemon thread for callers that poll `done`. Exactly one of `data`/`error` is
    set once `done`. A fresh interpreter by construction -- never `fork`."""

    def __init__(self, ply, *, wall_mode: str, mesh_seq: int,
                 vertex_budget: int = DEFAULT_VERTEX_BUDGET,
                 byte_ceiling: int = DEFAULT_BYTE_CEILING,
                 method: str = DEFAULT_METHOD, timeout_s: float = 900.0,
                 argv: list[str] | None = None):
        self.ply = Path(ply)
        self.mesh_seq = int(mesh_seq)
        self.data: bytes | None = None
        self.info: dict | None = None
        self.error: str | None = None
        self._timeout_s = float(timeout_s)
        self._cmd_tail = ["--wall-mode", wall_mode, "--mesh-seq", str(mesh_seq),
                          "--vertex-budget", str(int(vertex_budget)),
                          "--byte-ceiling", str(int(byte_ceiling)), "--method", method]
        self._argv = argv or [sys.executable, "-m", "roomscan.slam.viewmesh"]
        self._proc: subprocess.Popen | None = None
        self._thread: threading.Thread | None = None
        self._done = threading.Event()
        self._cancelled = False

    @property
    def done(self) -> bool:
        return self._done.is_set()

    def start(self) -> "ViewMeshJob":
        self._thread = threading.Thread(target=self.run, daemon=True)
        self._thread.start()
        return self

    def cancel(self) -> None:
        self._cancelled = True
        proc = self._proc
        if proc is not None and proc.poll() is None:
            proc.kill()

    def run(self) -> None:
        out_dir = tempfile.mkdtemp(prefix="roomscan-viewmesh-")
        out = os.path.join(out_dir, "view.bin")
        try:
            if not self.ply.is_file():
                raise ViewMeshError(f"saved mesh {self.ply.name} is missing")
            self._proc = subprocess.Popen(
                [*self._argv, str(self.ply), out, *self._cmd_tail],
                stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
            try:
                stdout, stderr = self._proc.communicate(timeout=self._timeout_s)
            except subprocess.TimeoutExpired:
                self._proc.kill()
                self._proc.communicate()
                raise ViewMeshError(f"view-mesh build timed out after {self._timeout_s:.0f} s")
            if self._cancelled:
                raise ViewMeshError("view-mesh build cancelled")
            report = {}
            for line in reversed((stdout or "").strip().splitlines()):
                try:
                    report = json.loads(line)
                    break
                except ValueError:
                    continue
            if self._proc.returncode != 0 or not report.get("ok"):
                detail = report.get("error") or (stderr or "").strip()[-300:] or \
                    f"child exited {self._proc.returncode}"
                raise ViewMeshError(f"could not prepare the view mesh: {detail}")
            with open(out, "rb") as fh:
                self.data = fh.read()
            self.info = {k: v for k, v in report.items() if k != "ok"}
        except Exception as exc:
            self.data, self.info = None, None
            self.error = str(exc) if isinstance(exc, ViewMeshError) else \
                f"could not prepare the view mesh: {type(exc).__name__}: {exc}"
        finally:
            try:
                if os.path.exists(out):
                    os.remove(out)
                os.rmdir(out_dir)
            except OSError:
                pass
            self._done.set()


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("ply")
    ap.add_argument("out", help="file the packed MESH bytes are written to")
    ap.add_argument("--wall-mode", default="split")
    ap.add_argument("--mesh-seq", type=int, default=1)
    ap.add_argument("--vertex-budget", type=int, default=DEFAULT_VERTEX_BUDGET)
    ap.add_argument("--byte-ceiling", type=int, default=DEFAULT_BYTE_CEILING)
    ap.add_argument("--method", default=DEFAULT_METHOD, choices=METHODS)
    args = ap.parse_args(argv)
    try:
        data, info = build_view_bytes(
            Path(args.ply), wall_mode=args.wall_mode, mesh_seq=args.mesh_seq,
            vertex_budget=args.vertex_budget, byte_ceiling=args.byte_ceiling,
            method=args.method)
        tmp = args.out + ".part"
        with open(tmp, "wb") as fh:
            fh.write(data)
        os.replace(tmp, args.out)       # the parent only ever sees a whole file
    except Exception as exc:            # reported on stdout; exit code is the gate
        print(json.dumps({"ok": False, "error": f"{type(exc).__name__}: {exc}"}))
        return 1
    print(json.dumps({"ok": True, **info}))
    return 0


if __name__ == "__main__":
    sys.exit(main())
