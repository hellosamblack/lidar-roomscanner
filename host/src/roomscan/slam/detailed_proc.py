"""Run one Detailed build in its own process.

Tracking, mesh extraction and loop closure are long Open3D calls that hold the
GIL: inside the web process they left its event loop running 1-14% of the time
on a CPU build. A child also gives its GPU memory back when it ends, and a crash
in Open3D ends the build instead of the web server.

`BuildProcess` mirrors the parts of `PostProcessWorker` the Detailed runner uses.
The child (`python -m roomscan.slam.detailed_proc`) writes one JSON line per
update to stdout and meshes to files. It exits when its stdin closes, so it
cannot outlive the server.
"""
from __future__ import annotations

import json
import os
import shutil
import subprocess
import sys
import tempfile
import threading
import time
from pathlib import Path

import numpy as np

from .showcase import PostProcessWorker, Progress

_POLL_S = 0.1


class PlyMesh:
    """A mesh on disk that is not loaded into this process."""

    def __init__(self, path):
        self.path = Path(path)


class PackedMesh:
    """A preview already packed for the wire."""

    def __init__(self, data: bytes, mesh_seq: int):
        self.data, self.mesh_seq = data, mesh_seq


class BuildProcess:
    def __init__(self, capture, *, scratch_dir, argv=None, **options):
        # `scratch_dir` should share a filesystem with the saved map, so the
        # finished .ply can be moved into place instead of copied.
        Path(scratch_dir).mkdir(parents=True, exist_ok=True)
        self._dir = Path(tempfile.mkdtemp(prefix=".build-", dir=scratch_dir))
        self._cmd = [*(argv or [sys.executable, "-m", "roomscan.slam.detailed_proc"]),
                     str(capture), str(self._dir), json.dumps(options)]
        self._lock = threading.Lock()
        self._latest: Progress | None = None
        self._proc = self._thread = None
        self._stopping = False
        self._wall_mode = None
        # Placeholder times until the build ends: only their count is known before.
        self.timestamps: list[float] = []

    def latest(self) -> Progress | None:
        with self._lock:
            return self._latest

    def start(self) -> None:
        if self._thread is not None:
            return
        self._proc = subprocess.Popen(self._cmd, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                      text=True, bufsize=1)
        self._thread = threading.Thread(target=self._read, daemon=True)
        self._thread.start()

    def set_wall_mode(self, wall_mode: str) -> None:
        if wall_mode == self._wall_mode or self._proc is None:
            return
        self._wall_mode = wall_mode
        try:
            self._proc.stdin.write(json.dumps({"wall_mode": wall_mode}) + "\n")
            self._proc.stdin.flush()
        except (OSError, ValueError):
            pass                       # the child has ended; `_read` reports how

    def stop(self) -> None:
        self._stopping = True
        if self._proc is not None:
            if self._proc.poll() is None:
                self._proc.kill()
            self._proc.wait()
            try:
                self._proc.stdin.close()
            except OSError:
                pass
        if self._thread is not None:
            self._thread.join(timeout=5.0)
        shutil.rmtree(self._dir, ignore_errors=True)

    def _publish(self, msg: dict) -> None:
        prev = self._latest
        mesh = prev.mesh if prev is not None else None
        trajectory = prev.trajectory if prev is not None else []
        if msg.get("pose"):
            trajectory = [np.array(msg["pose"]).reshape(4, 4)]
        if msg.get("preview"):
            path = self._dir / msg["preview"]
            mesh = PackedMesh(path.read_bytes(), msg["mesh_seq"])
            path.unlink()
        if msg["done"] and (self._dir / "path.npz").exists():
            with np.load(self._dir / "path.npz") as z:
                trajectory, self.timestamps = list(z["poses"]), z["timestamps"].tolist()
            mesh = PlyMesh(self._dir / "mesh.ply")
        elif len(self.timestamps) != msg["total"]:
            self.timestamps = [0.0] * msg["total"]
        with self._lock:
            self._latest = Progress(msg["fraction"], mesh, trajectory, msg["done"],
                                    msg["stats"], msg["phase"])

    def _read(self) -> None:
        reason = None
        try:
            for line in self._proc.stdout:
                msg = json.loads(line)
                if "error" in msg:
                    reason = msg["error"]
                else:
                    self._publish(msg)
        except Exception as exc:
            reason = f"{type(exc).__name__}: {exc}"
            self._proc.kill()          # nobody is reading it any more
        code = self._proc.wait()
        last = self._latest
        if self._stopping or (last is not None and last.done):
            return
        reason = reason or (f"the build process was killed by signal {-code}" if code < 0
                            else f"the build process exited early (code {code})")
        with self._lock:
            self._latest = Progress(last.fraction if last else 0.0, last.mesh if last else None,
                                    last.trajectory if last else [], True,
                                    {"frames": 0, "error": reason}, "failed")


def _send(out, **msg) -> None:
    out.write(json.dumps(msg) + "\n")
    out.flush()


class _Previews:
    """Packs the newest preview on its own thread; one at a time, older ones skipped."""

    def __init__(self, folder: Path):
        self.wall_mode, self.ready = "split", None
        self._dir, self._seq, self._last, self._thread = folder, 0, None, None

    def offer(self, mesh) -> None:
        if mesh is None or mesh is self._last or (self._thread and self._thread.is_alive()):
            return
        self._last, self._seq = mesh, self._seq + 1
        self._thread = threading.Thread(target=self._pack, args=(mesh, self._seq), daemon=True)
        self._thread.start()

    def _pack(self, mesh, seq) -> None:
        from .viewmesh import pack_view
        try:
            data, _ = pack_view(mesh.cpu().to_legacy(), wall_mode=self.wall_mode, mesh_seq=seq)
        except Exception as exc:       # a missed preview is not worth the build
            print(f"[detailed] preview {seq} skipped: {exc}", file=sys.stderr)
            return
        name = f"preview-{seq}.bin"
        (self._dir / name).write_bytes(data)
        self.ready = (name, seq)

    def take(self):
        got, self.ready = self.ready, None
        return got

    def finish(self) -> None:
        if self._thread:
            self._thread.join()


def _listen(previews: _Previews) -> None:
    for line in sys.stdin:
        previews.wall_mode = json.loads(line).get("wall_mode", previews.wall_mode)
    os._exit(1)                        # the server is gone


def run(capture: str, folder: Path, options: dict, out) -> None:
    import open3d as o3d
    worker = PostProcessWorker.from_capture(capture, **options)
    previews = _Previews(folder)
    threading.Thread(target=_listen, args=(previews,), daemon=True).start()
    total, sent = len(worker.timestamps), None
    worker.start()
    while True:
        time.sleep(_POLL_S)
        p = worker.latest()
        if p is None:
            if sent is None:
                sent = (0.0, "frames")
                _send(out, fraction=0.0, phase="frames", total=total, done=False, stats=None)
            continue
        if p.done:
            break
        previews.offer(p.mesh)
        ready = previews.take()
        if ready or (p.fraction, p.phase) != sent:
            sent = (p.fraction, p.phase)
            msg = {"preview": ready[0], "mesh_seq": ready[1]} if ready else {}
            if p.trajectory:
                msg["pose"] = np.asarray(p.trajectory[-1]).reshape(-1).tolist()
            _send(out, fraction=p.fraction, phase=p.phase, total=total, done=False, stats=None, **msg)
    previews.finish()
    if not (p.stats or {}).get("error"):
        # Open3D reports an empty mesh by returning False, not by raising.
        if p.mesh is None or not o3d.t.io.write_triangle_mesh(str(folder / "mesh.ply"), p.mesh.cpu()):
            raise RuntimeError("the recording produced no surface to save")
        np.savez(folder / "path.npz", poses=np.array(p.trajectory).reshape(-1, 4, 4),
                 timestamps=worker.timestamps)
    _send(out, fraction=p.fraction, phase=p.phase, total=total, done=True, stats=p.stats)


def main(argv=None) -> int:
    capture, folder, options = argv or sys.argv[1:]
    # Keep the real stdout for messages; anything a library prints goes to stderr.
    out = os.fdopen(os.dup(1), "w")
    os.dup2(2, 1)
    try:
        run(capture, Path(folder), json.loads(options), out)
    except Exception as exc:
        _send(out, error=f"{type(exc).__name__}: {exc}")
        return 1
    return 0


if __name__ == "__main__":
    code = main()
    sys.stderr.flush()
    os._exit(code)                     # skip Open3D's teardown; everything is written
