"""Detailed builds in a child process. Real children throughout: the bugs live in the pipes."""
import sys
import textwrap
import time

import pytest

from roomscan import web
from roomscan.logbus import LogBus
from roomscan.slam.detailed_proc import BuildProcess, PackedMesh, PlyMesh

REAL = """
    import sys, numpy as np
    from roomscan.slam import detailed_proc as D
    from roomscan.slam.showcase import PostProcessWorker
    rows, cols = np.linspace(-.4, .4, 42)[:, None], np.linspace(-.5, .5, 54)[None, :]
    frames = [(((1.3 - .02 * i + .1 * (rows**2 + cols**2)) * 1000).astype(np.float32), None, None,
               (0., 0., 0., 1.), 101325., 5. + i * .1) for i in range(12)]
    print("library noise on stdout")
    D.PostProcessWorker.from_capture = classmethod(lambda cls, path, **kw: cls(frames, 54, 42, **kw))
    sys.exit(D.main())
"""


def _build(tmp_path, code, **kw):
    script = tmp_path / "child.py"
    script.write_text(textwrap.dedent(code))
    return BuildProcess(tmp_path / "take.bin", scratch_dir=tmp_path / "results",
                        argv=[sys.executable, str(script)], **kw)


def _finish(b, timeout=60):
    seen, end = [], time.monotonic() + timeout
    while time.monotonic() < end:
        p = b.latest()
        if p is not None and (not seen or p is not seen[-1]):
            seen.append(p)
        if p is not None and p.done:
            return seen
        time.sleep(0.01)
    pytest.fail("build did not finish")


def test_a_real_child_builds_and_hands_back_files(tmp_path):
    import open3d as o3d
    b = _build(tmp_path, REAL, mesh_every=3, voxel_size=0.02, device="CPU:0")
    b.start()
    b.set_wall_mode("solid")
    final = _finish(b)[-1]
    assert final.phase == "offline_only" and final.stats["frames"] == 12
    assert len(final.trajectory) == 12 and final.trajectory[0].shape == (4, 4)
    assert b.timestamps == pytest.approx([5 + i * 0.1 for i in range(12)])
    assert isinstance(final.mesh, PlyMesh)
    assert len(o3d.t.io.read_triangle_mesh(str(final.mesh.path)).vertex.positions) == final.stats["verts"] > 0
    b.stop()
    assert not list((tmp_path / "results").iterdir())          # scratch folder removed


def test_runner_saves_and_shows_a_child_build(tmp_path):
    (tmp_path / "take.bin").write_bytes(b"x")
    runner = web.DetailedRunner(bus=LogBus(), results_dir=tmp_path / "results")
    b = _build(tmp_path, REAL, mesh_every=3, voxel_size=0.02, device="CPU:0")
    b.start()
    runner._worker, runner._capture, runner._started_at = b, tmp_path / "take.bin", time.monotonic()
    runner._meshprep = type("Prep", (), {"submit": lambda *a, **k: pytest.fail("packed in the web process"),
                                         "latest": lambda s: None, "stop": lambda s: None})()
    end, packed = time.monotonic() + 90, None
    while time.monotonic() < end and (runner._worker is not None or packed is None):
        _, packed = runner.poll("split")
        time.sleep(0.02)
    assert runner._worker is None and packed
    names = sorted(p.name for p in (tmp_path / "results").iterdir())
    assert names == ["take.ply", "take.slam.json", "take.tum"]
    assert len((tmp_path / "results/take.tum").read_text().splitlines()) >= 12
    assert runner.poll("split")[1] is packed                   # a late tab still gets it
    runner.close()


@pytest.mark.parametrize("code,why", [
    ("import os; os.kill(os.getpid(), 11)", "killed by signal 11"),
    ("import sys; sys.exit(3)", "code 3"),
    ("print('{\"error\": \"MemoryError: no room\"}')", "no room"),
    ("print('not json', flush=True); import time; time.sleep(60)", "JSONDecodeError"),
])
def test_a_child_that_dies_is_reported_not_waited_on(tmp_path, code, why):
    b = _build(tmp_path, code)
    b.start()
    p = _finish(b, 20)[-1]
    assert p.phase == "failed" and why in p.stats["error"]
    b.stop()


def test_a_failed_build_shows_its_reason_and_saves_nothing(tmp_path):
    runner = web.DetailedRunner(bus=LogBus(), results_dir=tmp_path / "results")
    b = _build(tmp_path, "print('{\"error\": \"MemoryError: no room\"}')")
    b.start()
    _finish(b, 20)
    runner._worker, runner._capture, runner._started_at = b, tmp_path / "take.bin", time.monotonic()
    runner._meshprep = type("Prep", (), {"latest": lambda s: None, "stop": lambda s: None})()
    state, _ = runner.poll("split")
    assert state["phase"] == "failed" and "no room" in state["reason"]
    runner.close()
    assert not list((tmp_path / "results").iterdir())


def test_preview_bytes_and_progress_reach_the_parent(tmp_path):
    b = _build(tmp_path, """
        import json, sys, pathlib
        pathlib.Path(sys.argv[2], "p.bin").write_bytes(b"MESH")
        m = dict(fraction=.5, phase="frames", total=8, done=False, stats=None, pose=[1,0,0,2, 0,1,0,0, 0,0,1,0, 0,0,0,1])
        print(json.dumps({**m, "preview": "p.bin", "mesh_seq": 4}), flush=True)
        sys.stdin.read()
    """)
    b.start()
    end = time.monotonic() + 20
    while b.latest() is None and time.monotonic() < end:
        time.sleep(0.01)
    p = b.latest()
    assert isinstance(p.mesh, PackedMesh) and (p.mesh.data, p.mesh.mesh_seq) == (b"MESH", 4)
    assert len(b.timestamps) == 8 and p.trajectory[-1][0, 3] == 2
    proc = b._proc
    proc.stdin.close()                                          # what a dead server looks like
    assert proc.wait(timeout=10) is not None
    b.stop()


def test_stop_kills_a_running_child(tmp_path):
    b = _build(tmp_path, "import time; time.sleep(600)")
    b.start()
    t0 = time.monotonic()
    b.stop()
    assert b._proc.poll() is not None and time.monotonic() - t0 < 5
    assert b.latest() is None                         # a deliberate stop is not a failure


def _poll_to_the_end(runner, seconds=60):
    end = time.monotonic() + seconds
    while time.monotonic() < end and runner._worker is not None:
        state, _ = runner.poll("split")
        time.sleep(0.02)
    return state


def _runner(tmp_path, b):
    runner = web.DetailedRunner(bus=LogBus(), results_dir=tmp_path / "results")
    runner._worker, runner._capture, runner._started_at = b, tmp_path / "take.bin", time.monotonic()
    runner._meshprep = type("Prep", (), {"latest": lambda s: None, "stop": lambda s: None})()
    return runner


def test_a_recording_with_no_surface_is_a_failed_build(tmp_path):
    b = _build(tmp_path, REAL.replace(" * 1000)", " * 0)"), mesh_every=3, voxel_size=0.02, device="CPU:0")
    b.start()
    state = _poll_to_the_end(_runner(tmp_path, b))
    assert state["phase"] == "failed" and "no surface" in state["reason"]
    assert not list((tmp_path / "results").iterdir())


def test_a_map_that_cannot_be_saved_does_not_raise_into_the_broadcaster(tmp_path, monkeypatch):
    (tmp_path / "take.bin").write_bytes(b"x")
    b = _build(tmp_path, REAL, mesh_every=3, voxel_size=0.02, device="CPU:0")
    b.start()
    runner = _runner(tmp_path, b)
    monkeypatch.setattr(runner, "_commit", lambda *a: (_ for _ in ()).throw(OSError("disk full")))
    state = _poll_to_the_end(runner)
    assert state["phase"] == "failed" and "disk full" in state["reason"]
    assert runner.poll("split")[0]["reason"] == state["reason"]      # still shown, build released
    assert runner._worker is None
