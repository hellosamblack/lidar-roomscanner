"""#190: the Detailed view mesh is bounded and built out of process.

The full-resolution `.ply` sidecar is the artefact; only the mesh delivered to
the browser is simplified. These tests pin the bound (in vertices AND bytes),
that the sidecar is never modified, that a late joiner still gets the mesh
(#186), that a child failure is reported rather than blank, and that the live
SLAM path was not changed to buy any of it.
"""
from __future__ import annotations

import hashlib
import struct
from types import SimpleNamespace

import pytest

from roomscan import web
from roomscan.logbus import LogBus
from roomscan.slam import viewmesh
from roomscan.slam.meshprep import MeshPrep, prepare_packet


def _counts(data: bytes) -> dict:
    """Decode the MESH header written by `pack_mesh` into named counts."""
    tag, seq, flags, nw_v, nw_t, w_v, w_t, f_v, f_l = struct.unpack("<IIIIIIIII", data[:36])
    return {"seq": seq, "flags": flags, "verts": nw_v + w_v, "tris": nw_t + w_t}


@pytest.fixture(scope="module")
def sphere_ply(tmp_path_factory):
    import open3d as o3d
    mesh = o3d.geometry.TriangleMesh.create_sphere(radius=1.5, resolution=200)  # ~40k verts
    mesh.compute_vertex_normals()
    mesh.paint_uniform_color((0.6, 0.5, 0.4))
    path = tmp_path_factory.mktemp("viewmesh") / "full.ply"
    assert o3d.io.write_triangle_mesh(str(path), mesh)
    return path, len(mesh.vertices)


def test_view_mesh_respects_the_vertex_budget(sphere_ply):
    path, n = sphere_ply
    data, info = viewmesh.build_view_bytes(path, wall_mode="solid", mesh_seq=7,
                                           vertex_budget=5000)
    c = _counts(data)
    assert n > 30000
    assert 1000 < c["verts"] <= 5000, c           # bounded, and not collapsed to nothing
    assert c["seq"] == 7
    assert c["flags"] & 1, "must be flagged decimated so the client knows"
    assert info["source_vertices"] == n and info["simplified"] is True
    assert info["view_vertices"] == c["verts"]


@pytest.mark.parametrize("method", viewmesh.METHODS)
def test_both_simplifiers_land_near_the_budget(sphere_ply, method):
    path, _ = sphere_ply
    data, info = viewmesh.build_view_bytes(path, wall_mode="solid", mesh_seq=1,
                                           vertex_budget=8000, method=method)
    assert 2000 < _counts(data)["verts"] <= 8000     # quadric targets triangles; the loop corrects


def test_byte_ceiling_is_a_guarantee_not_a_hope(sphere_ply):
    path, _ = sphere_ply
    big, _ = viewmesh.build_view_bytes(path, wall_mode="solid", mesh_seq=1, vertex_budget=20000)
    ceiling = len(big) // 3
    data, info = viewmesh.build_view_bytes(path, wall_mode="solid", mesh_seq=1,
                                           vertex_budget=20000, byte_ceiling=ceiling)
    assert len(data) <= ceiling < len(big)
    assert info["attempts"] > 1
    with pytest.raises(viewmesh.ViewMeshError, match="ceiling"):
        viewmesh.build_view_bytes(path, wall_mode="solid", mesh_seq=1, byte_ceiling=100)


def test_mesh_under_budget_passes_through_unsimplified(sphere_ply):
    path, n = sphere_ply
    data, info = viewmesh.build_view_bytes(path, wall_mode="solid", mesh_seq=1,
                                           vertex_budget=10 * n)
    assert info["simplified"] is False and info["view_vertices"] == n
    assert not _counts(data)["flags"] & 1


def test_child_process_builds_the_view_and_leaves_the_sidecar_untouched(sphere_ply):
    path, n = sphere_ply
    before = (hashlib.sha256(path.read_bytes()).hexdigest(), path.stat().st_mtime_ns)
    job = viewmesh.ViewMeshJob(path, wall_mode="split", mesh_seq=3, vertex_budget=4000)
    job.run()
    assert job.error is None, job.error
    assert 500 < _counts(job.data)["verts"] <= 4000
    assert _counts(job.data)["seq"] == 3
    assert job.info["source_vertices"] == n
    assert (hashlib.sha256(path.read_bytes()).hexdigest(), path.stat().st_mtime_ns) == before


@pytest.mark.parametrize("make", ["missing", "garbage"])
def test_child_failure_is_reported_with_a_reason(tmp_path, make):
    ply = tmp_path / "bad.ply"
    if make == "garbage":
        ply.write_bytes(b"this is not a ply file")
    job = viewmesh.ViewMeshJob(ply, wall_mode="split", mesh_seq=1)
    job.run()
    assert job.done and job.data is None and job.info is None
    assert job.error and "bad.ply" in job.error or "view mesh" in job.error


def test_child_crash_is_reported_not_swallowed(tmp_path):
    ply = tmp_path / "x.ply"
    ply.write_bytes(b"x")
    job = viewmesh.ViewMeshJob(ply, wall_mode="split", mesh_seq=1,
                               argv=["python3", "-c", "import os; os._exit(139)"])
    job.run()
    assert job.data is None and "exited 139" in job.error


# --- DetailedRunner wiring ---------------------------------------------------

class _FakeJob:
    """Stands in for the child: instantly 'done' with canned bytes or an error."""
    instances: list = []

    def __init__(self, ply, *, wall_mode, mesh_seq, vertex_budget, byte_ceiling, data=b"VIEW" * 8,
                 error=None):
        self.ply, self.wall_mode, self.mesh_seq = ply, wall_mode, mesh_seq
        self.vertex_budget, self.byte_ceiling = vertex_budget, byte_ceiling
        self.data = None if error else data
        self.info = None if error else {"simplified": True, "source_vertices": 3_500_000,
                                        "view_vertices": 490_000, "bytes": len(data)}
        self.error = error
        self.done = True
        _FakeJob.instances.append(self)

    def start(self):
        return self


def _cached_runner(tmp_path, *, error=None):
    runner = web.DetailedRunner(bus=LogBus(), results_dir=tmp_path / "results")
    capture = tmp_path / "take.bin"
    paths = web.sidecar_paths(capture, runner.results_dir)
    runner.results_dir.mkdir(parents=True, exist_ok=True)
    paths["ply"].write_bytes(b"not read in this process")
    paths["tum"].write_text("0 0 0 0 0 0 0 1\n")
    _FakeJob.instances = []
    runner._view_job_factory = (
        (lambda *a, **k: _FakeJob(*a, error=error, **k)) if error else _FakeJob)
    assert runner.begin_load_cached(capture)
    for _ in range(200):
        if runner._cached_mesh is not None:
            break
        import time as _t
        _t.sleep(0.01)
    return runner, paths


def test_cached_load_never_reads_the_ply_in_the_web_process(tmp_path, monkeypatch):
    import open3d as o3d
    monkeypatch.setattr(o3d.t.io, "read_triangle_mesh",
                        lambda *a, **k: pytest.fail("the web process must not parse the sidecar"))
    runner, paths = _cached_runner(tmp_path)
    state, data = runner.poll("split")
    assert data == b"VIEW" * 8
    job = _FakeJob.instances[0]
    assert job.ply == paths["ply"] and job.wall_mode == "split"
    assert job.vertex_budget == viewmesh.DEFAULT_VERTEX_BUDGET
    assert job.byte_ceiling == viewmesh.DEFAULT_BYTE_CEILING
    assert runner._meshprep is None, "no in-process MeshPrep for the cached view"


def test_late_joiner_is_served_the_same_retained_view(tmp_path):
    runner, _ = _cached_runner(tmp_path)
    _s, first = runner.poll("split")
    assert first is not None
    for _ in range(5):
        _s, later = runner.poll("split")
        assert later is first, "same object, so the broadcaster de-dupes on identity"
    assert len(_FakeJob.instances) == 1, "one child per mesh, not one per tick"


def test_status_says_the_view_is_simplified(tmp_path):
    runner, _ = _cached_runner(tmp_path)
    state, _ = runner.poll("split")
    assert state["view"]["simplified"] is True
    assert state["view"]["view_vertices"] == 490_000 < state["view"]["source_vertices"]
    assert state["phase"] == "cached" and state["done"] is True


def test_child_failure_surfaces_as_failed_phase_with_reason_and_no_bytes(tmp_path):
    runner, _ = _cached_runner(tmp_path, error="could not prepare the view mesh: boom")
    for _ in range(3):
        state, data = runner.poll("split")
        assert data is None
        assert state["phase"] == "failed" and state["done"] is True
        assert "boom" in state["reason"] and state["view_error"] == state["reason"]
    assert len(_FakeJob.instances) == 1, "a failed child must not be respawned every tick"


class _SlowJob(_FakeJob):
    def __init__(self, *a, **k):
        super().__init__(*a, **k)
        self.done = False


def test_banner_stays_up_while_the_child_works(tmp_path):
    runner, _ = _cached_runner(tmp_path)
    runner._view_job_factory = _SlowJob
    state, data = runner.poll("split")
    assert data is None and state["phase"] == "loading_cached" and state["done"] is False
    _FakeJob.instances[-1].done = True
    state, data = runner.poll("split")
    assert data == b"VIEW" * 8 and state["phase"] == "cached"


def _build_finished_runner(tmp_path, *, write_sidecar=True, error=None):
    mesh = object()
    worker = SimpleNamespace(
        timestamps=[0.0, 1.0], stopped=False,
        latest=lambda: SimpleNamespace(fraction=1.0, done=True, stats={"frames": 2},
                                       trajectory=(), phase="offline_only", mesh=mesh))
    worker.stop = lambda: setattr(worker, "stopped", True)
    runner = web.DetailedRunner(bus=LogBus(), results_dir=tmp_path / "results")
    submitted = []
    runner._meshprep = SimpleNamespace(
        submit=lambda m, **k: submitted.append(m), latest=lambda: None, stop=lambda: None)
    runner._worker, runner._capture, runner._started_at = worker, tmp_path / "take.bin", 0.0
    runner._last_mesh = object()
    _FakeJob.instances = []
    runner._view_job_factory = (
        (lambda *a, **k: _FakeJob(*a, error=error, **k)) if error else _FakeJob)
    ply = web.sidecar_paths(runner._capture, runner.results_dir)["ply"]

    def fake_commit(capture, w, progress):
        if write_sidecar:
            ply.parent.mkdir(parents=True, exist_ok=True)
            ply.write_bytes(b"full resolution sidecar")
    runner._commit = fake_commit
    return runner, submitted, ply, mesh


def test_finished_build_hands_the_sidecar_to_the_child_not_to_meshprep(tmp_path):
    runner, submitted, ply, mesh = _build_finished_runner(tmp_path)
    state, data = runner.poll("split")
    assert submitted == [], "the multi-million-vertex mesh must not be prepared in-process"
    assert _FakeJob.instances[0].ply == ply
    assert data == b"VIEW" * 8 and state["view"]["simplified"] is True
    assert ply.read_bytes() == b"full resolution sidecar"
    runner.poll("split")            # retires
    assert runner._worker is None
    _s, later = runner.poll("split")
    assert later is data, "a late joiner after retirement still gets the mesh"
    assert len(_FakeJob.instances) == 1


def test_finished_build_child_failure_is_reported_and_retires(tmp_path):
    runner, submitted, ply, _ = _build_finished_runner(tmp_path, error="child died")
    state, data = runner.poll("split")
    assert data is None and state["phase"] == "failed" and "child died" in state["reason"]
    state, data = runner.poll("split")
    assert runner._worker is None and data is None
    assert state["phase"] == "failed", "the error outlives the worker, not a blank 'cached'"
    assert len(_FakeJob.instances) == 1


def test_build_without_a_fresh_sidecar_keeps_the_in_process_path(tmp_path):
    """No sidecar written (build stopped early) -> nothing for a child to read."""
    runner, submitted, _, mesh = _build_finished_runner(tmp_path, write_sidecar=False)
    runner.poll("split")
    assert submitted == [mesh] and _FakeJob.instances == []


# --- the live path must not have moved ---------------------------------------

def test_live_meshprep_still_never_decimates_without_an_upload_signal():
    """BUG-060 pins this: quadric on the live path cost 14x. #190 must not arm it."""
    import open3d as o3d
    sphere = o3d.geometry.TriangleMesh.create_sphere(radius=1.0, resolution=60)
    sphere.paint_uniform_color((0.5, 0.5, 0.5))
    tmesh = o3d.t.geometry.TriangleMesh.from_legacy(sphere)
    prep = MeshPrep(vertex_budget=500, packer=lambda p: b"x")
    prep.submit(tmesh, mesh_seq=1, glow_origin=None, wall_mode="split")
    assert prep.run_once()
    pkt = prep.latest()
    assert pkt.decimated is False
    assert pkt.source_vertex_count == len(sphere.vertices) > 500
    full = prepare_packet(tmesh, wall_mode="solid", glow_origin=None, mesh_seq=1,
                          vertex_budget=500, decimate=False)
    assert len(full.non_wall_verts) == len(sphere.vertices)


def test_live_slam_modules_do_not_reference_the_view_mesh_child():
    import inspect
    from roomscan.slam import meshprep, worker
    for mod in (meshprep, worker):
        assert "viewmesh" not in inspect.getsource(mod)
