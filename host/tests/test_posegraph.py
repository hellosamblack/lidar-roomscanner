"""Offline loop closure (#110): known answers on synthetic geometry."""
import numpy as np
import pytest

from roomscan.slam import posegraph as G

W, H = 54, 42
DIRS = np.stack(np.broadcast_arrays(
    np.tan(np.deg2rad(((np.arange(W) + 0.5) / W - 0.5) * 55.0))[None, :],
    np.tan(np.deg2rad(((np.arange(H) + 0.5) / H - 0.5) * 42.0))[:, None], 1.0), -1)


def _look(yaw_deg, pos):
    a, T = np.radians(yaw_deg), np.eye(4)
    T[:3, :3] = [[np.cos(a), 0, np.sin(a)], [0, 1, 0], [-np.sin(a), 0, np.cos(a)]]
    T[:3, 3] = pos
    return T


# A 5 x 2.4 x 4 m room (y down) with two boxes so no view is a featureless corner.
BOXES = [((-2.5, -1.2, -2.0), (2.5, 1.2, 2.0)),
         ((0.6, 0.2, 1.1), (1.3, 1.2, 1.7)), ((-1.6, -0.3, 1.3), (-0.9, 1.2, 1.8))]


def _depth_mm(T, boxes=BOXES):
    o, d = T[:3, 3], DIRS @ T[:3, :3].T
    best = np.full((H, W), np.inf)
    with np.errstate(divide="ignore", invalid="ignore"):
        for k, (lo, hi) in enumerate(boxes):
            a, b = (np.array(lo) - o) / d, (np.array(hi) - o) / d
            near, far = np.minimum(a, b).max(-1), np.maximum(a, b).min(-1)
            hit = far if k == 0 else np.where((near < far) & (near > 0), near, np.inf)
            best = np.minimum(best, hit)
    return (best * 1000.0).astype(np.float32)


def _edge(i, j, delta, info=None):
    return G.LoopEdge(i, j, np.asarray(delta, float), np.eye(3) if info is None else info,
                      1.0, 0.0, 1.0, np.zeros(3))


def _line(n=21, step=1.0):
    P = np.zeros((n, 3))
    P[:, 0] = np.arange(n) * step
    return P, np.arange(n) * step


def test_optimise_spreads_one_correction_evenly_along_the_path():
    P, walked = _line()
    x, kept, dropped = G.optimise(P, walked, [_edge(0, 20, [18.0, 0, 0])], G.PoseGraphConfig())
    assert len(kept) == 1 and not dropped
    assert x[0] == pytest.approx(P[0], abs=1e-4)
    assert x[20, 0] == pytest.approx(18.0, abs=0.05)
    assert x[10, 0] == pytest.approx(9.0, abs=0.05)


def test_optimise_leaves_an_unobserved_direction_to_odometry():
    P, walked = _line()
    info = np.diag([0.0, 1.5, 1.5])               # a flat wall says nothing about x
    x, _, _ = G.optimise(P, walked, [_edge(0, 20, [5.0, 1.0, 0], info)], G.PoseGraphConfig())
    assert x[20, 0] == pytest.approx(20.0, abs=1e-3)
    assert x[20, 1] == pytest.approx(1.0, abs=0.05)


def test_optimise_drops_the_one_edge_that_contradicts_the_others():
    P, walked = _line()
    good = [_edge(0, 20, [19, 0, 0]), _edge(1, 19, [17.1, 0, 0]), _edge(2, 18, [15.2, 0, 0])]
    bad = _edge(3, 17, [14, 0, 6.0])
    x, kept, dropped = G.optimise(P, walked, good + [bad], G.PoseGraphConfig())
    assert dropped == [bad] and len(kept) == 3
    assert abs(x[:, 2]).max() < 0.05


def test_candidates_skip_recent_frames_and_excluded_ends():
    n = 601
    poses = np.tile(np.eye(4), (n, 1, 1))
    ts = np.arange(n) / 10.0                       # 60 s parked on one spot
    nodes = np.arange(0, n, 10)
    cfg = G.PoseGraphConfig(candidate_every=1, min_gap_s=15.0, exclude_ends_s=10.0)
    c = G.find_candidates(poses, ts, nodes, cfg)
    assert c
    t = ts[nodes]
    assert min(t[j] - t[i] for i, j, _ in c) >= 15.0
    assert min(t[i] for i, _, _ in c) >= 10.0 and max(t[j] for _, j, _ in c) <= 50.0


def _maps(a, b, boxes=BOXES):
    d = np.stack([_depth_mm(a, boxes), _depth_mm(b, boxes)])
    m = G.Submaps(d, None, np.stack([a, b]), G.PoseGraphConfig(submap_half=0))
    return m.get(0), m.get(1)


def test_register_recovers_a_known_offset_from_a_metre_away():
    a, b = _look(0, [0, 0, -1.0]), _look(8, [0.25, 0.05, -0.8])
    truth = b[:3, 3] - a[:3, 3]
    got = G.register_submaps(*_maps(a, b), truth + [0.7, 0.4, -0.5], 1.5, G.PoseGraphConfig())
    assert got is not None
    delta, fit, _, _, margin = got
    assert delta == pytest.approx(truth, abs=0.03)
    assert fit > 0.75 and margin > 0.0


def test_a_bare_wall_reports_that_it_only_constrains_one_direction():
    wall = [((-50.0, -50.0, -50.0), (50.0, 50.0, 2.0))]
    a, b = _look(0, [0, 0, 0]), _look(0, [0, 0, 0.3])
    got = G.register_submaps(*_maps(a, b, wall), np.array([0.2, 0, 0.1]), 0.6, G.PoseGraphConfig())
    assert got is not None
    ev = np.linalg.eigvalsh(got[3])
    assert ev[1] < 0.01 * ev[2]


@pytest.mark.parametrize("workers", [1, 2])
def test_close_loops_removes_drift_from_a_revisit(workers):
    """Out, back and settle where it began, with steadily accumulating fake drift."""
    n = 240
    s = np.interp(np.arange(n), [0, 100, 200, n], [0.0, 1.0, 0.0, 0.0])
    true = np.stack([_look(20 * np.sin(6 * v), [1.2 * v, 0.0, -1.0 + 0.4 * v]) for v in s])
    depth = np.stack([_depth_mm(T) for T in true])
    drift = np.outer(np.linspace(0, 1, n), [0.5, 0.2, -0.3])
    poses = true.copy()
    poses[:, :3, 3] += drift
    cfg = G.PoseGraphConfig(min_gap_s=10.0, submap_half=4)
    r = G.close_loops(depth, None, poses, np.arange(n) / 15.0, cfg, workers=workers)
    assert r.edges
    err = np.linalg.norm(r.poses[-1, :3, 3] - true[-1, :3, 3])
    assert err < 0.25 * np.linalg.norm(drift[-1])
    assert np.array_equal(r.poses[:, :3, :3], poses[:, :3, :3])


def test_close_loops_without_revisits_changes_nothing():
    poses = np.stack([_look(0, [0.01 * k, 0, 0]) for k in range(60)])
    depth = np.stack([_depth_mm(T) for T in poses])
    r = G.close_loops(depth, None, poses, np.arange(60) / 30.0)
    assert r.candidates == 0 and np.array_equal(r.poses, poses)


def test_cli_close_loops_rebuilds_the_map_and_reports(tmp_path, monkeypatch):
    """`--close-loops` writes the corrected path, not the mapper's own."""
    import json
    from roomscan.slam import cli

    n = 60
    frames = [(_depth_mm(_look(0, [0.005 * k, 0, 0])), None, None,
               (1.0, 0.0, 0.0, 0.0), None, k / 30.0) for k in range(n)]
    monkeypatch.setattr(cli, "_load_frames_maybe_imu", lambda *a, **k: (frames, W, H, None))
    seen = {}

    def fake(depth, conf, poses, ts, cfg, workers):
        seen["poses"] = poses.copy()
        out = poses.copy()
        out[:, 0, 3] += np.linspace(0, 0.5, n)
        return G.PoseGraphResult(out, np.array([0, n - 1]), [_edge(0, 1, [0.5, 0, 0])], [], 3)

    monkeypatch.setattr(G, "close_loops", fake)
    out = {k: tmp_path / k for k in ("m.ply", "t.tum", "r.json")}
    assert cli.main(["x.bin", "--device", "CPU:0", "--close-loops", "--voxel-size", "0.04",
                     "--out-mesh", str(out["m.ply"]), "--out-traj", str(out["t.tum"]),
                     "--json", str(out["r.json"])]) == 0
    rep = json.loads(out["r.json"].read_text())["loop_closure"]
    assert rep["matches_used"] == 1 and rep["largest_correction_m"] == pytest.approx(0.5)
    last = [float(v) for v in out["t.tum"].read_text().split("\n")[-2].split()]
    assert last[1] == pytest.approx(seen["poses"][-1, 0, 3] + 0.5, abs=1e-4)
    assert out["m.ply"].stat().st_size > 0


def test_thinning_removes_no_more_candidates_than_it_has_to(monkeypatch):
    poses, ts = np.tile(np.eye(4), (600, 1, 1)), np.arange(600) * 0.2
    nodes = np.arange(0, 600, 10)
    monkeypatch.setattr(G, "Submaps", lambda *a: None)
    monkeypatch.setattr(G, "_register_candidate", lambda c: None)
    cfg = G.PoseGraphConfig(candidate_every=1)
    total = len(G.find_candidates(poses, ts, nodes, cfg))
    for limit in (total - 1, total // 2, total // 5):
        cfg.max_candidates = limit
        _, _, n = G.find_edges(None, None, poses, ts, nodes, cfg)
        assert limit / 3 < n <= limit
