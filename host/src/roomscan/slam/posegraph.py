"""Offline loop-closure pass over a finished frame-to-model trajectory (#110).

Finds places the scanner visited twice, registers the two visits against each
other, and spreads the disagreement back along the path.

Rotation is taken from the trajectory as given: the mapper runs translation-only
ICP on the SFLP attitude, which beats free 6-DoF rotation on this sensor. With
rotations fixed the graph is LINEAR in the node positions, so it is one weighted
least-squares solve and needs no nonlinear backend.

Scoring trap: `horizontal_closure_m` is the first-to-last-pose gap, so an edge
touching either end of the recording closes it by construction. `exclude_ends_s`
keeps those edges out; any closure quoted as evidence must use it.
"""
from __future__ import annotations

import multiprocessing as mp
import os
import tempfile
from dataclasses import dataclass, field, replace
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

from ..deproject import Deprojector
from .frames import world_up


@dataclass
class PoseGraphConfig:
    node_every: int = 10               # frames per graph node
    submap_half: int = 20              # frames either side of a node in its submap
    submap_stride: int = 2
    max_depth_m: float = 5.0
    min_confidence: float = 5.0
    candidate_every: int = 3           # only every Nth node looks for revisits
    revisit_sep_s: float = 0.0         # per node, keep only the nearest of revisits this close in time
    max_candidates: int = 1200         # thin revisits (nearest kept) past this many
    min_gap_s: float = 15.0            # closer in time than this is odometry, not a revisit
    search_base_m: float = 0.6         # revisit radius: base + rate * path walked between
    search_rate: float = 0.04
    search_max_m: float = 4.0
    vertical_ratio: float = 0.5        # vertical search extent as a share of the radius
    max_view_deg: float = 45.0
    exclude_ends_s: float = 0.0
    max_source_points: int = 2500
    coarse_step_m: float = 0.35        # multi-start spacing
    min_fitness: float = 0.65          # share of source points matched within 5 cm
    max_rmse_m: float = 0.02
    min_margin: float = 0.05           # fitness lead over the best different solution
    odom_var_per_m: float = 0.01       # odometry random walk, m^2 per metre walked
    loop_sigma_m: float = 0.05
    refine: bool = True                # second round, around the corrected path
    refine_radius_m: float = 0.6       # places are close by then, so search near and
    refine_min_fitness: float = 0.55   # accept less overlap than the first round may
    max_edge_error: float = 3.0        # sigmas; larger after optimisation = wrong edge


@dataclass
class LoopEdge:
    i: int                             # node indices, i earlier than j
    j: int
    delta: np.ndarray                  # measured t_j - t_i (world axes, metres)
    info: np.ndarray                   # 3x3, unit-trace-scaled observability
    fitness: float
    rmse: float
    margin: float
    correction: np.ndarray             # delta minus what odometry said


@dataclass
class PoseGraphResult:
    poses: np.ndarray
    nodes: np.ndarray
    edges: list[LoopEdge] = field(default_factory=list)
    rejected: list[LoopEdge] = field(default_factory=list)
    candidates: int = 0


def grid_normals(pts: np.ndarray, valid: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Per-zone normals from the organised grid; zones beside a depth edge are dropped."""
    n = np.zeros_like(pts)
    ok = np.zeros(valid.shape, bool)
    du = pts[1:-1, 2:] - pts[1:-1, :-2]
    dv = pts[2:, 1:-1] - pts[:-2, 1:-1]
    c = np.cross(du, dv)
    norm = np.linalg.norm(c, axis=-1)
    z = pts[1:-1, 1:-1, 2]
    smooth = (np.abs(du[..., 2]) < 0.25 * z) & (np.abs(dv[..., 2]) < 0.25 * z)
    good = (valid[1:-1, 1:-1] & valid[1:-1, 2:] & valid[1:-1, :-2]
            & valid[2:, 1:-1] & valid[:-2, 1:-1] & (norm > 1e-9) & smooth)
    n[1:-1, 1:-1][good] = c[good] / norm[good][:, None]
    ok[1:-1, 1:-1] = good
    return n, ok


class Submaps:
    """World-oriented point/normal clouds around a node, relative to the node position."""

    def __init__(self, depth_mm, confidence, poses, cfg: PoseGraphConfig):
        h, w = depth_mm.shape[1:]
        self._dep = Deprojector(w, h, max_range_mm=cfg.max_depth_m * 1000.0)
        self._depth, self._conf, self._poses, self._cfg = depth_mm, confidence, poses, cfg
        self._cache: dict[int, tuple] = {}

    def get(self, frame: int):
        if frame not in self._cache:
            cfg, P, N = self._cfg, [], []
            origin = self._poses[frame][:3, 3]
            lo = max(0, frame - cfg.submap_half)
            hi = min(len(self._poses), frame + cfg.submap_half + 1)
            for k in range(lo, hi, cfg.submap_stride):
                pts, valid = self._dep.grid(self._depth[k])
                if self._conf is not None:
                    valid = valid & (self._conf[k] >= cfg.min_confidence)
                nrm, ok = grid_normals(pts, valid)
                R, t = self._poses[k][:3, :3], self._poses[k][:3, 3]
                P.append(pts[ok] @ R.T + (t - origin))
                N.append(nrm[ok] @ R.T)
            p, n = np.concatenate(P), np.concatenate(N)
            if len(p):                 # one point per 4 cm cell: even coverage, less work
                _, keep = np.unique(np.floor(p / 0.04).astype(np.int32), axis=0, return_index=True)
                p, n = p[keep], n[keep]
            self._cache[frame] = (p, n, cKDTree(p) if len(p) else None)
        return self._cache[frame]


def _icp(src_p, src_n, tgt_p, tgt_n, tree, t, radius, iters):
    """Translation-only point-to-plane; matches need agreeing normals."""
    info, fit, rmse = np.zeros((3, 3)), 0.0, np.inf
    for _ in range(iters):
        q = src_p + t
        dist, idx = tree.query(q, distance_upper_bound=radius)
        m = np.isfinite(dist)
        m[m] = np.einsum("ij,ij->i", src_n[m], tgt_n[idx[m]]) > 0.8
        if m.sum() < 50:
            return t, 0.0, np.inf, info
        n = tgt_n[idx[m]]
        r = np.einsum("ij,ij->i", n, q[m] - tgt_p[idx[m]])
        w = 1.0 / (1.0 + (r / (0.3 * radius)) ** 2)
        info = (n * w[:, None]).T @ n
        fit, rmse = float(m.mean()), float(np.sqrt(np.mean(r ** 2)))
        ev, V = np.linalg.eigh(info)
        ev = np.maximum(ev, ev[-1] * 0.02)     # bound the step along unobserved axes
        dt = -V @ ((V.T @ (n * (w * r)[:, None]).sum(0)) / ev)
        t = t + dt
        if np.linalg.norm(dt) < 1e-5:
            break
    return t, fit, rmse, info


def register_submaps(a, b, guess, radius_m, cfg: PoseGraphConfig):
    """Position of submap `b` relative to `a`, searched within `radius_m` of `guess`.

    Returns (delta, fitness, rmse, info, margin) or None. `margin` is the fitness
    lead over the best solution more than 20 cm away: a corridor or a repeated
    room scores well in several places and must not become a confident edge."""
    pa, na, tree = a
    pb, nb, _ = b
    if tree is None or len(pb) < 300 or len(pa) < 300:
        return None
    rng = np.random.default_rng(0)
    s = rng.permutation(len(pb))
    coarse, fine = s[:500], s[:cfg.max_source_points]
    k = int(np.ceil(radius_m / cfg.coarse_step_m))
    off = np.arange(-k, k + 1) * cfg.coarse_step_m
    up = world_up()
    kv = max(1, int(np.ceil(radius_m * cfg.vertical_ratio / cfg.coarse_step_m)))
    starts = [guess + np.array([x, 0.0, z]) + v * up
              for x in off for z in off if np.hypot(x, z) <= radius_m + 1e-9
              for v in np.arange(-kv, kv + 1) * cfg.coarse_step_m]
    found = []
    for t0 in starts:
        t, fit, _, _ = _icp(pb[coarse], nb[coarse], pa, na, tree, t0, 0.30, 12)
        if fit > 0.3:
            found.append(t)
    uniq: list[np.ndarray] = []
    for t in found:
        if all(np.linalg.norm(t - u) > 0.08 for u in uniq):
            uniq.append(t)
    scored = []
    for t in uniq:
        t, _, _, _ = _icp(pb[coarse], nb[coarse], pa, na, tree, t, 0.12, 12)
        t, fit, rmse, info = _icp(pb[fine], nb[fine], pa, na, tree, t, 0.05, 15)
        scored.append((fit, rmse, t, info))
    if not scored:
        return None
    scored.sort(key=lambda x: -x[0])
    fit, rmse, t, info = scored[0]
    other = [x[0] for x in scored[1:] if np.linalg.norm(x[2] - t) > 0.20]
    tr = np.trace(info)
    return t, fit, rmse, (info * 3.0 / tr if tr > 0 else info), fit - (max(other) if other else 0.0)


def find_candidates(poses, ts, nodes, cfg: PoseGraphConfig) -> list[tuple[int, int, float]]:
    """(i, j, search radius) for non-adjacent nodes that may see the same place."""
    P, f, t = poses[nodes, :3, 3], poses[nodes, :3, 2], ts[nodes] - ts[0]
    up = world_up()
    step = np.linalg.norm(np.diff(poses[:, :3, 3], axis=0), axis=1)
    walked = np.concatenate([[0.0], np.cumsum(step)])[nodes]
    keep = (t >= cfg.exclude_ends_s) & (t <= (ts[-1] - ts[0]) - cfg.exclude_ends_s)
    cos = np.cos(np.radians(cfg.max_view_deg))
    out = []
    s = cfg.candidate_every
    for i in range(0, len(nodes), s):
        near = []
        for j in range(i + s, len(nodes), s):
            if not (keep[i] and keep[j]) or t[j] - t[i] < cfg.min_gap_s or f[i] @ f[j] < cos:
                continue
            d = P[j] - P[i]
            d = d - (d @ up) * up
            r = min(cfg.search_max_m, cfg.search_base_m + cfg.search_rate * (walked[j] - walked[i]))
            if np.linalg.norm(d) <= r:
                near.append((float(np.linalg.norm(d)), j, r))
        taken: list[float] = []
        for _, j, r in sorted(near):
            if cfg.revisit_sep_s <= 0.0 or all(abs(t[j] - u) >= cfg.revisit_sep_s for u in taken):
                taken.append(t[j])
                out.append((i, j, r))
    return out


def optimise(positions, walked, edges: list[LoopEdge], cfg: PoseGraphConfig):
    """Least-squares node positions, dropping the worst edge until all are consistent."""
    n, kept, dropped = len(positions), list(edges), []
    if not kept:
        return positions.copy(), kept, dropped
    steps = np.diff(positions, axis=0)
    w_odom = 1.0 / (cfg.odom_var_per_m * np.maximum(np.diff(walked), 0.01))
    while True:
        H, g = np.zeros((3 * n, 3 * n)), np.zeros(3 * n)

        def add(i, j, L, d):
            for a, sa in ((i, -1.0), (j, 1.0)):
                g[3 * a:3 * a + 3] += sa * (L @ d)
                for b, sb in ((i, -1.0), (j, 1.0)):
                    H[3 * a:3 * a + 3, 3 * b:3 * b + 3] += sa * sb * L
        for k in range(n - 1):
            add(k, k + 1, w_odom[k] * np.eye(3), steps[k])
        for e in kept:
            add(e.i, e.j, e.info / cfg.loop_sigma_m ** 2, e.delta)
        H[:3, :3] += 1e6 * np.eye(3)           # gauge: hold the first node
        g[:3] += 1e6 * positions[0]
        x = np.linalg.solve(H, g).reshape(n, 3)
        if not kept:
            return x, kept, dropped
        err = [float(np.sqrt(max(0.0, (r := x[e.j] - x[e.i] - e.delta) @ e.info @ r)) / cfg.loop_sigma_m)
               for e in kept]
        worst = int(np.argmax(err))
        if err[worst] <= cfg.max_edge_error:
            return x, kept, dropped
        dropped.append(kept.pop(worst))


_job = None      # (maps, positions, nodes, cfg) for this process


def _init_worker(folder, poses, nodes, cfg):
    global _job
    depth = np.load(Path(folder) / "depth.npy", mmap_mode="r")
    conf = Path(folder) / "conf.npy"
    conf = np.load(conf, mmap_mode="r") if conf.exists() else None
    _job = (Submaps(depth, conf, poses, cfg), poses[nodes, :3, 3], nodes, cfg)


def _register_candidate(c):
    maps, P, nodes, cfg = _job
    i, j, r = c
    got = register_submaps(maps.get(nodes[i]), maps.get(nodes[j]), P[j] - P[i], r, cfg)
    if got is None:
        return None
    delta, fit, rmse, info, margin = got
    return LoopEdge(i, j, delta, info, fit, rmse, margin, delta - (P[j] - P[i]))


def find_edges(depth_mm, confidence, poses, ts, nodes, cfg: PoseGraphConfig, workers: int = 1):
    """Register every candidate pair. Returns (usable, weak, candidate count).

    `workers` > 1 uses spawned processes: threads were 4x slower here (the GIL),
    and forking after Open3D has run can deadlock the child."""
    global _job
    cand = find_candidates(poses, ts, nodes, cfg)
    while len(cand) > cfg.max_candidates and cfg.candidate_every < len(nodes):
        # In small steps: one big cut took 1343 candidates to 240 and left only 2
        # of 24 usable matches to steer a whole recording.
        cfg = (replace(cfg, revisit_sep_s=max(1.0, 1.5 * cfg.revisit_sep_s)) if cfg.revisit_sep_s < 10.0
               else replace(cfg, candidate_every=2 * cfg.candidate_every))
        cand = find_candidates(poses, ts, nodes, cfg)
    if workers > 1 and len(cand) >= 4 * workers:
        with tempfile.TemporaryDirectory() as tmp:
            np.save(Path(tmp) / "depth.npy", np.asarray(depth_mm, np.float32))
            if confidence is not None:
                np.save(Path(tmp) / "conf.npy", np.asarray(confidence, np.float32))
            with mp.get_context("spawn").Pool(workers, _init_worker, (tmp, poses, nodes, cfg)) as pool:
                found = pool.map(_register_candidate, cand, chunksize=4)
    else:
        _job = (Submaps(depth_mm, confidence, poses, cfg), poses[nodes, :3, 3], nodes, cfg)
        try:
            found = [_register_candidate(c) for c in cand]
        finally:
            _job = None
    good, weak = [], []
    for e in found:
        if e is not None:
            ok = (e.fitness >= cfg.min_fitness and e.rmse <= cfg.max_rmse_m
                  and e.margin >= cfg.min_margin)
            (good if ok else weak).append(e)
    return good, weak, len(cand)


def close_loops(depth_mm, confidence, poses, ts, cfg: PoseGraphConfig | None = None,
                workers: int = 1) -> PoseGraphResult:
    """Corrected copy of `poses` (camera-to-world, N x 4 x 4)."""
    cfg = cfg or PoseGraphConfig()
    poses, ts = np.asarray(poses, np.float64), np.asarray(ts, np.float64)
    nodes = np.unique(np.r_[np.arange(0, len(poses), cfg.node_every), len(poses) - 1])
    good, weak, n_cand = find_edges(depth_mm, confidence, poses, ts, nodes, cfg, workers)
    first = _apply(poses, nodes, good, weak, n_cand, cfg)
    if not (cfg.refine and first.edges):
        return first
    near = replace(cfg, search_base_m=cfg.refine_radius_m, search_rate=0.0,
                   min_fitness=cfg.refine_min_fitness)
    good, weak, n_near = find_edges(depth_mm, confidence, first.poses, ts, nodes, near, workers)
    # Offsets are absolute, so both rounds are solved together from the original path.
    extra = [e for e in good if np.linalg.norm(e.correction) < cfg.refine_radius_m]
    return _apply(poses, nodes, first.edges + extra, first.rejected + weak, n_cand + n_near, cfg)


def _apply(poses, nodes, good, weak, n_cand, cfg) -> PoseGraphResult:
    P = poses[nodes, :3, 3]
    step = np.linalg.norm(np.diff(poses[:, :3, 3], axis=0), axis=1)
    walked = np.concatenate([[0.0], np.cumsum(step)])
    x, kept, dropped = optimise(P, walked[nodes], good, cfg)
    shift = np.stack([np.interp(np.arange(len(poses)), nodes, (x - P)[:, a])
                      for a in range(3)], 1)
    out = poses.copy()
    out[:, :3, 3] += shift
    return PoseGraphResult(out, nodes, kept, weak + dropped, n_cand)


def correct_run(frames, mapper, ts, *, device="CPU:0", workers: int | None = None,
                cfg: PoseGraphConfig | None = None):
    """Close loops over a finished `Mapper` run and rebuild its map.

    `frames` are the loader's tuples, one per pose in `mapper.trajectory`.
    The rebuild defaults to the CPU because the tracked map is still alive on the
    compute device, and a room-sized pair does not fit in 8 GB of VRAM.
    Returns (result, rebuilt TsdfMap or None when nothing matched, report)."""
    from .tsdf import TsdfMap
    before = np.stack(mapper.trajectory)
    conf = None if frames[0][2] is None else np.stack([f[2] for f in frames])
    if workers is None:
        workers = max(1, (os.cpu_count() or 2) - 2)
    r = close_loops(np.stack([f[0] for f in frames]), conf, before, ts, cfg, workers=workers)
    used, _ = mapper._tsdf.block_usage()
    report = {
        "enabled": True, "revisits_compared": r.candidates, "matches_used": len(r.edges),
        "largest_correction_m": float(np.linalg.norm((r.poses - before)[:, :3, 3], axis=1).max()),
        "start_end_gap_before_m": float(np.linalg.norm(before[-1, :3, 3] - before[0, :3, 3])),
        "start_end_gap_after_m": float(np.linalg.norm(r.poses[-1, :3, 3] - r.poses[0, :3, 3])),
        "blocks_before": used, "blocks_after": used}
    if not r.edges:
        return r, None, report
    old = mapper._tsdf
    grid = TsdfMap(voxel_size=old.voxel_size, weight_threshold=old.weight_threshold,
                   block_count=old.block_count, device=device)
    for frame, lost, pose in zip(frames, mapper.lost_flags, r.poses):
        if lost:                       # its pose is a frozen guess, as in the live path
            continue
        color = None if frame[1] is None else mapper._reflectance_color(frame[1])
        grid.integrate(mapper._gate_confidence(frame[0], frame[2]), mapper._intr,
                       np.linalg.inv(pose), color=color)
    report["blocks_after"] = grid.block_usage()[0]
    return r, grid, report
