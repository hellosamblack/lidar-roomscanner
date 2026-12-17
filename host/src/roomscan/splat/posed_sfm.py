"""Sparse model from frames whose camera poses are already known (#159).

COLMAP's incremental mapper drops frames it cannot place from texture alone, and
blank painted walls give it little to go on. Here the poses come from RTAB-Map
(ARCore tracking plus loop closure) and stay fixed; COLMAP only matches features
and triangulates the seed points the splat trainer needs. Every frame is kept.

Phone poses are good to a centimetre or so, which is more than a pixel of blur, so
`refine_rounds` then adjusts poses and points together, starting from them. That
is a free adjustment, not a pose prior: `pose_shift_*` says how far it moved.
"""
from __future__ import annotations

import sqlite3
import struct
from pathlib import Path

import numpy as np

from ..rtabmap_db import RtabmapDatabaseError, read_optimized_trajectory
from .posed import PosedCapture, PosedFrame
from .sfm import SfmError


def _parse_calibration(blob: bytes, where: str):
    """(K, width, height, base_T_optical) from an RTAB-Map mono CameraModel blob."""
    if not blob or len(blob) < 44:
        raise RtabmapDatabaseError(f"{where}: no camera calibration")
    head = struct.unpack("<11i", blob[:44])
    width, height, n_k, n_d, n_r, n_p, n_local = head[4:]
    size = 44 + 8 * (n_k + n_d + n_r + n_p) + 4 * n_local
    if head[3] != 0 or n_k != 9 or n_local != 12 or len(blob) != size:
        raise RtabmapDatabaseError(f"{where}: unsupported calibration layout {head}, {len(blob)} bytes")
    K = np.frombuffer(blob, "<f8", 9, 44).reshape(3, 3).copy()
    local = np.eye(4)
    local[:3] = np.frombuffer(blob, "<f4", 12, size - 48).reshape(3, 4)
    return K, width, height, local


def load_rtabmap_database(db_path: str | Path, image_dir: str | Path) -> PosedCapture:
    """Write a database's images to `image_dir` and pair each with its optimized pose.

    Reads the phone's `.db` directly, so no `rtabmap-export` step is needed. Nodes
    without an optimized pose are left out."""
    db_path, image_dir = Path(db_path), Path(image_dir)
    traj = read_optimized_trajectory(db_path)
    image_dir.mkdir(parents=True, exist_ok=True)
    frames = []
    with sqlite3.connect(f"file:{db_path.resolve().as_posix()}?mode=ro", uri=True) as db:
        for node, stamp, pose in zip(traj.node_ids, traj.timestamps_s, traj.poses):
            row = db.execute("SELECT image, calibration FROM Data WHERE id=?", (int(node),)).fetchone()
            if row is None or not row[0]:
                continue
            if row[0][:2] != b"\xff\xd8":
                raise RtabmapDatabaseError(f"{db_path}: node {node} image is not a JPEG")
            K, w, h, local = _parse_calibration(row[1], f"{db_path}: node {node}")
            path = image_dir / f"{int(node):06d}.jpg"
            path.write_bytes(row[0])
            T = pose @ local
            T[:3, :3] = _nearest_rotation(T[:3, :3])       # stored as float32
            frames.append(PosedFrame(
                frame_id=str(int(node)), image_path=path, width=w, height=h, k=K,
                pose_camera_from_world=np.linalg.inv(T), timestamp=float(stamp),
                timestamp_domain="rtabmap_node_stamp_s"))
    return PosedCapture(source=str(db_path), frames=tuple(frames), world_frame="rtabmap_map")


def _nearest_rotation(R: np.ndarray) -> np.ndarray:
    U, _, Vt = np.linalg.svd(R)
    return U @ Vt


def _pose_shift(rec, by_name) -> dict:
    """How far adjustment moved the cameras, after removing one overall move and scale."""
    from ..trajectory_compare import _rigid_umeyama
    pairs = [(i.projection_center(), by_name[i.name].camera_center_world())
             for i in rec.images.values() if i.has_pose]
    new, old = (np.array(x) for x in zip(*pairs))
    R, t, scale = _rigid_umeyama(new, old, allow_scale=True)[:3]
    d = np.linalg.norm((scale * (R @ new.T)).T + t - old, axis=1)
    return {"pose_shift_median_m": round(float(np.median(d)), 4),
            "pose_shift_max_m": round(float(d.max()), 4), "pose_shift_scale": round(float(scale), 4)}


def triangulate_known_poses(capture: PosedCapture, work_dir: str | Path, *,
                            matcher: str = "exhaustive", sequential_overlap: int = 10,
                            max_num_features: int = 8192, refine_rounds: int = 3,
                            log=lambda m: None) -> dict:
    """COLMAP model in `work_dir/sparse/posed` built from the capture's poses.

    All images must sit in one directory. Returns the same stats keys as `run_sfm`."""
    import pycolmap

    work_dir = Path(work_dir)
    out = work_dir / "sparse" / "posed"
    out.mkdir(parents=True, exist_ok=True)
    db_path = work_dir / "database.db"
    db_path.unlink(missing_ok=True)
    by_name = {f.image_path.name: f for f in capture.frames}
    image_dir = capture.frames[0].image_path.parent
    if any(f.image_path.parent != image_dir for f in capture.frames) or len(by_name) != len(capture.frames):
        raise SfmError("posed frames must be uniquely named files in one directory")

    log(f"[sfm] extracting SIFT features ({len(by_name)} posed images, CPU)")
    feo = pycolmap.FeatureExtractionOptions()
    feo.sift.max_num_features = max_num_features
    reader = pycolmap.ImageReaderOptions()
    reader.camera_model = "PINHOLE"
    pycolmap.extract_features(db_path, image_dir, image_names=sorted(by_name),
                              camera_mode=pycolmap.CameraMode.PER_IMAGE, reader_options=reader,
                              extraction_options=feo, device=pycolmap.Device.cpu)
    rec = pycolmap.Reconstruction()
    with pycolmap.Database.open(db_path) as db:
        cameras = {c.camera_id: c for c in db.read_all_cameras()}
        for image in db.read_all_images():
            f, cam = by_name[image.name], cameras[image.camera_id]
            if (cam.width, cam.height) != (f.width, f.height):
                raise SfmError(f"{image.name} is {cam.width}x{cam.height} but its calibration "
                               f"is for {f.width}x{f.height}")
            cam.params = [f.k[0, 0], f.k[1, 1], f.k[0, 2], f.k[1, 2]]
            cam.has_prior_focal_length = True      # matching then verifies with real intrinsics
            db.update_camera(cam)
            rec.add_camera_with_trivial_rig(cam)
            rec.add_image_with_trivial_frame(
                pycolmap.Image(name=image.name, camera_id=image.camera_id, image_id=image.image_id),
                pycolmap.Rigid3d(f.pose_camera_from_world[:3]))
    log(f"[sfm] matching ({matcher})")
    if matcher == "exhaustive":
        pycolmap.match_exhaustive(db_path, device=pycolmap.Device.cpu)
    else:
        pairing = pycolmap.SequentialPairingOptions()
        pairing.overlap = sequential_overlap
        pairing.quadratic_overlap = True
        pycolmap.match_sequential(db_path, pairing_options=pairing, device=pycolmap.Device.cpu)
    log("[sfm] triangulating with poses held fixed")
    rec = pycolmap.triangulate_points(rec, db_path, image_dir, out)
    for k in range(refine_rounds if rec.num_points3D() else 0):
        log(f"[sfm] adjusting poses, round {k + 1}/{refine_rounds}")
        opts = pycolmap.BundleAdjustmentOptions()
        opts.refine_focal_length = opts.refine_principal_point = opts.refine_extra_params = False
        pycolmap.bundle_adjustment(rec, opts)
        rec = pycolmap.triangulate_points(rec, db_path, image_dir, out)   # better poses, more matches fit
    shift = _pose_shift(rec, by_name)
    rec.write(out)
    if rec.num_points3D() < 100:
        raise SfmError(f"only {rec.num_points3D()} points triangulated from known poses; "
                       "check that the images and poses belong together")
    n, seen = len(by_name), sum(1 for i in rec.images.values() if i.num_points3D > 0)
    return {"images_total": n, "images_registered": rec.num_reg_images(),
            "registered_ratio": round(rec.num_reg_images() / n, 3),
            "images_with_points": seen, "n_submodels": 1, "pose_source": capture.world_frame, "refine_rounds": refine_rounds, **shift,
            "points3D": rec.num_points3D(),
            "mean_track_length": round(rec.compute_mean_track_length(), 2),
            "mean_reprojection_error": round(rec.compute_mean_reprojection_error(), 3),
            "model_dir": str(out)}
