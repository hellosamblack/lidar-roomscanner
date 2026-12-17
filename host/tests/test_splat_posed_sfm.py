"""Phone-posed images -> sparse model (#159). Synthetic database, no capture needed."""
import sqlite3
import struct
import zlib

import numpy as np
import pytest

from roomscan.rtabmap_db import RtabmapDatabaseError
from roomscan.splat import posed_sfm
from roomscan.splat.posed_sfm import _parse_calibration, _pose_shift, load_rtabmap_database

LOCAL = np.array([[0, 0, 1, 0], [-1, 0, 0, 0], [0, -1, 0, 0]], "<f4")   # optical axes in the phone body
K = np.array([[459.0, 0, 321], [0, 460, 239], [0, 0, 1]])


def _calib(kind=0):
    return (struct.pack("<11i", 0, 23, 10, kind, 640, 480, 9, 0, 0, 0, 12)
            + K.astype("<f8").tobytes() + LOCAL.tobytes())


def _db(path, *, calib=None, image=b"\xff\xd8jpeg"):
    poses = np.zeros((2, 3, 4), "<f4")
    poses[:, :3, :3] = np.eye(3)
    poses[1, :, 3] = 1, 2, 3
    with sqlite3.connect(path) as db:
        db.execute("create table Admin (opt_ids, opt_poses)")
        db.execute("create table Node (id, stamp)")
        db.execute("create table Data (id, image, calibration)")
        db.execute("insert into Admin values (?,?)", (zlib.compress(np.array([4, 7], "<i4").tobytes()),
                                                      zlib.compress(poses.tobytes())))
        db.executemany("insert into Node values (?,?)", [(4, 10.0), (5, 10.5), (7, 11.0)])
        db.executemany("insert into Data values (?,?,?)",
                       [(i, image, calib or _calib()) for i in (4, 5, 7)])
    return path


def test_database_images_are_paired_with_their_own_pose(tmp_path):
    cap = load_rtabmap_database(_db(tmp_path / "a.db"), tmp_path / "img")
    assert [f.frame_id for f in cap.frames] == ["4", "7"]          # 5 has no optimized pose
    assert (tmp_path / "img/000007.jpg").read_bytes() == b"\xff\xd8jpeg"
    f = cap.frames[1]
    np.testing.assert_allclose(f.camera_center_world(), [1, 2, 3], atol=1e-6)
    right, down, forward = f.camera_basis_world()
    np.testing.assert_allclose(forward, [1, 0, 0], atol=1e-6)      # phone body x is the view direction
    np.testing.assert_allclose(down, [0, 0, -1], atol=1e-6)        # map up is +Z
    np.testing.assert_allclose(f.k, K)
    assert (f.width, f.height, f.timestamp) == (640, 480, 11.0)


@pytest.mark.parametrize("blob", [None, b"short", _calib(kind=1), _calib()[:-4]])
def test_calibration_we_do_not_understand_is_refused(blob):
    with pytest.raises(RtabmapDatabaseError):
        _parse_calibration(blob, "x")


def test_non_jpeg_image_is_refused(tmp_path):
    with pytest.raises(RtabmapDatabaseError, match="not a JPEG"):
        load_rtabmap_database(_db(tmp_path / "a.db", image=b"\x89PNG"), tmp_path / "img")


def test_pose_shift_ignores_a_whole_model_move_but_sees_one_camera(tmp_path):
    class Img:
        has_pose = True

        def __init__(self, name, c):
            self.name, self.c = name, c

        def projection_center(self):
            return self.c

    class Frame:
        def __init__(self, c):
            self.c = c

        def camera_center_world(self):
            return self.c

    old = np.random.default_rng(0).normal(size=(40, 3))
    frames = {str(i): Frame(c) for i, c in enumerate(old)}

    def shift(new):
        rec = type("R", (), {"images": {i: Img(str(i), c) for i, c in enumerate(new)}})
        return _pose_shift(rec, frames)

    moved = shift(old * 0.5 + 3.0)
    assert moved["pose_shift_max_m"] == 0.0 and moved["pose_shift_scale"] == 2.0
    bent = old.copy()
    bent[5, 0] += 0.3
    assert shift(bent)["pose_shift_max_m"] == pytest.approx(0.3, abs=0.03)


def test_known_poses_triangulate_a_textured_scene(tmp_path):
    """Real COLMAP on rendered views of a random-dot wall: points land on the wall, at true scale."""
    pycolmap = pytest.importorskip("pycolmap")
    import cv2
    from roomscan.splat.posed import PosedCapture, PosedFrame
    del pycolmap
    tex = cv2.GaussianBlur(np.random.default_rng(1).integers(0, 255, (900, 1200), np.uint8), (0, 0), 3)
    tex = cv2.normalize(tex, None, 0, 255, cv2.NORM_MINMAX)
    k = np.array([[400.0, 0, 240], [0, 400, 180], [0, 0, 1]])
    frames = []
    for i in range(6):
        T = np.eye(4)
        T[0, 3] = -0.1 * i                                         # camera slides right, wall at z = 2 m
        H = k @ np.column_stack([[0.003, 0, 0], [0, 0.003, 0], [-1.8 - 0.1 * i, -1.35, 2.0]])
        p = tmp_path / "img" / f"{i}.jpg"
        p.parent.mkdir(exist_ok=True)
        cv2.imwrite(str(p), cv2.warpPerspective(tex, H, (480, 360)))
        frames.append(PosedFrame(str(i), p, 480, 360, k, T))
    r = posed_sfm.triangulate_known_poses(PosedCapture("t", tuple(frames), "w"), tmp_path / "w",
                                          refine_rounds=0)
    import pycolmap
    z = np.array([p.xyz[2] for p in pycolmap.Reconstruction(r["model_dir"]).points3D.values()])
    assert r["images_registered"] == 6 and len(z) > 100
    assert np.median(z) == pytest.approx(2.0, abs=0.02)
