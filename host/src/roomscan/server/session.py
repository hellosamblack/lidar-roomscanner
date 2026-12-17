"""Real-time roomscanner session state, runners, math and serialization."""
from __future__ import annotations

import asyncio
import base64
import itertools
import json
import logging
import math
import os
import queue
import re
import shlex
import shutil
import socket
import struct
import subprocess
import sys
import tempfile
import threading
import time
import weakref
import zlib
from collections import deque
from contextlib import suppress
from dataclasses import asdict, dataclass, field, replace
from enum import StrEnum
from typing import assert_never
from pathlib import Path

import numpy as np
from fastapi import WebSocket

from ..colors import amber, gray, turbo
from .. import commstatus
from ..config import ViewerConfig
from ..control import (
    CommandClient,
    CommandDispatcher,
    _manual_params_to_wire,
    _POWER_MODE_TO_WIRE,
    _RANGING_MODE_TO_WIRE,
)
from ..decoder import StreamDecoder
from ..deproject import Deprojector
from ..domain import CV, Bearing, Cloud, CvWorld, HostMono, Rotation, Twist, View, bearing_delta, now_mono
from ..domain import elapsed_s as mono_elapsed_s
from ..ir_image import ir_range, reflectance_to_rgb
from ..logbus import LogBus
from ..magcal import MagCalibration
from ..magsweep import (
    MagSweepSession,
    assign_cells,
    build_report as build_magcal_report,
    calibrated_directions,
    calibrated_norms,
    motion_state,
    view_calibration,
)
from ..metrics import MetricsRegistry, MetricsSnapshot, ResourceSampler
from ..flatfield import FlatFieldSet
from ..pipeline import TransformStage
from ..reader import _Pacer, _run_reader, follow_camera_target
from ..protocol import (
    HEADER_SIZE,
    MAGIC,
    CommandCode,
    EventCode,
    FrameHeader,
    FrameType,
    ProtocolError,
    RangingConfigAck,
    ResultCode,
    StandbyLevel,
    StreamId,
)
from ..sensors import (
    AXIS_CONVENTION,
    SensorState,
    YawFusion,
    absolute_heading,
    boresight_view_deg,
    display_rotation,
    graft_yaw,
    gravity_body_from_imu_raw,
    ir_gravity_residual_deg,
    ir_gravity_rot,
    quat_mul,
    quat_pitch_alt_deg,
    quat_pitch_deg,
    quat_roll_alt_deg,
    quat_roll_deg,
    quat_to_matrix,
    quat_yaw_alt_deg,
    quat_yaw_deg,
    tilt_from_down_deg,
    triad_roll_deg,
    wrap180,
)
from .. import profiles
from .. import thumbs as thumbs_mod
from ..motion import coherence
from ..sources import FileSource, Recorder, SerialSource, UdpSource, get_best_source
from ..slam.config import DetailedSlamPreset, preferred_device
from ..slam.detailed import (
    build_manifest,
    estimate_seconds,
    sidecar_paths,
    sidecar_status,
    write_manifest_atomic,
    delete_sidecar as detailed_delete_sidecar,
    rename_sidecar as detailed_rename_sidecar,
)
from ..slam.meshprep import MeshPrep
from ..slam.viewmesh import (DEFAULT_BYTE_CEILING as VIEW_BYTE_CEILING,
                             DEFAULT_VERTEX_BUDGET as VIEW_VERTEX_BUDGET, ViewMeshJob)
from ..slam.metrics import write_tum
from ..slam.frames import baro_height_m
from ..slam.detailed_proc import BuildProcess, PackedMesh, PlyMesh as _PlyRef
from ..splat import list_splats as list_splats_on_disk
from ..splat import list_source_videos, slugify, splat_defaults
from ..thin_render import (
    DEFAULT_JPEG_QUALITY,
    THIN_HEIGHT,
    THIN_POINT_SIZE_MAX,
    THIN_POINT_SIZE_MIN,
    THIN_WIDTH,
    ThinCamera,
    ThinRenderer,
    ThinRenderUnavailable,
    ThinViewConfig,
    extract_ir_full,
    extract_ir_grid,
    image_scene,
    jpeg_available,
    points_scene,
    unpack_mesh_scene,
    warm_jpeg_import,
)
from ..viewer import Stats, resolve_args
from ..weather import FALLBACK_MSL_PA, MslPressure

log = logging.getLogger("roomscan.web")

REPO_ROOT = Path(__file__).resolve().parents[4]

def _get_app_state():
    from .app import app
    return app.state

def _bc():
    from . import ws_broadcaster
    return ws_broadcaster

# Binary message type tags (first 4 bytes, little-endian uint32).
TAG_POINT_CLOUD = 1
TAG_IR_IMAGE = 2
TAG_MESH = 3               # SLAM reconstruction mesh (web Phase 4)
TAG_SURFACE = 4            # surface-interpolated point cloud (grid + triangles)
TAG_MAGPOSE = 5            # 30 Hz magcal pose/field sample (magcal 3D feedback)

# Broadcast cadences (seconds). Point cloud paces the outer loop at a 30 Hz
# target (owner, 2026-07-16) -- the cap must sit at or above the source rate so
# it never down-samples the stream; a slower source just re-sends the last frame.
# IR and metrics run on their own slower elapsed-time gates off the same task.
POINT_INTERVAL = 1.0 / 30.0
IR_INTERVAL = 1.0 / 15.0
METRICS_INTERVAL = 1.0 / 4.0
#: Per-client cap on unsent bytes sitting in the asyncio transport's write
#: buffer before the heavy binary payloads start being dropped for that client
#: (#217). uvicorn's websocket send is `transport.write()` with no drain, so
#: without this the buffer is unbounded -- measured at 10.9 MB and climbing for
#: one stalled client, which is the ~7 s of IR latency the owner reported.
#:
#: 256 KB is ~4-5 POINT_CLOUD frames (~54 KB each at 54x42), i.e. ~150 ms of
#: slack at 30 Hz: wide enough to ride out ordinary scheduling jitter without
#: dropping anything on a healthy client, tight enough that the worst-case
#: added latency stays well under a second instead of growing without limit.
#:
#: This is a check-then-send gate, so the ACHIEVED bound is the cap plus one
#: tick's worth of payload that was already cleared to go -- measured against a
#: 4x-oversubscribed client, the backlog sawtooths between 0 and ~331 KB
#: (262144 + a 54 KB cloud + a 16 KB IR frame) and stays there indefinitely.
#: Quote 331 KB / ~0.2 s, not 256 KB, when reasoning about worst-case latency.
WS_BACKLOG_LIMIT_BYTES = 256 * 1024
#: Resolved asyncio transports, keyed weakly by websocket -- the closure walk in
#: `_ws_transport` is not free and runs per client per frame otherwise. Weak so a
#: disconnected client's entry disappears with it, no `_drop_client` bookkeeping.
_WS_TRANSPORT_CACHE: "weakref.WeakKeyDictionary" = weakref.WeakKeyDictionary()
# `/ws-thin` render cadence (#194). Deliberately far slower than the point


SENSOR_INTERVAL = 1.0 / 15.0
# Rolling window for the orientation jitter stats (roll/pitch/yaw/heading/overall):
# ~5s of `sensor` messages at SENSOR_INTERVAL (15 Hz) => ~75 frame-to-frame samples.
SENSOR_JITTER_WINDOW_S = 5.0
# Magnetometer-sweep (`magcal` modal) TRUTH cadence -- the JSON report: cell
# counts, verdicts, coverage, guidance. 5 Hz (raised from 4 when `cell_dirs`
# stopped riding every message: 4490 B -> 1982 B, so the raise is still ~2x
# cheaper than before). This is data that changes at HUMAN speed; the 30 Hz
# render payload rides the binary MAGPOSE channel instead (docs/web-protocol.md
# "Framing": high-rate render payloads are tagged binary, human-rate state is
# JSON). Sent ONLY to tabs that have the modal open -- `state.magcal_clients`.
MAGCAL_INTERVAL = 1.0 / 5.0
MISSING_PLANE_LOG_INTERVAL = 3.0   # debounce for missing-plane bus lines
# TX_QUEUE_STATS (EVENT code 7) event-log heartbeat (issue #211): the firmware
# emits this telemetry every ~64 ToF frames -- ~2.1s at 30fps, ~30 lines/min --
# which drowns the web event log with a routine, steady-state line. Rule: at
# most one heartbeat line per this many seconds in steady state, but ANY
# increase in drops/stalls or growth in high_water logs immediately (see
# `TxQueueStatsLogFilter`).
TX_QUEUE_STATS_HEARTBEAT_S = 60.0

# Recording & playback (web Phase 3).
CAPTURES_DIR = "captures"          # where Record writes + the library browses
# SLAM mode (web Phase 4).
RESULTS_DIR = "results"            # where Save writes the full-res map + trajectory
_TRAJ_TAIL_MAX = 256               # trajectory positions shipped in each `slam` message
_VALID_MODES = ("realtime", "slam")  # legacy inbound compatibility
_VALID_SOURCES = ("live", "view", "splat")
_VALID_DISPLAYS = ("point_cloud", "preview", "slam", "detailed")
_VALID_WALL_MODES = ("solid", "split")
# The playback speed segmented control maps ×0.5/×1/×2/Max onto these fps; a
# capture's own cadence is ~28 Hz, so ×1 (30 fps) plays it near-native and is
# the default. Max (0 -> interval 0) drains as fast as it decodes.
_SPEED_BASE_FPS = 30.0

_VALID_COLOR_MODES = ("depth", "reflectance", "confidence")
_VALID_IR_COLORMAPS = ("gray", "turbo")
_VALID_VIEW_COLORMAPS = ("turbo", "gray")
# The thin voxel view adds the CrowPanel IR "amber" ramp on top of the browser's
# tones (issue #215); the browser viewport itself stays turbo/gray.
_VALID_THIN_COLORMAPS = ("amber", "turbo", "gray")
# Thin voxel point size, in pixels (Open3D's material scalar). Distinct from the
# browser's fractional `point_size` (world units) -- a different renderer, a
# different unit -- so it has its own range (#215).
_THIN_POINT_SIZE_RANGE = (THIN_POINT_SIZE_MIN, THIN_POINT_SIZE_MAX)
_VALID_SURFACE_MODES = ("grid", "spatial")
_VALID_IDLE_LEVELS = ("soft", "hard")
# View-page capture browser (§12). Sorting is applied CLIENT-side off the
# already-broadcast `captures` array -- the server persists the choice, it does
# not re-scan for it.
_VALID_BROWSER_SORTS = ("recent", "name", "size", "duration")
_VALID_BROWSER_VIEWS = ("grid", "list")
# One inbound `delete_captures` can never nominate more files than the library
# could plausibly hold; a WS peer is untrusted and this is the only destructive
# handler in the app.
_MAX_DELETE_BATCH = 200
# Real-time view modes (owner ask, 2026-07-29). Which frame the live cloud is
# shipped in -- see `view_rotation`. Real-time only; SLAM has its own camera.
_VALID_VIEW_MODES = ("world", "fpv", "mirror")

# --- camera framing per view mode (owner ask, 2026-07-30) --------------------
# All three views are described as an offset from ONE baseline: the FPV ground
# truth, i.e. a camera sitting exactly at the sensor looking down its boresight.
# All-zero offsets reproduce that camera exactly, in every mode. `distance_m`
# backs the eye off along the view axis, `height_m` lifts it, and
# `rotation_deg` swings it about the vertical axis through the aim point (which
# stays on the axis, so the subject stays framed).
#
# The modes differ only in what "the axis" is: in fpv/mirror it is the live
# boresight, because the server has already rotated the cloud into the
# boresight view frame (`view_rotation`); in world it is the fixed world
# forward. Those coincide exactly when the board is held in the reference pose,
# which is what makes the FPV baseline a common reference rather than three
# unrelated cameras. Ranges are validated on the wire AND on config load.
_CAM_DISTANCE_RANGE = (0.0, 15.0)      # metres back along the view axis
_CAM_HEIGHT_RANGE = (-5.0, 10.0)       # metres up (negative dips below)
_CAM_ROTATION_RANGE = (-180.0, 180.0)  # degrees; positive swings the eye right
# Auto-orbit is WORLD-ONLY: fpv/mirror are locked to the sensor, so there is no
# scene to circle. Azimuth only -- elevation and distance are untouched, which
# is why the client hands it to OrbitControls' own `autoRotate` rather than
# animating `rotation_deg` (that would also churn the persisted value at 30 Hz).
_ORBIT_SPEED_RANGE = (-60.0, 60.0)     # deg/s; negative reverses
# Oscillate mode (owner ask, 2026-07-31): a triangle wave about the azimuth
# where oscillation started -- run one way for N deg, reverse and run 2N deg,
# reverse and run 2N deg, repeat, so the camera swings between -N and +N of the
# start azimuth. `scene.js` owns the wave itself (it tracks
# `controls.getAzimuthalAngle()` client-side); the server just stores/validates
# the mode + amplitude like any other `set_view` field.
_VALID_ORBIT_MODES = ("continuous", "oscillate")
_ORBIT_AMPLITUDE_RANGE = (5.0, 180.0)  # degrees; matches the UI slider's range
# See-through (x-ray) strength. 0 is off and is the DEFAULT, so nothing about
# the render changes until it is asked for; 1 draws the occluded layer at full
# alpha over its occluder. Validated on the wire AND on config load.
_SEE_THROUGH_RANGE = (0.0, 1.0)


@dataclass
class ViewCam:
    """Camera framing for one view mode, as an offset from the FPV baseline."""
    distance_m: float = 0.0
    height_m: float = 0.0
    rotation_deg: float = 0.0


# Defaults: world is an elevated establishing shot, fpv/mirror sit just off the
# optical centre. A camera exactly AT the centre (all zeros) reproduces the
# depth image's own projection and renders flat -- the small default offset is
# what supplies the parallax that makes depth legible.
_DEFAULT_VIEW_CAM = {
    "world": ViewCam(4.2, 2.6, 0.0),
    "fpv": ViewCam(0.30, 0.20, 0.0),
    "mirror": ViewCam(0.30, 0.20, 0.0),
}

# `[viewer]` keys per mode, in (distance, height, rotation) order. The TOML
# writer is flat/scalar-only, so the nine values are nine plain floats.
_VIEW_CAM_CONFIG_KEYS = {
    m: (f"web_cam_{m}_distance_m", f"web_cam_{m}_height_m", f"web_cam_{m}_rotation_deg")
    for m in _VALID_VIEW_MODES
}
_VIEW_CAM_FIELDS = (("distance_m", _CAM_DISTANCE_RANGE),
                    ("height_m", _CAM_HEIGHT_RANGE),
                    ("rotation_deg", _CAM_ROTATION_RANGE))


def default_view_cam() -> dict[str, ViewCam]:
    """A fresh, independent copy of the per-mode defaults (never share the
    module-level `ViewCam` instances -- they are mutable and would leak edits
    across `UiState`s, which in tests reads as one test corrupting the next)."""
    return {m: replace(c) for m, c in _DEFAULT_VIEW_CAM.items()}

# --- orientation decomposition modes (owner ask, 2026-07-28) -----------------
# Presentation-only: every mode is a different VIEW of the same
# `sensor_state.fused_quat()` -- none of this feeds `display_rotation`, the
# point-cloud rotation path, or SLAM. See `sensors.py`'s
# "Alternate orientation decompositions" section for the per-mode math and
# exactly where each one's gimbal lock sits.
_VALID_ORIENTATION_MODES = ("zyx", "zxy", "boresight", "world")
# The Sensors card is pinned to World (owner ask, 2026-07-31: the decomposition
# picker is gone, the owner only ever used World) -- and in World the three
# slots are NOT Roll/Pitch/Yaw. `orientation_view`'s World branch returns
# `roll_deg = triad_roll_deg` (roll about the boresight vs true vertical),
# `pitch_deg = tilt_from_down_deg` (boresight angle from horizontal), and
# `yaw_deg = heading` (absolute magnetic heading). The other modes (zyx/zxy/
# boresight) stay on the wire for the deprecated desktop panel and keep their
# own math unchanged -- only the DEFAULT labels, which the World-only web UI
# actually shows, change here.
DEFAULT_AXIS_LABELS = ("Roll", "Tilt", "Heading")
# The default before the Sensors card was pinned to World (2026-07-31). World's
# three slots are triad roll, boresight tilt from horizontal, and absolute
# magnetic heading -- so "Pitch"/"Yaw" named the wrong quantities. Kept only so
# `ui_from_config` can recognise a stored copy of it as un-customised.
_LEGACY_AXIS_LABELS = ("Roll", "Pitch", "Yaw")
_MAX_LABEL_LEN = 24

# "Zero yaw here" (owner ask, 2026-07-29): which modes have a free-running,
# SFLP-derived yaw-like slot that a user offset even applies to. "world" is
# deliberately absent -- its yaw slot is `heading_full`, an ABSOLUTE magnetic
# bearing computed independently of the fused quat's own yaw (see
# `absolute_heading`), so grafting it would corrupt its meaning rather than
# just re-zero a drifting reference. `_YAW_GRAFT_SIGN` is the sign to apply
# when CAPTURING an offset from a given mode's current `yaw_deg` (i.e. the
# multiplier `s` such that `graft_yaw(quat, s * yaw_deg)` reports that mode's
# yaw-like slot as ~0 immediately after capture): zyx/zxy report MORE positive
# as `graft_yaw`'s delta grows (so capturing needs the negative), boresight's
# azimuth is a compass bearing with the opposite handedness and reports LESS
# positive for the same delta (so capturing needs the positive) -- verified
# numerically against the actual decompositions, not derived by hand, because
# ZYX/ZXY/boresight are three genuinely different functions of the same
# rotation, not sign-flipped copies of one formula.
_YAW_GRAFT_SIGN = {"zyx": -1.0, "zxy": -1.0, "boresight": 1.0}
# The "near singularity" warning threshold for every decomposition mode below.
# Inherited from `YawFusion.gimbal_margin_deg`, which is gone (BUG-051: yaw
# fusion no longer has a singularity to gate on) -- this is a DISPLAY warning
# about the selected decomposition's own conditioning and is unrelated to it.
ORIENTATION_SINGULARITY_MARGIN_DEG = 15.0
# World mode's roll reference: the device's structural TOP in body coordinates.
# Body +X is the instrument's BOTTOM -- `static/devicemodel.js`'s MOUNT_ROTATION
# is a 180 deg turn about the boresight for exactly this reason -- so referencing
# `triad_roll_deg` to body +X (its default) made the normal upright grip read
# ~+-180 deg, sitting on the wrap and reading like a fault (BUG-051). Referenced
# to body -X instead, the normal grip reads ~0 deg and the wrap moves to
# upside-down, where it belongs. `triad_roll_deg` itself is untouched: it is a
# primitive, and its default stays body +X.
_DEVICE_TOP_BODY = (-1.0, 0.0, 0.0)
# Precedent: `YawFusion.anomaly_frac=0.3` gates its heading update on the
# calibrated mag magnitude; reused verbatim for the World mode's validity
# indicator (owner ask: "reuse that notion rather than inventing a new one").
WORLD_MODE_MAG_ANOMALY_FRAC = 0.3
# World mode's gravity reference is corrupted by linear acceleration; flag it
# when the stream-11 accel batch's mean norm strays this far from 1 g.
WORLD_MODE_ACCEL_TOL_G = 0.15


def idle_standby_level(name: str) -> int:
    """Map an `idle_level` name to its SET_STANDBY param. Anything but "hard"
    (including an unrecognized value) is treated as soft standby -- the safer,
    instant-resume default."""
    return int(StandbyLevel.HARD if name == "hard" else StandbyLevel.SOFT)

# Success command results look like "OK applied=1" / "REJECTED applied=0":
# a ResultCode name (upper snake) followed by applied=<int>.
_CMD_SUCCESS_RE = re.compile(r"^[A-Z0-9_]+ applied=-?\d+$")
_EVENT_RE = re.compile(r"^\[event\] code=(-?\d+) detail=(-?\d+)(?: (.*))?$")


# --- ui state ----------------------------------------------------------------

@dataclass
class UiState:
    """Server-held view/IR settings, so a late-joining tab is brought current
    the instant it connects (§5.1). All mutations are pure server state -- no
    device round-trip -- so color/IR changes apply regardless of device busy
    state."""
    color_mode: str = "depth"
    ir_colormap: str = "gray"
    ir_freeze: bool = False
    ir_freeze_range: tuple[float, float] | None = None
    # "Calibrated / Uncalibrated" toggle (Device card): apply the configured
    # mode-aware flat-field reflectance correction, or show the raw sensor FPN.
    # This is HOST-shared server state, not a per-client preference: there is one
    # `UiState` and one `TransformStage` for all clients, so flipping it changes
    # the host's output for everyone and persists once on the host (config
    # `[calibration] flatfield_enabled`). The MAP is picked host-side by the
    # current ranging mode; this only enables/disables applying it. No-op when no
    # map is configured, hence default on. Drives `stage.flatfield_enabled`.
    calibrated: bool = True
    # SLAM mode (web Phase 4). `mode` gates the whole SLAM pipeline: the worker
    # is only fed (and only constructed) while mode == "slam", so real-time mode
    # burns no GPU. The three display toggles ride the same one-way `state` echo
    # as color/IR, so a late-joining tab is brought current on connect.
    # `mode` is retained as a short-lived compatibility alias for older MCP
    # clients. The Live/View model is source + display; only `display == slam`
    # arms the latest-wins live runner.
    mode: str = "realtime"
    source: str = "live"              # "live" | "view" | "splat" (not persisted)
    display: str = "point_cloud"      # "point_cloud" | "preview" | "slam" | "detailed"
    selected_capture: str | None = None
    # Splat source (offline Gaussian-splat reconstruction). `selected_splat` is
    # the slug of the splat the viewer renders; the reader is left untouched (a
    # splat is static geometry the client draws, not a device/replay stream).
    selected_splat: str | None = None
    slam_trajectory: bool = True
    slam_walls: str = "split"          # "solid" | "split" -> MeshPrep wall_mode
    slam_follow: bool = True
    # Laser-wear auto-idle (SET_STANDBY): when enabled, the server idles the ToF
    # sensor while no tab is connected and wakes it on connect. `idle_level` picks
    # the depth (soft = FSM standby, hard = XSHUT power-down). These ride the same
    # persisted-pref + `state` echo path as the display toggles so a settings UI
    # (or roomscan.toml) can drive them; the debounce delay is config-only.
    view_colormap: str = "turbo"       # 3D viewport colormap: "turbo" | "gray"
    point_size: float = 0.025          # Three.js point size, world units (sizeAttenuation); when
                                       # point_size_auto it is the size at 1 m of RANGE instead
    point_size_auto: bool = True       # scale each point by its range from the sensor, so every
                                       # zone's splat subtends the same solid angle (the zone
                                       # pitch grows as r*dtheta, so one fixed size cannot cover
                                       # a near and a far surface at once)
    # See-through / x-ray (owner ask, 2026-07-31): whenever geometry occludes
    # other geometry, let the hidden layer show through its occluder. Strength
    # 0..1; 0 is off and reproduces the opaque render exactly (so the client
    # draws NO extra pass at 0 -- see scene.js). It is deliberately not a plain
    # material opacity: dialling opacity down would fade every surface against
    # the background, including the ones hiding nothing. Instead the client
    # redraws the same geometry with the depth test INVERTED, so only fragments
    # that lost the depth test -- i.e. exactly the occluded ones -- are blended
    # back over their occluder at this alpha. Unoccluded surfaces are untouched.
    see_through: float = 0.0
    surface_enabled: bool = False      # surface interpolation (triangulated mesh)
    surface_mode: str = "grid"         # "grid" (relative depth %) | "spatial" (3D Euclidean)
    surface_threshold_pct: float = 4.0 # grid: max depth gap %; spatial: % of mean depth -> metres
    # Real-time view mode (owner ask, 2026-07-29): "world" orbits a
    # gravity-aligned scene (the original behaviour), "fpv" ships the cloud in
    # the sensor's own frame for a camera locked to the sensor, "mirror" is fpv
    # with X negated so the user can look at themselves. See `view_rotation`.
    view_mode: str = "world"
    # Camera framing per view mode, all referenced to the FPV baseline --
    # see `_DEFAULT_VIEW_CAM`. Keyed by view mode; always all three keys.
    view_cam: dict[str, ViewCam] = field(default_factory=default_view_cam)
    # Slow auto-orbit of the world view (owner ask, 2026-07-30). Azimuth only.
    orbit_enabled: bool = False
    orbit_speed_deg_s: float = 6.0     # 60 s per revolution
    # Oscillate mode (owner ask, 2026-07-31): "continuous" is the original
    # behaviour above; "oscillate" swings +-orbit_amplitude_deg of the azimuth
    # where oscillation started (a triangle wave, driven client-side in
    # scene.js). See `_VALID_ORBIT_MODES` / `_ORBIT_AMPLITUDE_RANGE`.
    orbit_mode: str = "continuous"
    orbit_amplitude_deg: float = 45.0
    # Thin-client voxel view (issue #215): amber IR tone + a fixed FPV framing
    # with a gentle server-side auto-orbit, all editable from the CrowPanel
    # modal. Shared by every thin client; the per-connection manual-drag
    # override lives on `ThinCamera`. See `ThinViewConfig`.
    thin_view: ThinViewConfig = field(default_factory=ThinViewConfig)
    idle_enabled: bool = True
    idle_level: str = "soft"           # "soft" | "hard"
    browser_idle_timeout_s: float = 300.0   # idle.js: how long without user
                                            # activity before the client parks
                                            # itself; server-configured so a
                                            # single value governs every tab
    # View-page capture browser (§12). Presentation-only and persisted; see the
    # `[viewer] web_browser_*` comment in config.py for why sort is client-side.
    browser_sort: str = "recent"       # "recent" | "name" | "size" | "duration"
    browser_view: str = "grid"         # "grid" | "list"
    browser_thumbs: bool = True
    # Orientation decomposition (owner ask, 2026-07-28): which VIEW of the
    # orientation quaternion the Sensors panel reports, plus user-renamable
    # axis labels applied positionally (slot 1/2/3) whichever mode is active.
    # Presentation-only -- see the `_VALID_ORIENTATION_MODES` comment above.
    orientation_mode: str = "zyx"
    orientation_labels: tuple[str, str, str] = DEFAULT_AXIS_LABELS
    # "Zero yaw here" (owner ask, 2026-07-29): a world-Z `graft_yaw` delta
    # applied to the relative yaw-like slot of zyx/zxy/boresight ONLY, so the
    # Sensors card can read 0 at whatever attitude the user pressed the
    # button. World mode's `yaw_deg` is the absolute magnetic heading and is
    # NEVER offset -- see `_YAW_GRAFT_SIGN` and `build_sensor_message`.
    # Presentation-only, same guarantee as `orientation_mode` above: never
    # touches `fused_quat()`/`display_rotation`/the point-cloud rotation/SLAM.
    yaw_offset_deg: float = 0.0
    # Elevation datum (owner ask, 2026-07-31): the Delta button captures the
    # current smoothed elevation here, and the Sensors card switches from an
    # absolute reading ("935 ft") to a signed change since that datum
    # ("+12 ft"). None = absolute. Persisted, so the datum survives a restart;
    # presentation-only, like the yaw offset above.
    elevation_datum_ft: float | None = None


# --- pure helpers (no socket, no async) -------------------------------------

def classify_bus_line(line: str, command_labels: set[str] | None = None) -> dict | None:
    """Classify one LogBus line into a `cmd`/`event`/`log` JSON dict (§7.1).

    Robustness approach: we do NOT need a live registry of in-flight commands.
    A line is a device event iff it starts with the reader's `[event] ` prefix;
    a command result iff it contains the ` -> ` marker CommandDispatcher always
    emits AND its tail matches one of the four known status shapes (replay /
    busy / TIMEOUT / ERROR / "<ResultCode> applied=<n>"). `command_labels`, when
    supplied, further gates cmd-classification to labels we actually dispatched
    (belt-and-suspenders against a free-text log line that happens to contain
    ` -> `); when None, suffix-matching alone decides. Anything else is a plain
    log line. Returns None only for an empty/None input.
    """
    if not line:
        return None

    m = _EVENT_RE.match(line)
    if m:
        code, detail, msg = m.group(1), m.group(2), m.group(3) or ""
        return {"type": "event", "code": int(code), "detail": int(detail), "msg": msg}
    if line.startswith("[event]"):
        # e.g. "[event] undecodable payload (12 B)" -- not parseable as structured
        return {"type": "log", "line": line}

    if " -> " in line:
        label, _, tail = line.partition(" -> ")
        status = _cmd_status(tail)
        if status is not None and (command_labels is None or label in command_labels):
            return {"type": "cmd", "label": label, "status": status, "detail": tail}

    return {"type": "log", "line": line}


def _cmd_status(tail: str) -> str | None:
    """Map a CommandDispatcher result tail to a status, or None if it doesn't
    look like a command result at all (so the whole line falls back to log)."""
    if tail.endswith("not available in replay"):
        return "error"
    if "busy, command already in flight" in tail:
        return "busy"
    if tail.startswith("TIMEOUT"):
        return "timeout"
    if tail.startswith("ERROR"):
        return "error"
    if _CMD_SUCCESS_RE.match(tail):
        return "ok"
    return None


# --- TX_QUEUE_STATS (EVENT code 7) event-log heartbeat filter (issue #211) --
#
# `describe_event`'s formatted TX_QUEUE_STATS message, e.g.:
#   "TX_QUEUE_STATS transport=udp high_water=5 pending=1 drops=0 stalls=0 emitted=32.86 MiB"
# Only the three counters that matter for the anomaly rule are extracted here;
# `emitted`/`transport`/`pending` are cosmetic and never gate the filter.
_TX_QUEUE_STATS_COUNTERS_RE = re.compile(
    r"high_water=(\d+) pending=\d+ drops=(\d+) stalls=(\d+)")


def _tx_queue_stats_counters(msg: str) -> tuple[int, int, int] | None:
    """(high_water, drops, stalls) parsed out of a decoded TX_QUEUE_STATS
    message, or None if it doesn't match that shape (e.g. describe_event's
    "malformed N-byte payload" fallback) -- callers treat None as "don't
    filter this, let it through", since an unrecognized shape is exactly the
    kind of thing a human should see."""
    m = _TX_QUEUE_STATS_COUNTERS_RE.search(msg)
    if m is None:
        return None
    hw, drops, stalls = (int(g) for g in m.groups())
    return hw, drops, stalls


class TxQueueStatsLogFilter:
    """Steady-state heartbeat + anomaly-passthrough for TX_QUEUE_STATS
    event-log lines (see the `TX_QUEUE_STATS_HEARTBEAT_S` comment). Filtered
    server-side, at the single `/ws` fan-out point (`_broadcaster`'s bus-drain
    loop via `_should_broadcast_bus_msg`) rather than client-side, so every
    tab sees the identical log regardless of when it connected -- and so
    other LogBus consumers (the deprecated desktop `panel.py`, the CLI
    reader/viewer) are unaffected: this only throttles what reaches `/ws`.

    One instance lives for the broadcaster's process lifetime
    (`state.tx_stats_filter`, lazily created like `OrientationSmoother` /
    `OrientationJitter`); `reset()` on a live/replay source switch (same spot
    those two reset) so a jump in counters across sources is never read as a
    device anomaly.
    """

    def __init__(self, heartbeat_s: float = TX_QUEUE_STATS_HEARTBEAT_S):
        self._heartbeat_s = heartbeat_s
        self._last: tuple[int, int, int] | None = None   # (high_water, drops, stalls)
        self._last_emit: float = float("-inf")

    def reset(self) -> None:
        self._last = None
        self._last_emit = float("-inf")

    def should_emit(self, msg: str, now: float) -> bool:
        """True if this TX_QUEUE_STATS sample should become a log line. The
        very first sample always emits (the heartbeat deadline starts at
        -inf), establishing the baseline the anomaly check compares against."""
        counters = _tx_queue_stats_counters(msg)
        if counters is None:
            return True
        hw, drops, stalls = counters
        anomaly = False
        if self._last is not None:
            last_hw, last_drops, last_stalls = self._last
            anomaly = drops > last_drops or stalls > last_stalls or hw > last_hw
        self._last = counters
        heartbeat_due = (now - self._last_emit) >= self._heartbeat_s
        emit = anomaly or heartbeat_due
        if emit:
            self._last_emit = now
        return emit


def _should_broadcast_bus_msg(msg: dict, tx_filter: "TxQueueStatsLogFilter", now: float) -> bool:
    """True if a classified bus-line dict (`classify_bus_line`'s return)
    should reach `/ws` clients. Only code=7 TX_QUEUE_STATS events are ever
    filtered (issue #211); every other event code, every `cmd` result, and
    every plain `log` line passes through unconditionally."""
    if msg.get("type") == "event" and msg.get("code") == EventCode.TX_QUEUE_STATS:
        return tx_filter.should_emit(msg.get("msg", ""), now)
    return True


def _apply_colormap(vn: np.ndarray, colormap: str) -> np.ndarray:
    if colormap == "gray":
        return gray(vn)
    if colormap == "amber":
        return amber(vn)
    return turbo(vn)


# `display_rotation` now lives in `sensors.py` (beside T_WORLD_TO_CV /
# T_CV_TO_BODY, the two matrices it composes) and is re-exported here: the
# thumbnail renderer needs it and must not import `web`. See the import block
# at the top of this file; the name is unchanged for every existing caller.


# A horizontal (left-right) flip of the live cloud. The ToF/CV frame is
# X=Right, Y=Down, Z=Forward (`docs/coordinate-frames.md`), so negating X alone
# mirrors about the vertical axis -- a selfie flip -- and leaves up/down and
# range untouched. The IR raster shares that index space, which is why the same
# idea shows up client-side as one `scaleX(-1)` on the IR pane.
_MIRROR_X = np.diag([-1.0, 1.0, 1.0])
_WORLD_DOWN_CV = np.array([0.0, 1.0, 0.0])   # Open3D CV world is Y-DOWN
_CV_FORWARD = np.array([0.0, 0.0, 1.0])
_CV_UP = np.array([0.0, -1.0, 0.0])


def boresight_view_frame(grav_rot: np.ndarray) -> np.ndarray:
    """World -> a CV camera frame aimed along the sensor's boresight but *level*.

    Rows are the frame's right/down/forward axes in the gravity-aligned world:
    forward is the boresight, and right is forced perpendicular to world down,
    which is what keeps the horizon flat. Composed with `grav_rot` (below) the
    net effect on the cloud is a pure roll about the boresight -- the same
    un-rolling the IR pane already gets from `ir_gravity_rot`, so the FPV view
    and the IR monitor finally agree on which way is up.
    """
    z = grav_rot @ _CV_FORWARD
    z = z / np.linalg.norm(z)
    x = np.cross(_WORLD_DOWN_CV, z)
    nx = float(np.linalg.norm(x))
    if nx < 1e-6:
        # Aimed straight up or down: "level" is undefined about a vertical
        # boresight, so fall back to the sensor's own up axis. Without this the
        # frame would blow up exactly when a handheld scanner looks at the
        # ceiling or the floor.
        x = np.cross(grav_rot @ _CV_UP, z)
        nx = float(np.linalg.norm(x))
        if nx < 1e-6:                       # unreachable for a real rotation
            return np.eye(3)
    x = x / nx
    return np.stack([x, np.cross(z, x), z])


def view_rotation(grav_rot: np.ndarray | None, view_mode: str) -> np.ndarray | None:
    """The rotation baked into the live cloud for the selected real-time view mode.

    The mode is resolved HERE, server-side, rather than by moving the client's
    camera: the cloud is rotated by the smoothed display quat at the broadcast
    rate, while the client's only orientation feed (`sensor.rot`) is raw and
    half as fast, so a client-rotated camera would lag and slosh against the
    geometry it is supposed to be locked to. Baking the frame in instead makes
    the client camera a *static* pose, matched by construction.

    - "world"  -> `grav_rot`: gravity-aligned, free orbit (the original behaviour)
    - "fpv"    -> look down the boresight, still gravity-levelled (owner: FPV and
                  Mirror "need to respect gravity the same way world does" --
                  the camera follows the sensor's aim, but the scene never rolls)
    - "mirror" -> fpv, then flipped left-right
    """
    if view_mode == "world":
        return grav_rot
    if grav_rot is None:
        # No orientation yet (ToF-only session): the cloud is already in the
        # sensor's frame, which IS the boresight view -- there is simply no
        # gravity to level against. Mirror still mirrors.
        return _MIRROR_X if view_mode == "mirror" else None
    rot = boresight_view_frame(grav_rot) @ grav_rot
    return _MIRROR_X @ rot if view_mode == "mirror" else rot


def rotate_points(pts: np.ndarray, rot: np.ndarray | None) -> np.ndarray:
    """Rotate an (..., 3) array of CV-frame points by `rot`, returning float32.
    A no-op (same array back) when `rot` is None or there are no points, so the
    un-oriented path stays allocation-free."""
    if rot is None or pts.size == 0:
        return pts
    return np.ascontiguousarray(pts @ rot.T, dtype=np.float32)


# --- Frame-tagged twins of the two helpers above (#225, BUG-026) --------------
#
# The broadcaster's cloud path goes through these. `view_frame_rotation` is
# where the render frame changes identity with the view mode, so it is the one
# place a `Rotation[CvWorld, CV]` is deliberately re-tagged `Rotation[View, CV]`
# (in World mode the two are the same matrix). Everything downstream then only
# accepts a `Cloud[CV]` in and yields a `Cloud[View]` out -- returning the
# un-rotated CV cloud where the view cloud is expected is a Pyright error, which
# is exactly the omission BUG-026 was. The bare-array functions stay for
# `web.py`'s re-exports and the tests that pin their numerics.

def view_frame_rotation(grav: Rotation[CvWorld, CV] | None,
                        view_mode: str) -> Rotation[View, CV] | None:
    """`view_rotation` with frames on: gravity-aligned CV -> CvWorld in, the
    rotation into the selected view's frame out (None = the cloud stays in the
    sensor's own frame, which is what the client expects for that case)."""
    mat = view_rotation(None if grav is None else grav.matrix, view_mode)
    return None if mat is None else Rotation(mat, View, CV)


def rotate_cloud(cloud: Cloud[CV], rot: Rotation[View, CV] | None) -> Cloud[View]:
    """`rotate_points` with frames on. Same no-copy behaviour when `rot` is None
    (the sensor frame IS the view then), same float32 output otherwise."""
    if rot is None:
        return Cloud(cloud.xyz, View)
    return Cloud(rotate_points(cloud.xyz, rot.matrix), View)


def rotation_key(rot: np.ndarray | None):
    """Cache key for `rot`: quantized so a stationary sensor keeps hitting the
    cached point-cloud bytes, while real motion invalidates them."""
    return None if rot is None else tuple(np.round(rot.ravel(), 3).tolist())


def quat_slerp(a, b, t: float):
    """Shortest-arc spherical interpolation between unit quats [w,x,y,z]."""
    qa = np.asarray(a, dtype=np.float64)
    qb = np.asarray(b, dtype=np.float64)
    dot = float(qa @ qb)
    if dot < 0.0:            # take the short way round (q and -q are the same rotation)
        qb, dot = -qb, -dot
    dot = min(1.0, max(-1.0, dot))
    if dot > 0.9995:         # nearly parallel: lerp is numerically safer than slerp
        q = qa + t * (qb - qa)
    else:
        theta = math.acos(dot)
        s = math.sin(theta)
        q = (math.sin((1.0 - t) * theta) / s) * qa + (math.sin(t * theta) / s) * qb
    n = float(np.linalg.norm(q))
    return tuple(qa) if n < 1e-12 else tuple(q / n)


def quat_angle_deg(a, b) -> float:
    """Angle in degrees between two unit quats (rotation-aware, sign-agnostic)."""
    dot = abs(float(np.asarray(a, dtype=np.float64) @ np.asarray(b, dtype=np.float64)))
    return float(math.degrees(2.0 * math.acos(min(1.0, max(-1.0, dot)))))


def quat_rotvec(a, b) -> np.ndarray:
    """Rotation vector (axis × angle, in degrees) taking unit quat `a` to `b`."""
    qa = np.asarray(a, dtype=np.float64)
    qb = np.asarray(b, dtype=np.float64)
    if qa @ qb < 0.0:
        qb = -qb                                   # shortest arc
    conj = np.array([qa[0], -qa[1], -qa[2], -qa[3]])
    rel = np.asarray(quat_mul(tuple(conj), tuple(qb)), dtype=np.float64)
    if rel[0] < 0.0:
        rel = -rel
    v = rel[1:]
    n = float(np.linalg.norm(v))
    if n < 1e-12:
        return np.zeros(3)
    angle = 2.0 * math.atan2(n, float(rel[0]))
    return math.degrees(angle) * (v / n)


class OrientationSmoother:
    """Coherence-gated low-pass on the gravity-alignment quaternion.

    Measured on a *stationary* rig (2026-07-28, live Ethernet stream): the fused
    orientation carries ~0.14 deg mean / 0.25 deg p95 of zero-mean noise per
    update — net rotation 0.14 deg over 15 s against 22.9 deg of summed absolute
    change, i.e. essentially pure jitter. Rotating the cloud by that raw signal
    swings a 3 m lever arm, which is why it reads as shimmer at the cloud edges.

    A magnitude deadband cannot fix this, for the same reason it could not fix
    the SLAM translation jitter (slam/motion.py): 0.25 deg/frame of noise
    overlaps a slow deliberate pan (~20 deg/s = 0.7 deg/frame at 28 fps), so any
    threshold that suppresses the noise also drags on real aiming. The
    discriminator that separates them is directional COHERENCE — real rotation
    accumulates in a consistent direction (-> 1), noise cancels (-> 1/sqrt(N)).
    So this reuses `slam.motion.coherence` on the per-update rotation vectors:
    incoherent history damps by `floor_alpha`, coherent motion passes 1:1, and a
    single large step short-circuits the window so a fast flick never lags.

    Strictly display-only. SLAM feeds off `sensor_state.fused_quat()` directly,
    so a smoothed display quat can never reach the reconstruction — the same
    invariant that made the SLAM stationarity hold safe.
    """

    def __init__(self, window: int = 10, coherence_thresh: float = 0.5,
                 snap_deg: float = 2.0, floor_alpha: float = 0.05):
        self.window = int(window)
        self.coherence_thresh = float(coherence_thresh)
        self.snap_deg = float(snap_deg)
        self.floor_alpha = float(floor_alpha)
        self._held: tuple[float, float, float, float] | None = None
        self._prev_raw: tuple[float, float, float, float] | None = None
        self._hist: deque = deque(maxlen=self.window)

    def _alpha(self, delta_deg: float) -> float:
        # A single large step is motion whatever the history says -- act now.
        if delta_deg >= self.snap_deg:
            return 1.0
        # Never suppress before there's enough evidence to call it jitter.
        if len(self._hist) < self.window:
            return 1.0
        coh = coherence(np.array(self._hist))
        if coh <= self.coherence_thresh:
            return self.floor_alpha
        span = max(1.0 - self.coherence_thresh, 1e-9)
        ramp = (coh - self.coherence_thresh) / span
        return self.floor_alpha + (1.0 - self.floor_alpha) * ramp

    @property
    def held(self):
        """The current smoothed quat (None before the first sample). Read-only
        view for consumers that need the display orientation outside the tick
        that produced it -- e.g. the `sensor` message's `ir_roll_deg`, which must
        agree with the IR pane's snap."""
        return self._held

    def update(self, quat):
        """Feed the newest fused quat; return the smoothed one to display."""
        if quat is None:
            return None
        quat = tuple(float(v) for v in quat)
        if self._held is None:
            # First sample: adopt outright. Easing in from identity would swing
            # the whole scene through a large arc on the first frame.
            self._held = self._prev_raw = quat
            return self._held
        # Always measure increments RAW-to-RAW, never against the held value, or
        # damping would feed back into the motion estimate and lock the gate shut.
        self._hist.append(quat_rotvec(self._prev_raw, quat))
        self._prev_raw = quat
        self._held = quat_slerp(self._held, quat,
                                self._alpha(quat_angle_deg(self._held, quat)))
        return self._held

    def reset(self) -> None:
        """Drop the held/raw quat + coherence history so a source switch
        (issue #101) can't ease the FIRST frame of a new source in from the
        old one's orientation -- the same "adopt outright" first-sample path
        `update()` already takes when `_held` is None."""
        self._held = None
        self._prev_raw = None
        self._hist.clear()


#: Metres -> feet. The elevation readout is in feet (owner ask, 2026-07-31).
FT_PER_M = 3.280839895013123

#: EMA time constant for the elevation readout, seconds.
#:
#: BUG-037 measured the frame-rate barometer at ~3.1 Pa RMS of sample-to-sample
#: noise, which is **~267 mm RMS of apparent altitude** (~380 mm frame to
#: frame, ~1.2 ft). A raw readout would flicker over a foot several times a
#: second and read as broken. 6 s is long enough to sit still to ~0.1 ft
#: (267 mm / sqrt(6 s * 15 Hz) ~ 28 mm) and short enough that walking up a
#: flight of stairs settles before you reach the top. Stated in the row's
#: tooltip, because a filtered readout that does not say it is filtered is a
#: lie about the instrument's response time.
ELEVATION_TAU_S = 6.0


class ElevationSmoother:
    """Time-constant EMA over barometric altitude (metres), for display only.

    Deliberately time-based rather than a fixed per-sample alpha: the `sensor`
    message is emitted on an elapsed-time gate, not per frame, and a stalled
    stream (replay paused, device idled) must not make the filter's effective
    time constant balloon. `alpha = 1 - exp(-dt/tau)` gives the same 6 s
    response whatever the sample spacing.

    Never feeds SLAM -- the mapper does its own, differently-shaped barometric
    handling (`Mapper._apply_baro_z`, a bounded complementary correction), and
    the two must not be confused for each other.
    """

    def __init__(self, tau_s: float = ELEVATION_TAU_S, clock=time.monotonic):
        self.tau_s = max(1e-3, float(tau_s))
        self._clock = clock
        self._value_m: float | None = None
        self._t_prev: float | None = None

    @property
    def value_m(self) -> float | None:
        return self._value_m

    @property
    def value_ft(self) -> float | None:
        return None if self._value_m is None else self._value_m * FT_PER_M

    def update(self, altitude_m) -> float | None:
        """Feed the newest raw altitude (m); return the smoothed one."""
        if altitude_m is None:
            return self._value_m
        altitude_m = float(altitude_m)
        now = self._clock()
        if self._value_m is None or self._t_prev is None:
            self._value_m, self._t_prev = altitude_m, now
            return self._value_m
        dt = max(0.0, now - self._t_prev)
        self._t_prev = now
        alpha = 1.0 - math.exp(-dt / self.tau_s) if dt > 0.0 else 0.0
        self._value_m += alpha * (altitude_m - self._value_m)
        return self._value_m

    def reset(self) -> None:
        self._value_m = self._t_prev = None


def _sanitize_axis_labels(labels) -> tuple[str, str, str]:
    """Coerce an inbound labels value to exactly 3 short, non-empty strings,
    falling back to `DEFAULT_AXIS_LABELS` slot-by-slot on anything malformed
    (wrong length/type, empty/whitespace-only entry, absurdly long) -- a
    stray WS message must never leave a blank or runaway-length label stuck
    in the UI (or persisted to disk)."""
    out = list(DEFAULT_AXIS_LABELS)
    if isinstance(labels, (list, tuple)):
        for i, v in enumerate(labels[:3]):
            if isinstance(v, str) and v.strip():
                out[i] = v.strip()[:_MAX_LABEL_LEN]
    return (out[0], out[1], out[2])


def _mag_validity(mag_ut, mag_cal: MagCalibration | None):
    """(valid, reason, measured_ut, expected_ut) for the World mode's heading
    component. `valid` gates on the calibrated+axis-corrected mag magnitude
    matching the fitted field strength within `WORLD_MODE_MAG_ANOMALY_FRAC` --
    the same anomaly notion `YawFusion` already gates its heading update on
    (owner ask: reuse it, don't invent a second threshold). No calibration at
    all is reported as invalid with its own reason, not silently "valid"."""
    if mag_cal is None or mag_ut is None:
        return False, "no magnetometer calibration", None, None
    cal_mag = AXIS_CONVENTION @ mag_cal.apply(mag_ut)
    measured = float(np.linalg.norm(cal_mag))
    expected = float(mag_cal.field_ut)
    ok = abs(measured - expected) <= WORLD_MODE_MAG_ANOMALY_FRAC * expected
    reason = None if ok else (
        f"mag field {measured:.1f} uT vs calibrated {expected:.1f} uT "
        f"(>{WORLD_MODE_MAG_ANOMALY_FRAC:.0%} off -- local magnetic interference?)")
    return ok, reason, measured, expected


def _accel_motion_flag(batch) -> bool | None:
    """True if the stream-11 accel batch's mean norm strays more than
    `WORLD_MODE_ACCEL_TOL_G` from 1 g -- a cheap "is the device accelerating"
    proxy. Linear acceleration is indistinguishable from gravity tilt to a
    3-axis accelerometer, so this is precisely when the World mode's
    gravity-only tilt/roll degrade (that dynamic weakness is the whole reason
    the gyro + complementary filter exist for the primary orientation).
    None when no IMU_RAW batch is available -- motion state is simply
    unknown, not "assumed stationary"."""
    if batch is None or batch.accel_g.shape[0] == 0:
        return None
    norm = float(np.linalg.norm(batch.accel_g.mean(axis=0)))
    return abs(norm - 1.0) > WORLD_MODE_ACCEL_TOL_G


def orientation_view(mode: str, quat, mag_ut_raw=None, heading_full: float | None = None,
                      mag_cal: MagCalibration | None = None, imu_raw_batch=None) -> dict:
    """Decompose `quat` into the selected presentation MODE's three named
    slots (`roll_deg`/`pitch_deg`/`yaw_deg` -- generic positional names; what
    each one physically means depends on `mode`, see `sensors.py`), plus how
    close the CURRENT attitude is to that mode's own singularity.

    Presentation-only: reads `sensor_state.fused_quat()` (passed in as
    `quat`) and never writes anything back -- `display_rotation`/
    `fused_quat()`/the SLAM path are untouched by which mode is selected.

    Returns a dict always shaped {roll_deg, pitch_deg, yaw_deg,
    singularity_margin_deg, near_singularity, valid, reason, ...mode extras}.
    `valid`/`reason` gate the MAG-dependent yaw slot only (World mode); the
    gravity-only roll/pitch slots are reported regardless (their own
    trustworthiness is `near_singularity`, not `valid`)."""
    if quat is None:
        return {"roll_deg": None, "pitch_deg": None, "yaw_deg": None,
                "singularity_margin_deg": None, "near_singularity": False,
                "valid": False, "reason": "no orientation yet"}

    if mode == "zxy":
        roll = quat_roll_alt_deg(quat)
        pitch = quat_pitch_alt_deg(quat)
        yaw = quat_yaw_alt_deg(quat)
        margin = 90.0 - abs(pitch)
        return {"roll_deg": roll, "pitch_deg": pitch, "yaw_deg": yaw,
                "singularity_margin_deg": margin,
                "near_singularity": margin < ORIENTATION_SINGULARITY_MARGIN_DEG,
                "valid": True, "reason": None}

    if mode == "boresight":
        azimuth, elevation, roll = boresight_view_deg(quat)
        margin = 90.0 - abs(elevation)
        return {"roll_deg": roll, "pitch_deg": elevation, "yaw_deg": azimuth,
                "singularity_margin_deg": margin,
                "near_singularity": margin < ORIENTATION_SINGULARITY_MARGIN_DEG,
                "valid": True, "reason": None}

    if mode == "world":
        raw_down = gravity_body_from_imu_raw(imu_raw_batch)
        gravity_source = "imu_raw"
        if raw_down is None:
            r = quat_to_matrix(*quat)
            raw_down = tuple((r.T @ np.array([0.0, 0.0, -1.0])).tolist())
            gravity_source = "quat"
        tilt = tilt_from_down_deg(raw_down)
        roll = triad_roll_deg(raw_down, up_ref_body=_DEVICE_TOP_BODY)
        heading = heading_full   # reuse the caller's absolute_heading(quat, calibrated_mag)
        mag_valid, mag_reason, mag_norm, mag_expected = _mag_validity(mag_ut_raw, mag_cal)
        motion_flag = _accel_motion_flag(imu_raw_batch)
        reasons = [r for r in (mag_reason,) if r]
        if motion_flag:
            reasons.append("device is accelerating -- gravity tilt reference degraded")
        if heading is None and mag_valid:
            # A good mag reading with no heading means the aim itself has no
            # bearing -- say which, rather than leaving a bare "—" (BUG-058).
            reasons.append("boresight within 10 deg of vertical -- no compass bearing exists")
        margin = 90.0 - abs(tilt)
        return {"roll_deg": roll, "pitch_deg": tilt, "yaw_deg": heading,
                "singularity_margin_deg": margin,
                "near_singularity": margin < ORIENTATION_SINGULARITY_MARGIN_DEG,
                "valid": mag_valid and not motion_flag and heading is not None,
                "reason": "; ".join(reasons) if reasons else None,
                "gravity_source": gravity_source,
                "mag_norm_ut": mag_norm, "mag_expected_ut": mag_expected,
                "motion_stable": (None if motion_flag is None else not motion_flag)}

    # default: "zyx" (and any unrecognized value -- fail safe to the original,
    # always-on-by-default decomposition rather than raising)
    roll = quat_roll_deg(quat)
    pitch = quat_pitch_deg(quat)
    yaw = quat_yaw_deg(quat)
    margin = 90.0 - abs(pitch)
    return {"roll_deg": roll, "pitch_deg": pitch, "yaw_deg": yaw,
            "singularity_margin_deg": margin,
            "near_singularity": margin < ORIENTATION_SINGULARITY_MARGIN_DEG,
            "valid": True, "reason": None}


def _unit_quat(q) -> tuple[float, float, float, float]:
    """Re-normalize a [w,x,y,z] quaternion to unit length (float64).

    Device quats are float32 and not always exactly unit-norm. Skipping this
    before a dot product lets `|a . b|` exceed 1.0, get clamped to exactly
    1.0 by the acos guard, and silently report a ZERO angle for the smallest
    real steps -- the bug that produced a bogus zero-jitter reading on
    2026-07-28. Only needed for the dot-product angle; `quat_yaw_deg` /
    `quat_pitch_deg` / `quat_roll_deg` tolerate the float32 slop fine."""
    arr = np.asarray(q, dtype=np.float64)
    n = float(np.linalg.norm(arr))
    if n < 1e-12:
        return (1.0, 0.0, 0.0, 0.0)
    return tuple(arr / n)


_JITTER_SIGNALS = ("roll", "pitch", "yaw", "heading", "orientation")


def _jitter_stats(samples: list[dict[str, float]]) -> dict:
    """[{signal: abs frame-to-frame delta_deg}, ...] -> per-signal {mean_deg,
    p95_deg, n}. mean/p95 of the ABSOLUTE step, not the signed value (a jitter
    magnitude, not a drift). p95 is the headline statistic (measured CV 1.45%,
    the most stable of mean/median/p95 on this signal); mean is secondary.
    MEDIAN is deliberately not reported: quantization ties pile up at
    near-zero steps and make it the least stable (CV 4.41%). `n == 0` (no diff computed yet --
    fewer than two raw samples fed) reports None, not 0.0 -- a flat line is not the same claim
    as "no data". A single diff (n=1) is a well-defined mean/p95 of one value."""
    out = {}
    for key in _JITTER_SIGNALS:
        vals = [s[key] for s in samples if key in s]
        if not vals:
            out[key] = {"mean_deg": None, "p95_deg": None, "n": 0}
        else:
            arr = np.asarray(vals, dtype=np.float64)
            out[key] = {
                "mean_deg": float(arr.mean()),
                "p95_deg": float(np.percentile(arr, 95)),
                "n": len(vals),
            }
    return out


class OrientationJitter:
    """Rolling-window frame-to-frame noise stats for the RAW (unsmoothed)
    fused orientation -- roll/pitch/yaw/heading plus the overall angular step
    between consecutive quaternions (the quaternion dot-product angle).

    Computed server-side from FULL-PRECISION internal values, fed once per
    `sensor` message (never from the rounded wire fields -- `rot` is rounded
    to 5dp / ~0.0006 deg, which would censor exactly the noise floor this
    exists to measure). Feeds off `sensor_state.fused_quat()` directly, the
    same pre-`OrientationSmoother` signal SLAM sees -- this reports real
    sensor noise, not the display-smoothed shimmer-suppressed one.

    Angular signals (roll/yaw/heading) diff with `wrap180` so a heading
    crossing 360->0 doesn't register as a 360 deg jump; pitch is bounded
    already but wrapped too for uniformity. The overall-orientation angle
    re-normalizes both quats first (`_unit_quat`) -- see its docstring.

    `orientation` (the quat dot-product angle) and `heading` (magnetic, via
    `absolute_heading`) are convention-INDEPENDENT -- they mean the same thing
    regardless of the selected decomposition mode, so they are always tracked
    and are the trustworthy signals when comparing across a mode switch.
    `roll`/`pitch`/`yaw`, by contrast, are whatever the ACTIVE mode's slots
    report (owner ask, 2026-07-28: "jitter must follow the selected mode") --
    on a mode change those three are reset (history purged, not just the
    running `_prev_*`) so a diff is never taken across two incompatible
    labelings of the same rotation."""

    def __init__(self, window_s: float = SENSOR_JITTER_WINDOW_S):
        self.window_s = float(window_s)
        self._samples: deque[tuple[float, dict[str, float]]] = deque()
        self._prev_quat: tuple[float, float, float, float] | None = None
        self._prev_roll: float | None = None
        self._prev_pitch: float | None = None
        self._prev_yaw: float | None = None
        self._prev_heading: Bearing | None = None
        self._mode: str = "zyx"

    def update(self, quat, heading_deg: float | None, now: float | None = None,
               mode: str = "zyx", roll_deg: float | None = None,
               pitch_deg: float | None = None, yaw_deg: float | None = None) -> dict:
        """Feed the newest RAW quat (+ full-precision heading, or None before
        env/mag data arrives). `roll_deg`/`pitch_deg`/`yaw_deg`, when given,
        are the ACTIVE `mode`'s decomposition of `quat` (from
        `orientation_view`); omitted, they default to the ZYX Tait-Bryan
        values (`quat_roll_deg` etc.) for backward compatibility with direct
        callers that don't care about mode. Returns `{"window_s": ..,
        <signal>: {mean_deg, p95_deg, n}, ...}` for
        roll/pitch/yaw/heading/orientation."""
        now = time.monotonic() if now is None else now
        if mode != self._mode:
            # Mode switch: the numeric MEANING of roll/pitch/yaw just changed,
            # so a frame-to-frame diff spanning the switch is nonsense -- purge
            # only those three signals (orientation/heading are mode-agnostic
            # and stay valid) from both the running "previous value" state and
            # the buffered window.
            self._samples = deque(
                (t, {k: v for k, v in d.items() if k not in ("roll", "pitch", "yaw")})
                for t, d in self._samples)
            self._prev_roll = self._prev_pitch = self._prev_yaw = None
            self._mode = mode
        diffs: dict[str, float] = {}
        if quat is not None:
            quat = tuple(float(v) for v in quat)
            roll = quat_roll_deg(quat) if roll_deg is None else float(roll_deg)
            pitch = quat_pitch_deg(quat) if pitch_deg is None else float(pitch_deg)
            yaw = quat_yaw_deg(quat) if yaw_deg is None else float(yaw_deg)
            if self._prev_roll is not None:
                diffs["roll"] = abs(wrap180(roll - self._prev_roll))
                diffs["pitch"] = abs(wrap180(pitch - self._prev_pitch))
                diffs["yaw"] = abs(wrap180(yaw - self._prev_yaw))
            self._prev_roll, self._prev_pitch, self._prev_yaw = roll, pitch, yaw
            if self._prev_quat is not None:
                diffs["orientation"] = quat_angle_deg(_unit_quat(self._prev_quat), _unit_quat(quat))
            self._prev_quat = quat
        if heading_deg is not None:
            if self._prev_heading is not None:
                # Bearings live on a circle: 359 -> 0 is one degree of motion,
                # not 359 (BUG-082). `bearing_delta` is the wrap-aware subtraction.
                diffs["heading"] = abs(bearing_delta(Bearing(heading_deg), self._prev_heading))
            self._prev_heading = Bearing(float(heading_deg))
        if diffs:
            self._samples.append((now, diffs))
        cutoff = now - self.window_s
        while self._samples and self._samples[0][0] < cutoff:
            self._samples.popleft()
        out = _jitter_stats([d for _, d in self._samples])
        out["window_s"] = self.window_s
        return out

    def reset(self) -> None:
        """Purge the whole window + every running "previous value" (issue
        #101): a source switch must not let the last frame of the OLD source
        be diffed against the first frame of the NEW one, which would report
        a huge, meaningless one-off jitter spike."""
        self._samples.clear()
        self._prev_quat = None
        self._prev_roll = self._prev_pitch = self._prev_yaw = None
        self._prev_heading = None


def deproject_normalize(outputs: dict, deproj: Deprojector, color_mode: str):
    """Deproject depth and compute the per-point normalized colour scalar.

    Returns (pts, vn, fell_back): pts (N,3) float32 metres, vn (N,) float64 in
    [0,1] (min-max stretch of the selected plane, or depth Z on fallback), and
    fell_back True iff the requested non-depth plane was missing this frame. The
    colour-map step is deliberately split out so one deproject can feed two
    tones -- the browser cloud and the thin voxel view (#215) share this `vn`
    without a second deprojection. `pts` is empty and `vn` empty when no points
    survive the validity mask.
    """
    depth = outputs["depth"]
    pts = deproj(depth)
    fell_back = False
    if len(pts) == 0:
        empty = np.zeros((0, 3), dtype=np.float32)
        return empty, np.zeros(0, dtype=np.float64), False

    if color_mode == "depth":
        vals = pts[:, 2].astype(np.float64, copy=False)
    else:
        plane = outputs.get(color_mode)
        if plane is None:
            fell_back = True
            vals = pts[:, 2].astype(np.float64, copy=False)
        else:
            valid = np.isfinite(depth) & (depth > 0.0) & (depth < deproj.max_range_mm)
            vals = plane[valid].astype(np.float64, copy=False)

    vn = (vals - vals.min()) / max(float(np.ptp(vals)), 1e-6)
    return pts.astype(np.float32, copy=False), vn, fell_back


def select_colors(outputs: dict, deproj: Deprojector, color_mode: str,
                  colormap: str = "turbo"):
    """Deproject depth and colorize by the selected plane (§7.2).

    Returns (pts, colors, fell_back): pts (N,3) float32 metres, colors (N,3)
    float32 in [0,1], and fell_back True iff the requested non-depth plane was
    missing this frame and depth coloring was substituted. Coloring reuses the
    validity mask (finite, >0, < max_range) + min-max normalize + turbo/gray,
    exactly as the classic viewer. `color_mode == "depth"` colors by deprojected Z.
    """
    pts, vn, fell_back = deproject_normalize(outputs, deproj, color_mode)
    if len(pts) == 0:
        return pts, np.zeros((0, 3), dtype=np.float32), False
    colors = _apply_colormap(vn, colormap)
    return pts, colors.astype(np.float32, copy=False), fell_back


def pack_point_cloud(pts: np.ndarray, colors: np.ndarray) -> bytes:
    """POINT_CLOUD binary (tag 1): u32 tag=1 · f32[3N] positions · f32[3N]
    colors, all little-endian. Positions then colors, concatenated (§6.1)."""
    pos = np.ascontiguousarray(pts, dtype="<f4").ravel()
    col = np.ascontiguousarray(colors, dtype="<f4").ravel()
    return struct.pack("<I", TAG_POINT_CLOUD) + pos.tobytes() + col.tobytes()


def select_surface(outputs: dict, deproj: Deprojector, color_mode: str,
                   colormap: str = "turbo", surface_mode: str = "grid",
                   threshold_pct: float = 4.0,
                   thin_colormap: str | None = None):
    """Grid-structured coloring + triangulation for surface mode.

    Returns (pts_grid, colors_grid, valid, triangles, covered, fell_back,
    thin_colors_grid): pts_grid (h,w,3) f32, colors_grid (h,w,3) f32, valid
    (h,w) bool, triangles (T,3) int64, covered (h*w,) bool, fell_back bool. When
    `thin_colormap` is given and differs from `colormap`, thin_colors_grid is a
    second (h,w,3) f32 grid toned for the thin voxel view off the *same* `vn`
    (#215); otherwise it is `colors_grid` itself (same object, no extra work)."""
    from ..surface import grid_triangles, grid_triangles_3d

    depth = outputs["depth"]
    pts_grid, valid = deproj.grid(depth)
    fell_back = False

    if color_mode == "depth":
        vals = pts_grid[..., 2]
    else:
        plane = outputs.get(color_mode)
        if plane is None:
            fell_back = True
            vals = pts_grid[..., 2]
        else:
            vals = plane.astype(np.float64, copy=False)

    valid_vals = vals[valid]
    if valid_vals.size > 0:
        lo, hi = float(valid_vals.min()), float(valid_vals.max())
    else:
        lo, hi = 0.0, 1.0
    rng = max(hi - lo, 1e-6)
    vn = np.clip((vals - lo) / rng, 0.0, 1.0)
    colors_grid = _apply_colormap(vn, colormap)
    colors_grid[~valid] = 0.0
    colors_grid = colors_grid.astype(np.float32, copy=False)

    if thin_colormap is None or thin_colormap == colormap:
        thin_colors_grid = colors_grid            # same object -- no extra work
    else:
        thin_colors_grid = _apply_colormap(vn, thin_colormap)
        thin_colors_grid[~valid] = 0.0
        thin_colors_grid = thin_colors_grid.astype(np.float32, copy=False)

    if surface_mode == "spatial":
        mean_z = float(np.mean(pts_grid[valid, 2])) if np.any(valid) else 1.0
        threshold_m = max((threshold_pct / 100.0) * mean_z, 1e-6)
        triangles, covered = grid_triangles_3d(pts_grid, valid, threshold_m)
    else:
        triangles, covered = grid_triangles(pts_grid, valid, threshold_pct)

    return (pts_grid.astype(np.float32, copy=False),
            colors_grid.astype(np.float32, copy=False),
            valid, triangles, covered, fell_back, thin_colors_grid)


def pack_surface_cloud(pts_grid: np.ndarray, colors_grid: np.ndarray,
                       valid: np.ndarray, triangles: np.ndarray,
                       covered: np.ndarray) -> bytes:
    """SURFACE binary (tag 4): grid-ordered positions + colors + triangle mesh.

    Layout: u32 tag=4 · u16 w · u16 h · u32 n_tris ·
    f32[3*W*H] positions · f32[3*W*H] colors · u8[W*H] valid ·
    u32[3*T] tri_indices · u8[W*H] covered."""
    h, w = pts_grid.shape[:2]
    n_tris = len(triangles)
    pos = np.ascontiguousarray(pts_grid.reshape(-1, 3), dtype="<f4").ravel()
    col = np.ascontiguousarray(colors_grid.reshape(-1, 3), dtype="<f4").ravel()
    val = np.ascontiguousarray(valid.ravel(), dtype=np.uint8)
    tri = (np.ascontiguousarray(triangles.ravel(), dtype="<u4")
           if n_tris > 0 else np.array([], dtype="<u4"))
    cov = np.ascontiguousarray(covered, dtype=np.uint8)
    header = struct.pack("<IHHI", TAG_SURFACE, w, h, n_tris)
    return (header + pos.tobytes() + col.tobytes() + val.tobytes()
            + tri.tobytes() + cov.tobytes())


def pack_ir_image(rgb: np.ndarray) -> bytes:
    """IR_IMAGE binary (tag 2): u32 tag=2 · u16 width · u16 height ·
    u8[width*height*3] RGB, little-endian. width/height read from the array
    shape (H, W, 3) (§6.1)."""
    arr = np.ascontiguousarray(rgb, dtype=np.uint8)
    height, width = arr.shape[0], arr.shape[1]
    return struct.pack("<IHH", TAG_IR_IMAGE, width, height) + arr.tobytes()


def pack_mesh(packet) -> bytes:
    """MESH binary (tag 3): a SLAM `MeshPacket` (slam/meshprep.py) flattened to
    one self-describing little-endian frame (web Phase 4, docs/web-protocol.md).

    Counts up front so the client allocates once; then non-wall (verts f32·3,
    colors f32·3, tris u32·3), wall (same), floor (verts f32·3, lines u32·2).
    Positions/colors cast f64->f32; indices to u32. `flags` bit0=decimated,
    bit1=walls_split (a split packet carries a non-empty wall submesh)."""
    nw_v = np.ascontiguousarray(packet.non_wall_verts, dtype="<f4").ravel()
    nw_c = np.ascontiguousarray(packet.non_wall_colors, dtype="<f4").ravel()
    nw_t = np.ascontiguousarray(packet.non_wall_tris, dtype="<u4").ravel()
    w_v = np.ascontiguousarray(packet.wall_verts, dtype="<f4").ravel()
    w_c = np.ascontiguousarray(packet.wall_colors, dtype="<f4").ravel()
    w_t = np.ascontiguousarray(packet.wall_tris, dtype="<u4").ravel()
    f_v = np.ascontiguousarray(packet.floor_pts, dtype="<f4").ravel()
    f_l = np.ascontiguousarray(packet.floor_lines, dtype="<u4").ravel()

    flags = (1 if packet.decimated else 0) | (2 if packet.wall_mode == "split" else 0)
    header = struct.pack(
        "<IIIIIIIII", TAG_MESH, int(packet.mesh_seq), flags,
        len(packet.non_wall_verts), len(packet.non_wall_tris),
        len(packet.wall_verts), len(packet.wall_tris),
        len(packet.floor_pts), len(packet.floor_lines))
    return (header + nw_v.tobytes() + nw_c.tobytes() + nw_t.tobytes()
            + w_v.tobytes() + w_c.tobytes() + w_t.tobytes()
            + f_v.tobytes() + f_l.tobytes())


def _packed_or_pack(packet) -> bytes | None:
    """MESH bytes for a packet, preferring the ones `MeshPrep` already produced
    on its own thread (BUG-060). Packing is O(map) numpy work; doing it here, on
    the broadcaster, put that straight on the asyncio event loop. Falls back to
    packing inline for a MeshPrep built without a `packer` (tests, and any
    caller that hasn't opted in)."""
    if packet is None:
        return None
    return packet.packed if packet.packed is not None else pack_mesh(packet)


def build_slam_message(step, trajectory, *, frames_integrated: int, mesh_seq: int,
                       source_vertex_count: int, device: str | None = None,
                       backend: str | None = None,
                       frames_submitted: int | None = None,
                       frames_processed: int | None = None,
                       frames_overwritten: int | None = None,
                       mesh_extract_ms: float | None = None,
                       mesh_prep_ms: float | None = None,
                       mesh_pack_ms: float | None = None,
                       mesh_payload_bytes: int | None = None,
                       gpu: dict | None = None) -> dict:
    """FrameStep + trajectory -> `slam` JSON (web Phase 4). Follow-camera
    eye/center/up are computed server-side (reader.follow_camera_target) per the
    web-protocol "server-side math stays server-side" rule -- the browser just
    places its camera. `traj_tail` is downsampled to <=_TRAJ_TAIL_MAX positions
    so the JSON stays small on a long scan; `traj_len` carries the true length.

    `ts` (wall-clock seconds) lets the client measure its own pose age
    (`slamAgeS`, BUG-061) without trusting frame arrival timing. `device` is
    the resolved SLAM compute device (e.g. "CUDA:0", BUG-061 Part B -- GPU use
    was previously visible only in a log line); null/omitted when no worker
    has been built yet.

    Plan item 2 (2026-08-02, "Counters and stage timing"), all optional/None
    when the caller doesn't have them (an older worker, or nothing built yet):
      - `backend`: "local" (in-process Mapper) or "remote" (SlamService).
      - `frames_submitted`/`frames_processed`/`frames_overwritten`: the
        worker's latest-wins input-slot counters. An overwritten frame NEVER
        reached `Mapper.step` -- do not confuse it with `tracking_lost`,
        which is a frame that DID reach the mapper and failed to register
        (see SlamWorker.frames_overwritten's docstring).
      - `raycast_ms`/`icp_ms`/`integrate_ms` (from `step`, not a param here):
        per-stage timing. `raycast_ms`/`icp_ms` are real elapsed time on any
        device (both stages already force a device->host sync internally);
        `integrate_ms` is usually a DISPATCH-time lower bound on CUDA, not
        kernel-completion time -- see FrameStep's docstring, and do not read
        it as "this many ms of GPU work" without checking whether a sync
        happened to coincide (BLOCK_USAGE_INTERVAL/rehash-headroom checks).
      - `mesh_extract_ms`/`mesh_prep_ms`/`mesh_pack_ms`/`mesh_payload_bytes`:
        the throttled mesh pipeline's own stage costs. Extraction time IS a
        real sync on any device (TsdfMap._extract always returns host-
        resident). These only change on ticks where a fresh mesh was
        actually produced; the JSON still repeats the last-known values on
        every other tick, same pattern as `blocks_used`.
      - `gpu`: optional dict with `gpu_util_pct`/`gpu_util_scope`/
        `vram_used_bytes`/`vram_total_bytes`/`vram_scope` -- see
        `_slam_gpu_fields`. All device-wide (this box has no per-process
        `pynvml`); device-wide utilization proves *some* CUDA kernel ran on
        the card, not that SLAM's kernel did."""
    pose = np.asarray(step.pose, dtype=np.float64)
    eye, center, up = follow_camera_target(pose)
    n = len(trajectory)
    if n > _TRAJ_TAIL_MAX:
        idx = np.linspace(0, n - 1, _TRAJ_TAIL_MAX).astype(int)
        tail = [trajectory[i] for i in idx]
    else:
        tail = trajectory
    traj_tail = [[round(float(p[0, 3]), 4), round(float(p[1, 3]), 4), round(float(p[2, 3]), 4)]
                 for p in tail]
    return {
        "type": "slam",
        "ts": time.time(),
        "pose": [round(float(v), 5) for v in pose.reshape(-1)],   # row-major 16
        "follow": {"eye": [round(float(v), 4) for v in eye],
                   "center": [round(float(v), 4) for v in center],
                   "up": [round(float(v), 4) for v in up]},
        "traj_tail": traj_tail,
        "traj_len": n,
        "fitness": round(float(step.fitness), 4),
        "rmse": round(float(step.rmse), 5),
        "tracking_lost": bool(step.tracking_lost),
        "slam_ms": round(float(step.slam_ms), 2),
        "frames_integrated": int(frames_integrated),
        "mesh_seq": int(mesh_seq),
        "mesh_verts": int(source_vertex_count),
        # TSDF block-grid occupancy (BUG-035), sampled at ~4 Hz inside the
        # mapper -- `block_usage()` is a device sync on CUDA. Null before the
        # first sample, or from a worker that predates the gauge; the client
        # renders that as unknown rather than as an empty map.
        "blocks_used": _opt_int(getattr(step, "blocks_used", None)),
        "blocks_capacity": _opt_int(getattr(step, "blocks_capacity", None)),
        "blocks_configured": _opt_int(getattr(step, "blocks_configured", None)),
        "device": device,
        "backend": backend,
        # Stage timing straight off `step` -- see the docstring above for
        # which of these are sync-forced (real) vs. dispatch-only on CUDA.
        "raycast_ms": round(float(getattr(step, "raycast_ms", 0.0)), 3),
        "icp_ms": round(float(getattr(step, "icp_ms", 0.0)), 3),
        "integrate_ms": round(float(getattr(step, "integrate_ms", 0.0)), 3),
        "frames_submitted": _opt_int(frames_submitted),
        "frames_processed": _opt_int(frames_processed),
        "frames_overwritten": _opt_int(frames_overwritten),
        "mesh_extract_ms": (None if mesh_extract_ms is None
                            else round(float(mesh_extract_ms), 2)),
        "mesh_prep_ms": None if mesh_prep_ms is None else round(float(mesh_prep_ms), 2),
        "mesh_pack_ms": None if mesh_pack_ms is None else round(float(mesh_pack_ms), 2),
        "mesh_payload_bytes": _opt_int(mesh_payload_bytes),
        "gpu": gpu,
    }


def _opt_int(v) -> int | None:
    return None if v is None else int(v)


def sanitize_result_name(name, results_dir) -> Path | None:
    """A results filename from the client -> a safe existing path, or None.
    Basename only, `.ply`/`.tum` allow-list, must exist under results_dir
    (same discipline as sanitize_capture_name)."""
    if not name or not isinstance(name, str):
        return None
    base = Path(name).name
    if base != name or Path(name).suffix not in (".ply", ".tum"):
        return None
    p = Path(results_dir) / base
    return p if p.is_file() else None


def list_results(results_dir) -> list[dict]:
    """`results/*.ply` as {name, bytes, mtime}, newest first (the saved-maps
    library; mirrors list_captures)."""
    d = Path(results_dir)
    if not d.is_dir():
        return []
    items = []
    for p in sorted(d.glob("*.ply")):
        try:
            st = p.stat()
        except OSError:
            continue
        items.append({"name": p.name, "bytes": st.st_size, "mtime": round(st.st_mtime, 1)})
    items.sort(key=lambda x: x["mtime"], reverse=True)
    return items


def build_saved_message(results_dir) -> dict:
    return {"type": "saved", "items": list_results(results_dir)}


def _device_gpu_util() -> dict | None:
    """Device-wide GPU utilization fallback (BUG-061 Part B) via the ctypes
    NVML wrapper in `roomscan.slam.gpumem` -- the only utilization number
    available on this host, since `probe_gpu_process` (metrics.py) needs
    `pynvml` (absent) for a per-process figure. Imported lazily and
    defensively: another change lands `device_utilization()` concurrently
    with this one, so it may not exist yet, and this must never be the reason
    a `metrics` message fails to build."""
    try:
        from ..slam.gpumem import device_utilization
    except (ImportError, AttributeError):
        return None
    try:
        return device_utilization()
    except Exception:
        return None


def _slam_gpu_fields(res) -> dict:
    """GPU/VRAM fields for the `slam` message (plan item 2, 2026-08-02),
    sourced from the SAME cached `ResourceSnapshot` the `metrics` message
    uses (`res`, a `ResourceSnapshot | None`) -- no extra NVML query is made
    on the SLAM poll path, which runs at the broadcaster's ~30 Hz tick and
    must not add its own device-sync cost (see `TsdfMap.block_usage`'s
    docstring on why that gauge is throttled).

    `vram_used_bytes`/`vram_total_bytes` come from `res.device_vram_*`, which
    `ResourceSnapshot`'s own docstring guarantees is DEVICE-wide (every
    process on the card, not just this one) -- `vram_scope` says so
    explicitly rather than leaving it to be inferred from the field name.
    `gpu_util_pct` mirrors `res.gpu_util`, whose scope is NOT fixed: it is
    `res.gpu_source` ("pynvml" = per-process, when that optional dependency
    is installed; "nvml-device" = the ctypes NVML device-wide fallback used
    on this box, which has no pynvml; "n/a" = no NVML at all) --
    `gpu_util_scope` carries that straight through so a caller never assumes
    "device-wide" when it might actually be per-process. Either way: a
    device-wide reading proves *some* CUDA kernel ran on the card, never
    that SLAM's did (a second CUDA process moves this number too)."""
    if res is None:
        return {"gpu_util_pct": None, "gpu_util_scope": None,
                "vram_used_bytes": None, "vram_total_bytes": None,
                "vram_scope": "device-wide"}
    return {
        "gpu_util_pct": None if res.gpu_util is None else round(float(res.gpu_util), 1),
        "gpu_util_scope": res.gpu_source,
        "vram_used_bytes": res.device_vram_used,
        "vram_total_bytes": res.device_vram_total,
        "vram_scope": "device-wide",
    }


def resources_to_dict(res) -> dict | None:
    """ResourceSnapshot -> the `metrics.resources` JSON object, or None.

    Raw numbers only (bytes, percent); the frontend formats them, same rule as
    the rest of the `metrics` message. Both scopes ride together because the
    owner's question -- "am I approaching a RAM/VRAM/GPU/CPU limit?" -- needs
    the ceiling, which is a property of the box, not of this process. Every
    field except the two the sampler always has (`proc_*`) can be null: no
    GPU, no NVML, or a psutil error all report absence rather than a zero that
    reads as a measurement (the trap in the verify-the-knob memory).

    This is deliberately a pure projection of the background sampler's cached
    snapshot. In particular it performs no NVML call: on this host opening and
    querying NVML costs about 40 ms, and doing that here used to block the
    asyncio broadcaster every 4 Hz metrics tick (#197). `ResourceSampler`
    applies the device-wide fallback on its own thread; the per-process figure,
    when present, still wins.
    """
    if res is None:
        return None
    return {
        "proc_cpu_percent": round(float(res.proc_cpu_percent), 1),
        "n_cores": int(res.n_cores),
        "proc_rss": int(res.proc_rss),
        "ram_total": int(res.ram_total),
        "ram_used": None if res.ram_used is None else int(res.ram_used),
        "sys_cpu_percent": (None if res.sys_cpu_percent is None
                            else round(float(res.sys_cpu_percent), 1)),
        "gpu_util": None if res.gpu_util is None else round(float(res.gpu_util), 1),
        "proc_vram": None if res.proc_vram is None else int(res.proc_vram),
        "vram_total": None if res.vram_total is None else int(res.vram_total),
        "gpu_name": res.gpu_name,
        "gpu_source": res.gpu_source,
        "device_vram_used": (None if res.device_vram_used is None
                             else int(res.device_vram_used)),
        "device_vram_total": (None if res.device_vram_total is None
                              else int(res.device_vram_total)),
        "device_vram_source": getattr(res, "device_vram_source", "n/a"),
    }


def build_metrics_message(snapshot: MetricsSnapshot) -> dict:
    """MetricsSnapshot -> `metrics` JSON dict (§6.2). Numeric fields go raw over
    the wire, the frontend formats. device_hz/jitter_ms may be None -> JSON null.

    `resources` is null until a `ResourceSampler` has published its first sample
    (it is constructed and started in `main()`, and passed to the
    `MetricsRegistry`, whose `snapshot()` folds it in); it stays null forever on
    a state built without one, e.g. in tests."""
    return {
        "type": "metrics",
        "render_fps": float(snapshot.render_fps),
        # Task 9 (2026-08-03): the transform's own completion rate, uncapped
        # by the ~30 Hz presentation loop above -- at a 30 Hz source the two
        # agree; a divergence at a higher source rate is deliberate
        # presentation decimation, not loss. See MetricsSnapshot's docstring.
        "transform_fps": float(snapshot.transform_fps),
        # Literal count of point-cloud sends -- see tick_browser's docstring
        # for why this differs from render_fps in non-point_cloud display.
        "browser_fps": float(snapshot.browser_fps),
        "streams": [
            {
                "stream_id": s.stream_id,
                "label": s.label,
                "device_hz": s.device_hz,
                "host_hz": s.host_hz,
                "bytes_per_s": s.bytes_per_s,
                "jitter_ms": s.jitter_ms,
            }
            for s in snapshot.streams
        ],
        "link_bytes_per_s": float(snapshot.link_bytes_per_s),
        "resources": resources_to_dict(snapshot.resources),
        "drops": snapshot.drops,
        "gaps": snapshot.gaps,
    }


_FUSION_LABELS = {
    "off": "Off",
    "init": "Initializing",
    "active": "Active",
    "gated:no-cal": "No mag calibration",
    "gated:motion": "Fast motion",
    "gated:anomaly": "Mag anomaly",
    "gated:no-field": "No horizontal field",
    "gated:invalid-mag": "Invalid mag sample",
}


def build_sensor_message(sensor_state: SensorState, mag_cal: MagCalibration | None,
                          jitter: OrientationJitter | None = None,
                          orientation_mode: str = "zyx",
                          axis_labels=DEFAULT_AXIS_LABELS,
                          yaw_offset_deg: float = 0.0,
                          ir_display_quat=None,
                          msl_pa: float | None = None,
                          msl_source: str = "fallback",
                          msl_age_s: float | None = None,
                          elevation_datum_ft: float | None = None,
                          altitude_smoother: "ElevationSmoother | None" = None,
                          tof_meta: dict | None = None) -> dict | None:
    """SensorState -> `sensor` JSON dict (streams 9/10), or None when there is no
    sensor data at all (so the broadcaster stays silent on a ToF-only session).

    The load-bearing math is reused verbatim from the desktop panel: the gizmo
    `rot` is the same display rotation `gizmo_pose` builds
    (T_WORLD_TO_CV @ R @ T_CV_TO_BODY, sensors.py:183-192), and `heading` is
    `absolute_heading` over the calibrated mag (panel.py:3172-3178). Computing
    them here keeps the sign/permutation matrices in exactly one place (Python),
    so the frontend never re-derives them.

    `orientation_raw` and `jitter` are additive fields (owner ask, 2026-07-28):
    the RAW numeric orientation (quat + Euler + heading, un-rounded relative to
    `rot`/`heading` above -- those are rounded for the wire and would censor
    the very noise `jitter` measures) and rolling-window frame-to-frame jitter
    stats (mean_deg/p95_deg/n) for roll/pitch/yaw/heading/orientation. Both are
    computed off `sensor_state.fused_quat()` -- pre-`OrientationSmoother`, the
    same raw signal SLAM sees -- never off the smoothed display quat, so they
    read real sensor noise. `jitter` is None-safe: pass no tracker (e.g. from a
    test) and every signal reports `n=0` / `None` stats rather than raising.

    `orientation_view` (owner ask, 2026-07-28) adds the SELECTED decomposition
    mode's own take on the same quat -- ZYX Tait-Bryan by default (identical
    numbers to `orientation_raw`), or an alternate Euler sequence / boresight
    az-el-roll / gravity+mag "world" reference when `orientation_mode` picks
    one (see `orientation_view()` and `sensors.py`'s "Alternate orientation
    decompositions" section for the math + where each mode's singularity
    sits). `axis_labels` are carried through verbatim for the frontend to use
    instead of hardcoded "Roll"/"Pitch"/"Yaw" strings. This is purely
    presentation: `orientation_raw`/`rot`/`heading` above are computed exactly
    as before, unaffected by `orientation_mode`.

    `yaw_offset_deg` ("Zero yaw here", owner ask, 2026-07-29) is a further
    presentation-only graft applied ONLY to the decomposition fed into
    `orientation_view` -- never to `quat` itself, so `rot`/`heading`/
    `orientation_raw`/`jitter`'s "orientation" signal above are computed from
    the untouched quat exactly as before. It is applied via `graft_yaw`
    (a world-Z rotation that provably preserves roll/pitch/tilt -- see its
    docstring) rather than by adding/subtracting degrees from a Euler
    component, so the decomposition it feeds is still a valid rotation. It is
    skipped entirely for World mode: that mode's `yaw_deg` is the absolute
    magnetic `heading_full` computed above, not a function of this graft, so
    applying it would be a no-op at best and confusing at worst -- the skip
    just documents that explicitly. A constant offset cancels exactly in any
    frame-to-frame diff, so `jitter`'s roll/pitch/yaw magnitudes are
    unaffected by it (see `test_yaw_offset_does_not_change_jitter_magnitude`).

    `elevation_ft` / `pressure_hpa` / `msl_*` (owner ask, 2026-07-31) turn the
    raw Pascals into the number a person actually reads: elevation above sea
    level, in feet. The altitude is `slam.frames.baro_height_m` -- the SAME
    barometric formula SLAM uses, never a second one -- evaluated against
    `msl_pa`, the current sea-level reference `weather.py` fetches. Whether
    that reference is real is REPORTED (`msl_source`), not hidden: with no
    internet it is 101325 Pa and the absolute elevation can be a couple of
    hundred feet off, while the *change* since a datum stays correct either
    way (a constant reference cancels in a difference). `altitude_smoother`
    low-passes the readout -- BUG-037 measured ~267 mm RMS of white noise per
    barometer sample (~1.2 ft), so the raw number is unreadable; pass None and
    you get the raw instantaneous altitude. `elevation_hist` is derived from
    the same decimated pressure history the sparkline already draws, so the
    trace and the readout are the same quantity in the same units.
    """
    quat = sensor_state.fused_quat()
    env = sensor_state.latest_env()
    press_spark = sensor_state.pressure_spark_history()
    temp_spark = sensor_state.temp_spark_history()
    if quat is None and env is None and press_spark.size == 0:
        return None

    rot = None
    r = display_rotation(quat)
    if r is not None:
        rot = [round(float(v), 5) for v in r.reshape(-1)]   # row-major 9

    heading = None
    heading_full = None
    mag_out = None
    if env is not None:
        mag = env.mag_ut
        if mag_cal is not None:
            mag = tuple(float(v) for v in AXIS_CONVENTION @ mag_cal.apply(mag))
        mag_out = [round(float(v), 2) for v in mag]
        if quat is not None:
            # None where a boresight bearing does not exist -- aimed within 10
            # deg of straight up/down (BUG-058). The client already renders a
            # null heading as "—"; World mode reports the reason below.
            heading_full = absolute_heading(quat, tuple(mag))
            heading = round(heading_full, 1) if heading_full is not None else None

    orientation_raw = {
        "quat": [round(float(v), 6) for v in quat] if quat is not None else None,
        "roll_deg": round(quat_roll_deg(quat), 4) if quat is not None else None,
        "pitch_deg": round(quat_pitch_deg(quat), 4) if quat is not None else None,
        "yaw_deg": round(quat_yaw_deg(quat), 4) if quat is not None else None,
        "heading_deg": round(heading_full, 4) if heading_full is not None else None,
    }

    mode = orientation_mode if orientation_mode in _VALID_ORIENTATION_MODES else "zyx"
    # "Zero yaw here": graft the user's offset onto a DISPLAY-ONLY copy of the
    # quat, never `quat` itself -- World mode is excluded, its yaw slot is the
    # absolute `heading_full` above, not a function of this quat's yaw.
    display_quat = quat
    if quat is not None and mode != "world" and yaw_offset_deg:
        display_quat = graft_yaw(quat, Twist(float(yaw_offset_deg)))
    view = orientation_view(mode, display_quat,
                             mag_ut_raw=(env.mag_ut if env is not None else None),
                             heading_full=heading_full, mag_cal=mag_cal,
                             imu_raw_batch=sensor_state.latest_imu_raw())
    orientation_view_out = {
        **{k: (round(v, 4) if isinstance(v, float) else v) for k, v in view.items()},
        "mode": mode,
        "labels": list(axis_labels),
        # Echoed for the frontend to show/hide "Clear offset" -- 0.0 (not the
        # raw setting) whenever mode == "world", since it never applied there.
        "yaw_offset_deg": round(float(yaw_offset_deg), 2) if mode != "world" else 0.0,
    }

    jitter_out = (jitter.update(quat, heading_full, mode=mode, roll_deg=view["roll_deg"],
                                 pitch_deg=view["pitch_deg"], yaw_deg=view["yaw_deg"])
                  if jitter is not None
                  else _jitter_stats([]) | {"window_s": SENSOR_JITTER_WINDOW_S})

    # --- elevation (owner ask, 2026-07-31) ---------------------------------
    # One barometric formula in the whole project: slam.frames.baro_height_m.
    # `msl_ref` is the sea-level reference; falling back to the ICAO standard
    # atmosphere is a real answer (the Delta datum still works against it), it
    # just gets reported as such via `msl_source`.
    msl_ref = float(msl_pa) if msl_pa else FALLBACK_MSL_PA
    pressure_pa = float(env.pressure_pa) if env is not None else None
    altitude_raw_m = baro_height_m(pressure_pa, msl_ref) if pressure_pa else None
    altitude_m = (altitude_smoother.update(altitude_raw_m)
                  if altitude_smoother is not None else altitude_raw_m)
    elevation_ft = None if altitude_m is None else round(altitude_m * FT_PER_M, 1)
    # Same decimated samples the pressure sparkline uses, converted so the
    # trace and the readout are in one unit. Unsmoothed on purpose: the
    # sparkline's job is to show the noise band and the trend, and it is
    # min/max autoscaled anyway.
    elevation_hist = [round(baro_height_m(float(p), msl_ref) * FT_PER_M, 1)
                      for p in press_spark.tolist() if p]

    raw_status = sensor_state.fusion_status()
    return {
        "type": "sensor",
        "have_quat": quat is not None,
        "rot": rot,
        "heading": heading,
        "pressure_pa": round(float(env.pressure_pa), 1) if env is not None else None,
        "temp_c": round(float(env.temp_c), 2) if env is not None else None,
        "mag_ut": mag_out,
        "fusion": _FUSION_LABELS.get(raw_status, raw_status),
        "fusion_key": raw_status,
        "has_mag_cal": mag_cal is not None,
        "pressure_hist": [round(float(v), 1) for v in press_spark.tolist()],
        "temp_hist": [round(float(v), 2) for v in temp_spark.tolist()],
        # Elevation readout. `pressure_pa`/`pressure_hist` above are KEPT (the
        # diagnostics drawer still shows the raw Pascals, and nothing that
        # already consumes them has to change).
        "elevation_ft": elevation_ft,
        "elevation_datum_ft": (None if elevation_datum_ft is None
                               else round(float(elevation_datum_ft), 1)),
        "elevation_hist": elevation_hist,
        "pressure_hpa": None if pressure_pa is None else round(pressure_pa / 100.0, 2),
        "msl_pa": round(msl_ref, 1),
        "msl_source": msl_source,
        "msl_age_s": None if msl_age_s is None else round(float(msl_age_s), 1),
        "elevation_tau_s": round(float(altitude_smoother.tau_s
                                       if altitude_smoother is not None else 0.0), 1),
        "orientation_raw": orientation_raw,
        "orientation_view": orientation_view_out,
        "jitter": jitter_out,
        # ToF per-frame metadata (decoded host-side from the RAW tail; None on a
        # ToF-frame-less tick). Diagnostics-drawer only.
        "tof_exposure_ms": (None if tof_meta is None or tof_meta.get("exposure_ms") is None
                            else round(float(tof_meta["exposure_ms"]), 2)),
        "tof_ranging_mode": None if tof_meta is None else tof_meta.get("ranging_mode"),
        "tof_die_temp_c": None if tof_meta is None else tof_meta.get("die_temp_c"),
        "tof_error": None if tof_meta is None else (tof_meta.get("error_status", 0) or tof_meta.get("error_code", 0)),
        "tof_dss_mode": None if tof_meta is None else tof_meta.get("dss_mode"),
        "tof_binning": None if tof_meta is None else tof_meta.get("binning"),
        "tof_fps": (None if tof_meta is None or tof_meta.get("fps") is None
                    else round(float(tof_meta["fps"]), 1)),
        # Residual in-plane roll the IR pane's server-side 90-deg snap leaves
        # behind, for the client to finish with a CSS transform (see
        # `ir_gravity_residual_deg`). CCW-positive, so CSS must negate it.
        # Computed from the SMOOTHED display quat -- the same one the snap uses --
        # or the two would disagree near a 45-deg boundary and the pane would jump.
        "ir_roll_deg": (None if ir_display_quat is None
                        else round(ir_gravity_residual_deg(ir_display_quat), 2)),
    }


class CmdName(StrEnum):
    """Generic inbound `{"type": "cmd", "name": ...}` names. `resolve_command`
    matches this exhaustively (`assert_never`), so adding a member without a
    wire mapping is a type error rather than a silent None (BUG-071)."""
    PING = "ping"
    CALIB = "calib"
    REINIT = "reinit"
    USECASE = "usecase"
    PERIOD = "period"
    EXPOSURE = "exposure"
    STANDBY = "standby"


def resolve_command(name: str, param) -> tuple[CommandCode, int, str] | None:
    """Inbound `cmd` request -> (CommandCode, param, label), or None for an
    unknown name. usecase carries the id as both param and label suffix."""
    try:
        cmd = CmdName(name)
    except ValueError:
        return None
    return _resolve_known_command(cmd, param)


def _resolve_known_command(cmd: CmdName, param) -> tuple[CommandCode, int, str]:
    match cmd:
        case CmdName.PING:
            return CommandCode.PING, 0, "ping"
        case CmdName.CALIB:
            return CommandCode.SEND_CALIB, 0, "calib"
        case CmdName.REINIT:
            return CommandCode.REINIT, 0, "reinit"
        case CmdName.USECASE:
            uid = int(param)
            return CommandCode.SET_USECASE, uid, f"usecase {uid}"
        case CmdName.PERIOD:
            return CommandCode.SET_FRAME_PERIOD_US, int(param), f"period {int(param)}"
        case CmdName.EXPOSURE:
            return CommandCode.SET_EXPOSURE_MS, int(param), f"exposure {int(param)}"
        case CmdName.STANDBY:
            level = int(param)
            return CommandCode.SET_STANDBY, level, f"standby {level}"
        case _:
            assert_never(cmd)


# --- Ranging profiles & manual sensor control (Task 10, high-framerate plan) ------
#
# Server-owned, device-authoritative state for SET_RANGING_PROFILE/SET_MANUAL_PARAMS/
# GET_RANGING_CONFIG (cmd 8/9/10, live+hardware-verified) and SET/GET_IMU_ENV_RATE
# (cmd 11/12, Task 7 -- firmware parses them but currently ACKs UNKNOWN_CMD; this
# layer reports that honestly instead of pretending a rate was ever confirmed).
#
# `roomscan.profiles` is the single pure owner of every number shown here (fps/
# exposure ranges, DSS/context rules, power/range/I3C-bus estimates); nothing below
# hardcodes a threshold or formula that module doesn't already own -- see its module
# docstring for the derivations. This module only bridges wire <-> profiles enums,
# drives the CommandClient off the event loop, and never commits `applied_*` state
# from anything but a successful device readback (a SET_RANGING_PROFILE ACK carries
# no config fields at all -- cmd 8 keeps the legacy 12-byte ACK shape -- so a
# successful preset switch is always followed by one GET_RANGING_CONFIG round trip;
# SET_MANUAL_PARAMS's own ACK already IS the readback, so manual needs no second
# trip).
#
# Enum<->wire-string bridges: reuses `roomscan.control`'s tested
# `_RANGING_MODE_TO_WIRE`/`_POWER_MODE_TO_WIRE` name-keyed tables (inverted here for
# the read direction) rather than a second copy -- that module's own docstring warns
# passing `.value` straight through silently sends the wrong ranging/power mode
# because the wire and profiles enums use different numbering.
_WIRE_TO_PROFILE_RANGING_MODE: dict[int, profiles.RangingMode] = {
    int(wire): prof for prof, wire in _RANGING_MODE_TO_WIRE.items()
}
_WIRE_TO_PROFILE_POWER_MODE: dict[int, profiles.PowerMode] = {
    int(wire): prof for prof, wire in _POWER_MODE_TO_WIRE.items()
}

# JSON vocabulary for the `ranging` message -- deliberately the same tokens
# `roomscan-ctl`'s CLI already uses (ambient/precision, ulp/lp/regular), not
# `IntEnum.name.lower()` (which would say "ultra_low" for power, disagreeing
# with the CLI's "ulp" for the identical value). Owned by `roomscan.profiles`
# so the browser and the MCP tools cannot drift apart; aliased here because
# this module's readers know these names.
_PROFILE_ID_TO_STR = profiles.PROFILE_ID_TO_STR
_STR_TO_PROFILE_ID = profiles.STR_TO_PROFILE_ID
_RANGING_MODE_TO_STR = profiles.RANGING_MODE_TO_STR
_STR_TO_RANGING_MODE = profiles.STR_TO_RANGING_MODE
_POWER_MODE_TO_STR = profiles.POWER_MODE_TO_STR
_STR_TO_POWER_MODE = profiles.STR_TO_POWER_MODE


@dataclass
class RangingState:
    """Server-owned authoritative ranging-profile state.

    The device is the single source of truth for `applied_*` -- populated only
    from a `GET_RANGING_CONFIG` readback or a successful `SET_RANGING_PROFILE`/
    `SET_MANUAL_PARAMS` readback (see `_refresh_ranging_state`/`_commit_ranging_ack`),
    never assumed from a firmware default and never set optimistically from a
    click. `requested_*` is what the LAST command asked for -- shown while a
    command is pending or after it fails -- and never feeds `estimate`/`applied_*`
    on its own.
    """
    transport: str = "none"                # "udp" | "cdc" | "replay" | "none"
    initialized: bool = False              # True once a real device readback has landed
    applied_profile_id: int | None = None       # profiles.ProfileId
    applied_ranging_mode: int | None = None      # profiles.RangingMode
    applied_fps: int | None = None
    applied_exposure_ms: int | None = None
    applied_power_mode: int | None = None        # profiles.PowerMode
    estimate: dict | None = None            # _estimate_to_json() of the applied config
    measured_fps: float | None = None       # metrics device_hz for the ToF stream
    requested_profile_id: int | None = None
    requested_manual: dict | None = None     # {"ranging_mode","fps","exposure_ms","power_mode"}
    pending: bool = False
    pending_kind: str | None = None          # "profile" | "manual" | None
    error: str | None = None                 # last command's failure; cleared on next success


@dataclass
class ImuEnvRateState:
    """Independent pending-command state for SET/GET_IMU_ENV_RATE (cmd 11/12,
    Task 7). Deliberately separate from `RangingState` -- plan Task 10 item 8:
    "a second, independent pending command, not a fifth field bolted onto
    Manual ranging". Firmware parses 11/12 but currently ACKs UNKNOWN_CMD
    (Task 7 not yet landed); this state reports that honestly and stays
    "coupled" rather than pretending a rate was ever confirmed."""
    initialized: bool = False
    applied_rate_hz: int | None = None       # None until a real readback; 0 = coupled
    requested_rate_hz: int | None = None
    pending: bool = False
    warning: str | None = None
    error: str | None = None
    # Task 8: stream 9 (IMU_QUAT)'s OWN measured cadence (metrics.py
    # `device_hz`, from capture timestamps -- true whether live or replayed).
    # This is the "replay truthfulness" fallback for `_applied_imu_env_rate_hz`
    # when there is no live profile target at all (a replay, or before the
    # device's first readback) -- never assume the ToF rate, and never assume
    # 30 Hz, for a recording that may have been made at a different rate.
    measured_quat_hz: float | None = None


def _transport_kind(ctrl) -> str:
    """"udp" | "cdc" | "replay" | "none" -- authoritative, never guessed client-side
    (global constraint: "the server knows its source ... surface it in state")."""
    if ctrl is None:
        return "none"
    if getattr(ctrl, "mode", None) == "replay":
        return "replay"
    underlying = getattr(ctrl, "_live_underlying", None)
    if isinstance(underlying, UdpSource):
        return "udp"
    if isinstance(underlying, SerialSource):
        return "cdc"
    return "none"


def _match_profile_id(ranging_mode: profiles.RangingMode, fps: int, exposure_ms: int,
                      power_mode: profiles.PowerMode) -> profiles.ProfileId:
    """A device readback carries only ranging_mode/frame_period_us/exposure_ms/
    power_mode -- no profile id -- so "which of the four buttons is this"
    is inferred by exact match against `profiles.PRESETS`; anything that
    doesn't match one is MANUAL, whether it was reached via SET_MANUAL_PARAMS
    or is simply a configuration no preset happens to describe."""
    for pid, cfg in profiles.PRESETS.items():
        if (cfg.ranging_mode == ranging_mode and cfg.fps == fps
                and cfg.exposure_ms == exposure_ms and cfg.power_mode == power_mode):
            return pid
    return profiles.ProfileId.MANUAL


def _profile_config_from_ack(ack: RangingConfigAck, imu_env_rate_hz: int | None) -> profiles.ProfileConfig:
    ranging_mode = _WIRE_TO_PROFILE_RANGING_MODE[ack.ranging_mode]
    power_mode = _WIRE_TO_PROFILE_POWER_MODE[ack.power_mode]
    fps = round(profiles.period_us_to_fps(ack.frame_period_us)) if ack.frame_period_us else 0
    profile_id = _match_profile_id(ranging_mode, fps, ack.exposure_ms, power_mode)
    return profiles.ProfileConfig(profile_id, ranging_mode, fps, ack.exposure_ms,
                                  power_mode, imu_env_rate_hz)


# The estimate's JSON shape is owned by `roomscan.profiles` too, so `ranging`
# (browser) and `profile_estimate()`/`rig_profile()` (MCP) cannot describe the
# same configuration differently.
_estimate_to_json = profiles.estimate_to_json


def _recompute_ranging_estimate(state) -> None:
    """Rebuild `RangingState.estimate` from the currently-known applied fields
    -- no device round trip. Called after either half (ranging or IMU/env)
    changes, so the estimate's `imu_env_rate_hz`/`imu_env_coupled` never goes
    stale relative to the OTHER card's last confirmed rate."""
    rs: RangingState = state.ranging_state
    if not rs.initialized or rs.applied_ranging_mode is None:
        return
    ie: ImuEnvRateState = state.imu_env_state
    config = profiles.ProfileConfig(
        profiles.ProfileId(rs.applied_profile_id), profiles.RangingMode(rs.applied_ranging_mode),
        rs.applied_fps, rs.applied_exposure_ms, profiles.PowerMode(rs.applied_power_mode),
        ie.applied_rate_hz)
    estimate = profiles.estimate_profile(config, transport=rs.transport)
    rs.estimate = _estimate_to_json(estimate)


def _commit_ranging_ack(state, ack: RangingConfigAck) -> None:
    """Commit `RangingState.applied_*` from a REAL device readback (either a
    `GET_RANGING_CONFIG` ACK or a successful `SET_MANUAL_PARAMS` ACK, which
    carries the identical config shape) -- the only path allowed to write
    these fields (global constraint: "Profile state is server-authoritative
    and changes only after a successful ACK containing device readback.
    No optimistic client state.")."""
    rs: RangingState = state.ranging_state
    ie: ImuEnvRateState = state.imu_env_state
    config = _profile_config_from_ack(ack, ie.applied_rate_hz)
    rs.applied_profile_id = int(config.profile_id)
    rs.applied_ranging_mode = int(config.ranging_mode)
    rs.applied_fps = config.fps
    rs.applied_exposure_ms = config.exposure_ms
    rs.applied_power_mode = int(config.power_mode)
    rs.initialized = True
    rs.error = None
    # Point the mode-aware flat-field at the device's now-confirmed ranging mode,
    # so Precision/Ambient get their own map. No-op for a single/legacy map.
    st = getattr(state, "stage", None)
    if st is not None:
        st.set_ranging_mode(rs.applied_ranging_mode)
    _recompute_ranging_estimate(state)


def _ranging_message(state) -> dict:
    rs: RangingState = state.ranging_state
    ie: ImuEnvRateState = state.imu_env_state
    applied = None
    if rs.initialized:
        applied = {
            "profile": (_PROFILE_ID_TO_STR.get(profiles.ProfileId(rs.applied_profile_id))
                       if rs.applied_profile_id is not None else None),
            "ranging_mode": (_RANGING_MODE_TO_STR.get(profiles.RangingMode(rs.applied_ranging_mode))
                             if rs.applied_ranging_mode is not None else None),
            "fps": rs.applied_fps,
            "exposure_ms": rs.applied_exposure_ms,
            "power_mode": (_POWER_MODE_TO_STR.get(profiles.PowerMode(rs.applied_power_mode))
                          if rs.applied_power_mode is not None else None),
        }
    return {
        "type": "ranging",
        "transport": rs.transport,
        "initialized": rs.initialized,
        "applied": applied,
        "measured_fps": round(rs.measured_fps, 2) if rs.measured_fps is not None else None,
        "estimate": rs.estimate,
        "requested": {
            "kind": rs.pending_kind,
            "profile": (_PROFILE_ID_TO_STR.get(profiles.ProfileId(rs.requested_profile_id))
                       if rs.requested_profile_id is not None else None),
            "manual": rs.requested_manual,
        },
        "pending": rs.pending,
        "error": rs.error,
        "imu_env": {
            "initialized": ie.initialized,
            "applied_rate_hz": ie.applied_rate_hz,
            "coupled": ie.applied_rate_hz in (None, 0),
            "requested_rate_hz": ie.requested_rate_hz,
            "pending": ie.pending,
            "warning": ie.warning,
            "error": ie.error,
        },
    }


async def _broadcast_ranging(state) -> None:
    await _broadcast_text(state.clients, json.dumps(_ranging_message(state)))


async def _refresh_ranging_state(state, retries: int = 0, retry_delay: float = 0.5) -> None:
    """`GET_RANGING_CONFIG` (cmd 10): the authoritative restore path -- called
    at startup/device-connect and after every successful preset switch.

    At launch the device can answer BUSY (or time out) for the first second or two
    while it finishes bringing ranging up over I3C, which surfaced as a stuck
    "Error: GET_RANGING_CONFIG -> BUSY" on the first applied-mode read (owner-reported
    2026-08-05). `retries` re-reads on BUSY/timeout with `retry_delay` between attempts
    so the launch settles onto the real config instead; a genuine protocol error is
    not retried. Post-switch callers pass retries=0 (single-shot, as before)."""
    rs: RangingState = state.ranging_state
    ctrl = getattr(state, "controller", None)
    client = getattr(state, "client", None)
    rs.transport = _transport_kind(ctrl)
    if client is None:
        return
    for attempt in range(retries + 1):
        last = attempt >= retries
        try:
            result, ack = await asyncio.to_thread(client.get_ranging_config)
        except TimeoutError as exc:
            rs.error = f"GET_RANGING_CONFIG timeout: {exc}"
            if not last:
                await asyncio.sleep(retry_delay)
                continue
            return
        except ProtocolError as exc:
            rs.error = f"GET_RANGING_CONFIG protocol error: {exc}"
            return
        if result != ResultCode.OK:
            rs.error = f"GET_RANGING_CONFIG -> {result.name}"
            if result == ResultCode.BUSY and not last:
                await asyncio.sleep(retry_delay)
                continue
            return
        rs.error = None
        _commit_ranging_ack(state, ack)
        return


async def _refresh_imu_env_state(state) -> None:
    """`GET_IMU_ENV_RATE` (cmd 12). Honest with today's firmware: cmd 12 parses
    but ACKs UNKNOWN_CMD (Task 7 not yet landed), so this reports that error and
    leaves `initialized` False rather than adopting a guessed "coupled" state."""
    ie: ImuEnvRateState = state.imu_env_state
    client = getattr(state, "client", None)
    if client is None:
        return
    try:
        result, applied = await asyncio.to_thread(client.get_imu_env_rate)
    except TimeoutError as exc:
        ie.error = f"GET_IMU_ENV_RATE timeout: {exc}"
        return
    except ProtocolError as exc:
        ie.error = f"GET_IMU_ENV_RATE protocol error: {exc}"
        return
    if result != ResultCode.OK:
        ie.error = f"GET_IMU_ENV_RATE -> {result.name}"
        return
    ie.applied_rate_hz = int(applied)
    ie.initialized = True
    ie.error = None
    _recompute_ranging_estimate(state)


async def _init_ranging_state(state) -> None:
    """One-shot startup restore (Task 10 item 1: "Initialize through
    GET_RANGING_CONFIG ... NOT an assumed firmware default"). A no-op, not an
    error, when there is no live device (replay-only launch)."""
    ctrl = getattr(state, "controller", None)
    rs: RangingState = state.ranging_state
    rs.transport = _transport_kind(ctrl)
    if getattr(state, "client", None) is None:
        return
    # Retry the launch read across the device's brief post-boot BUSY window so the
    # applied mode reads back instead of sticking on "GET_RANGING_CONFIG -> BUSY".
    await _refresh_ranging_state(state, retries=8, retry_delay=0.5)
    await _refresh_imu_env_state(state)
    await _bc()._broadcast_ranging(state)


RANGING_WATCH_INTERVAL_S = 5.0
RANGING_WATCH_MAX_INTERVAL_S = 60.0


def _device_restarts(state) -> int:
    metrics = getattr(state, "metrics", None)
    return metrics.device_restarts() if metrics is not None else 0


async def _ranging_watch_once(state, seen_restarts: int) -> tuple[int, bool]:
    """Re-read the device's config if it was never read, or the device has
    rebooted since `seen_restarts` (#233). Returns the restart count now
    accounted for, and False only when a read was attempted and failed."""
    rs: RangingState = state.ranging_state
    ie: ImuEnvRateState = state.imu_env_state
    ctrl = getattr(state, "controller", None)
    if getattr(state, "client", None) is None or getattr(ctrl, "mode", None) != "live":
        return seen_restarts, True
    # Sampled before the read: a reboot during it must still trigger another.
    restarts = _device_restarts(state)
    if rs.initialized and ie.initialized and restarts == seen_restarts:
        return seen_restarts, True
    # No frames means nobody to ask; a pending command will read back itself.
    if rs.pending or ie.pending or not _scanner_fps(state):
        return seen_restarts, True
    await _refresh_ranging_state(state)
    if rs.error is None:
        await _refresh_imu_env_state(state)
    await _bc()._broadcast_ranging(state)
    ok = rs.error is None and ie.error is None
    return (restarts if ok else seen_restarts), ok


async def _ranging_watch_loop(state) -> None:
    """Background task: `_init_ranging_state` only tries for the first seconds
    after launch, so a board that was off then (or rebooted later) would show a
    missing or stale config for the life of the server (#233)."""
    seen = _device_restarts(state)
    interval = RANGING_WATCH_INTERVAL_S
    while True:
        await asyncio.sleep(interval)
        init = getattr(state, "ranging_init_task", None)
        if init is not None and not init.done():
            continue
        try:
            seen, ok = await _ranging_watch_once(state, seen)
        except Exception as exc:
            log.warning("ranging watch tick failed: %r", exc)
            ok = False
        # Back off: firmware without cmd 12 refuses it every time.
        interval = (RANGING_WATCH_INTERVAL_S if ok
                    else min(interval * 2, RANGING_WATCH_MAX_INTERVAL_S))


async def _set_profile(state, profile_id: int) -> None:
    """Inbound `set_profile`. Presets are HOST-COMPOSED (2026-08-05): resolve the id to
    its `profiles.PRESETS` entry and apply it as ONE `SET_MANUAL_PARAMS` (cmd 9) plus
    the preset's IMU/env rate (cmd 11) -- NOT the wire `SET_RANGING_PROFILE` (cmd 8),
    whose firmware-resident table is fixed and cannot carry an IMU rate. The device
    readback is re-labelled back to the preset by `_match_profile_id`, so the UI still
    shows the preset as `applied`. MANUAL is driven by the manual panel, not here."""
    rs: RangingState = state.ranging_state
    try:
        pid = profiles.ProfileId(profile_id)
    except ValueError:
        log.warning("set_profile: unknown profile id %r", profile_id)
        return
    cfg = profiles.PRESETS.get(pid)
    if cfg is None:
        log.warning("set_profile: %s is not a composable preset", pid.name)
        return
    # Ranging half: validated host-side and device-confirmed by SET_MANUAL_PARAMS.
    await _set_manual_params(
        state,
        ranging_mode=profiles.RANGING_MODE_TO_STR[cfg.ranging_mode],
        fps=cfg.fps, exposure_ms=cfg.exposure_ms,
        power_mode=profiles.POWER_MODE_TO_STR[cfg.power_mode])
    # Only apply the IMU half if the ranging half actually landed: an error, or a
    # still-pending flag (the ranging command was rejected because another was in
    # flight), means we must not push an IMU change on top.
    if rs.error or rs.pending:
        return
    if cfg.imu_env_rate_hz is not None:
        await _set_imu_env_rate(state, int(cfg.imu_env_rate_hz))


async def _set_manual_params(state, *, ranging_mode, fps, exposure_ms, power_mode) -> None:
    """Inbound `set_manual_params`. Validates through `roomscan.profiles`
    first (so a rejected request never touches the device), then sends the
    WHOLE candidate as one atomic `SET_MANUAL_PARAMS` (cmd 9) -- never four
    independent operations. Commits `applied_*` straight from cmd 9's own
    ACK, which already IS the device readback."""
    rs: RangingState = state.ranging_state
    ctrl = getattr(state, "controller", None)
    client = getattr(state, "client", None)
    rs.transport = _transport_kind(ctrl)
    if client is None or rs.transport == "replay":
        rs.error = "ranging control unavailable in replay"
        await _bc()._broadcast_ranging(state)
        return
    if rs.pending:
        log.warning("set_manual_params: rejected -- a ranging command is already pending")
        return

    rm = _STR_TO_RANGING_MODE.get(ranging_mode)
    pm = _STR_TO_POWER_MODE.get(power_mode)
    if rm is None or pm is None or not isinstance(fps, int) or not isinstance(exposure_ms, int):
        log.warning("set_manual_params: invalid request ranging_mode=%r fps=%r exposure_ms=%r "
                   "power_mode=%r", ranging_mode, fps, exposure_ms, power_mode)
        rs.error = "invalid manual params request"
        await _bc()._broadcast_ranging(state)
        return

    rs.requested_profile_id = int(profiles.ProfileId.MANUAL)
    rs.requested_manual = {"ranging_mode": ranging_mode, "fps": fps,
                          "exposure_ms": exposure_ms, "power_mode": power_mode}
    rs.pending_kind = "manual"

    params = profiles.ManualParams(rm, fps, exposure_ms, pm)
    validation = profiles.validate_manual_params(params)
    if not validation.ok:
        rs.error = "; ".join(validation.errors)
        await _bc()._broadcast_ranging(state)
        return

    rs.pending = True
    rs.error = None
    await _bc()._broadcast_ranging(state)

    wire_params = _manual_params_to_wire(params)
    try:
        result, ack = await asyncio.to_thread(client.send_manual_params, wire_params)
    except TimeoutError as exc:
        rs.error = f"SET_MANUAL_PARAMS timeout: {exc}"
        rs.pending, rs.pending_kind = False, None
        await _bc()._broadcast_ranging(state)
        return
    except ProtocolError as exc:
        rs.error = f"SET_MANUAL_PARAMS protocol error: {exc}"
        rs.pending, rs.pending_kind = False, None
        await _bc()._broadcast_ranging(state)
        return
    if result != ResultCode.OK:
        rs.error = f"SET_MANUAL_PARAMS -> {result.name}"
        rs.pending, rs.pending_kind = False, None
        await _bc()._broadcast_ranging(state)
        return
    _commit_ranging_ack(state, ack)
    rs.pending, rs.pending_kind = False, None
    await _bc()._broadcast_ranging(state)


async def _set_imu_env_rate(state, rate_hz: int) -> None:
    """Inbound `set_imu_env_rate`. Independent pending command from ranging
    (Task 10 item 8) -- `SET_IMU_ENV_RATE` (cmd 11), off the event loop.
    `rate_hz=0` means coupled. Honest with today's firmware: an UNKNOWN_CMD
    result is reported as an error and `applied_rate_hz` is left untouched
    (never adopts the request as if it had been confirmed)."""
    ie: ImuEnvRateState = state.imu_env_state
    ctrl = getattr(state, "controller", None)
    client = getattr(state, "client", None)
    if client is None or _transport_kind(ctrl) == "replay":
        ie.error = "IMU/env rate control unavailable in replay"
        await _bc()._broadcast_ranging(state)
        return
    if ie.pending:
        log.warning("set_imu_env_rate: rejected -- a rate command is already pending")
        return

    ie.requested_rate_hz = int(rate_hz)
    validation = profiles.validate_imu_env_rate(rate_hz or None)
    if not validation.ok:
        ie.error = "; ".join(validation.errors)
        await _bc()._broadcast_ranging(state)
        return
    ie.warning = "; ".join(validation.warnings) if validation.warnings else None
    ie.pending = True
    ie.error = None
    await _bc()._broadcast_ranging(state)

    try:
        result, applied = await asyncio.to_thread(client.send_imu_env_rate, int(rate_hz))
    except TimeoutError as exc:
        ie.error = f"SET_IMU_ENV_RATE timeout: {exc}"
        ie.pending = False
        await _bc()._broadcast_ranging(state)
        return
    except ProtocolError as exc:
        ie.error = f"SET_IMU_ENV_RATE protocol error: {exc}"
        ie.pending = False
        await _bc()._broadcast_ranging(state)
        return
    if result != ResultCode.OK:
        ie.error = f"SET_IMU_ENV_RATE -> {result.name}"
        ie.pending = False
        await _bc()._broadcast_ranging(state)
        return
    ie.applied_rate_hz = int(applied)
    ie.initialized = True
    ie.error = None
    ie.pending = False
    _recompute_ranging_estimate(state)
    await _bc()._broadcast_ranging(state)


def _view_ready(ui: "UiState", controller=None) -> bool:
    """The ONE predicate for "View is showing a genuinely loaded, matching
    capture" (issue #101 step 3): `ui.source == "view"`, the controller is
    actually replaying (not live, not mid-swap with `replay_path` not yet
    updated), and the file it is replaying is exactly the one the UI believes
    is selected.

    False for every OTHER case, including source != "view" -- this predicate
    says nothing about Live/Splat readiness; a call site that must also admit
    those combines it with its own `ui.source != "view"` check. It is False
    while View is just the capture BROWSER (nothing picked yet, the
    `set_source` empty-selection branch) and equally False in the brief
    window between `load_capture` swapping the reader and `replay_path`
    landing on the new file -- both cases where a live/stale frame must not
    reach the client (the defect this issue fixes)."""
    if ui.source != "view":
        return False
    if not ui.selected_capture or controller is None:
        return False
    if controller.mode != "replay" or not controller.replay_path:
        return False
    return os.path.basename(controller.replay_path) == ui.selected_capture


def _state_message(ui: UiState, controller=None, detailed=None,
                   calibration_available: bool = False) -> dict:
    """Authoritative presentation state.

    ``mode`` is emitted for one release so existing automation remains usable;
    new clients must use the unambiguous Live/View ``source`` + ``display``.
    """
    detail = None
    if controller is not None and controller.mode == "replay" and controller.replay_path:
        try:
            detail = sidecar_status(controller.replay_path, RESULTS_DIR,
                                    getattr(detailed, "preset", None))
        except OSError:
            detail = None
    slam_available = not (controller is not None and controller.mode == "replay" and
                          not controller.index.get("has_stream_9", False))
    return {"type": "state", "color_mode": ui.color_mode,
            "ir_colormap": ui.ir_colormap, "ir_freeze": ui.ir_freeze,
            "view_colormap": ui.view_colormap, "point_size": ui.point_size,
            "point_size_auto": ui.point_size_auto,
            "see_through": ui.see_through,
            "surface_enabled": ui.surface_enabled,
            "surface_mode": ui.surface_mode,
            "surface_threshold_pct": ui.surface_threshold_pct,
            "view_mode": ui.view_mode,
            "view_cam": {m: asdict(c) for m, c in ui.view_cam.items()},
            "orbit_enabled": ui.orbit_enabled,
            "orbit_speed_deg_s": ui.orbit_speed_deg_s,
            "orbit_mode": ui.orbit_mode,
            "orbit_amplitude_deg": ui.orbit_amplitude_deg,
            # Thin-client voxel framing/tone (#215); the CrowPanel modal reads
            # and edits these via `set_thin_view`.
            "thin_view": asdict(ui.thin_view),
            "mode": ui.mode, "source": ui.source, "display": ui.display,
            "selected_capture": ui.selected_capture,
            "selected_splat": ui.selected_splat, "detailed": detail,
            "slam_available": slam_available,
            # issue #101: the client's reset barrier. `stream_generation` bumps
            # on every live/replay/capture swap (`SessionController.generation`);
            # `ws.js` fires a local `stream_reset` when it changes so every
            # display module clears its OLD-source state before the new
            # `state`/data lands. `stream_ready` is `_view_ready` widened to
            # "Live/Splat are always ready, View only once its predicate holds"
            # -- while it's False the client keeps the capture browser visible
            # and shows nothing else.
            "stream_generation": getattr(controller, "generation", 0),
            "stream_ready": ui.source != "view" or _view_ready(ui, controller),
            "slam_trajectory": ui.slam_trajectory,
            "slam_walls": ui.slam_walls, "slam_follow": ui.slam_follow,
            "idle_enabled": ui.idle_enabled, "idle_level": ui.idle_level,
            "browser_idle_timeout_s": ui.browser_idle_timeout_s,
            "browser_sort": ui.browser_sort, "browser_view": ui.browser_view,
            "browser_thumbs": ui.browser_thumbs,
            "orientation_mode": ui.orientation_mode,
            "orientation_labels": list(ui.orientation_labels),
            "yaw_offset_deg": ui.yaw_offset_deg,
            "elevation_datum_ft": ui.elevation_datum_ft,
            "calibrated": ui.calibrated,
            "calibration_available": calibration_available}


# --- settings persistence (Web Phase 5) -------------------------------------
#
# The web UI's display preferences live in the SAME `roomscan.toml` [viewer]
# table the desktop viewer/panel uses, so a single config follows the user
# across both frontends. Only the web-owned prefs below (the six display toggles
# plus the two sensor auto-idle prefs) are written; every other [viewer] field
# (fov/port/near-mode/yaw-fusion/...) is preserved verbatim because we mutate and
# re-save the whole loaded `ViewerConfig`.
#
# `mode` is deliberately NOT persisted/restored: the SLAM worker is armed lazily
# on the first `set_mode slam` (no GPU burned until then), so a server restart
# always comes up in real-time regardless of the last session -- restoring into
# SLAM would silently spin up the GPU on launch. The desktop panel keeps its own
# `mode` in the file; the web app leaves that field untouched.

def ui_from_config(cfg: ViewerConfig) -> UiState:
    """Seed a fresh `UiState` from a loaded `ViewerConfig`, validating each
    field against the web app's allowed values and falling back to the UiState
    default on anything unrecognized. `mode` is not restored (see note above)."""
    ui = UiState()
    ui.calibrated = bool(cfg.flatfield_enabled)
    if cfg.color in _VALID_COLOR_MODES:
        ui.color_mode = cfg.color
    if cfg.ir_colormap in _VALID_IR_COLORMAPS:
        ui.ir_colormap = cfg.ir_colormap
    ui.ir_freeze = bool(cfg.ir_freeze_range)
    if cfg.view_colormap in _VALID_VIEW_COLORMAPS:
        ui.view_colormap = cfg.view_colormap
    if 0.001 <= float(cfg.web_point_size) <= 1.0:   # same range `set_view` enforces
        ui.point_size = float(cfg.web_point_size)
    ui.point_size_auto = bool(cfg.web_point_size_auto)
    try:
        see = float(cfg.web_see_through)
    except (TypeError, ValueError):
        see = None
    if see is not None and _SEE_THROUGH_RANGE[0] <= see <= _SEE_THROUGH_RANGE[1]:
        ui.see_through = see
    ui.surface_enabled = bool(cfg.surface_enabled)
    if cfg.surface_mode in _VALID_SURFACE_MODES:
        ui.surface_mode = cfg.surface_mode
    ui.surface_threshold_pct = float(cfg.surface_threshold_pct)
    if cfg.web_view_mode in _VALID_VIEW_MODES:
        ui.view_mode = cfg.web_view_mode
    for mode, keys in _VIEW_CAM_CONFIG_KEYS.items():
        cam = ui.view_cam[mode]
        for key, (attr, (lo, hi)) in zip(keys, _VIEW_CAM_FIELDS):
            try:
                v = float(getattr(cfg, key))
            except (TypeError, ValueError):
                continue                      # corrupt value: keep the default
            if lo <= v <= hi:
                setattr(cam, attr, v)
    ui.orbit_enabled = bool(cfg.web_orbit_enabled)
    try:
        speed = float(cfg.web_orbit_speed_deg_s)
    except (TypeError, ValueError):
        speed = None
    if speed is not None and _ORBIT_SPEED_RANGE[0] <= speed <= _ORBIT_SPEED_RANGE[1]:
        ui.orbit_speed_deg_s = speed
    if cfg.web_orbit_mode in _VALID_ORBIT_MODES:
        ui.orbit_mode = cfg.web_orbit_mode
    try:
        amplitude = float(cfg.web_orbit_amplitude_deg)
    except (TypeError, ValueError):
        amplitude = None
    if amplitude is not None and _ORBIT_AMPLITUDE_RANGE[0] <= amplitude <= _ORBIT_AMPLITUDE_RANGE[1]:
        ui.orbit_amplitude_deg = amplitude
    # Thin-client voxel view (#215): tone + FPV framing + auto-orbit knobs.
    if cfg.thin_view_colormap in _VALID_THIN_COLORMAPS:
        ui.thin_view.colormap = cfg.thin_view_colormap
    ui.thin_view.orbit_enabled = bool(cfg.thin_view_orbit_enabled)
    ui.thin_view.point_size_auto = bool(cfg.thin_view_point_size_auto)
    for key, attr, (lo, hi) in (
            ("thin_view_distance_m", "distance_m", _CAM_DISTANCE_RANGE),
            ("thin_view_height_m", "height_m", _CAM_HEIGHT_RANGE),
            ("thin_view_rotation_deg", "rotation_deg", _CAM_ROTATION_RANGE),
            ("thin_view_orbit_speed_deg_s", "orbit_speed_deg_s", _ORBIT_SPEED_RANGE),
            ("thin_view_orbit_amplitude_deg", "orbit_amplitude_deg", _ORBIT_AMPLITUDE_RANGE),
            ("thin_view_point_size", "point_size", _THIN_POINT_SIZE_RANGE)):
        try:
            v = float(getattr(cfg, key))
        except (TypeError, ValueError):
            continue                          # corrupt value: keep the default
        if lo <= v <= hi:
            setattr(ui.thin_view, attr, v)
    ui.slam_trajectory = bool(cfg.slam_trajectory)
    if cfg.slam_walls in _VALID_WALL_MODES:
        ui.slam_walls = cfg.slam_walls
    ui.slam_follow = bool(cfg.slam_follow)
    ui.idle_enabled = bool(cfg.sensor_idle_enabled)
    if cfg.sensor_idle_level in _VALID_IDLE_LEVELS:
        ui.idle_level = cfg.sensor_idle_level
    if float(cfg.browser_idle_timeout_s) > 0:
        ui.browser_idle_timeout_s = float(cfg.browser_idle_timeout_s)
    # The Sensors card's decomposition picker is gone (owner ask, 2026-07-31:
    # the owner only used World) -- coerce ANY stored value to "world" so a
    # config written before this change (e.g. still "zyx") can't leave the UI
    # pinned to a mode it no longer offers a picker for. `set_orientation
    # {mode}` still accepts any `_VALID_ORIENTATION_MODES` value on the wire
    # for the deprecated desktop panel, but a fresh boot always starts World.
    ui.orientation_mode = "world"
    # One-time migration off the pre-World label default. `_persist_ui` writes
    # every field on ANY UI change, so a config that has never had its labels
    # touched still carries "Roll,Pitch,Yaw" -- and without this the World
    # relabelling would be invisible to exactly the installs that need it, since
    # the stored value shadows the new default forever. Only the exact old
    # default migrates; any other stored value is a real customization and is
    # left alone, and retyping "Roll/Pitch/Yaw" by hand re-migrates only on the
    # next boot, which is a fair price for not stranding the wrong labels.
    if cfg.web_browser_sort in _VALID_BROWSER_SORTS:
        ui.browser_sort = cfg.web_browser_sort
    if cfg.web_browser_view in _VALID_BROWSER_VIEWS:
        ui.browser_view = cfg.web_browser_view
    ui.browser_thumbs = bool(cfg.web_browser_thumbs)
    stored_labels = _sanitize_axis_labels(cfg.orientation_labels.split(","))
    ui.orientation_labels = (DEFAULT_AXIS_LABELS if stored_labels == _LEGACY_AXIS_LABELS
                             else stored_labels)
    try:
        ui.yaw_offset_deg = float(cfg.yaw_offset_deg)
    except (TypeError, ValueError):
        pass   # keep the UiState default (0.0) on a corrupt config value
    # Elevation datum: None (absolute reading) is the normal state, and the
    # flat-TOML writer round-trips it through "" -- so anything that isn't a
    # finite number is treated as "no datum" rather than propagated.
    ui.elevation_datum_ft = None
    if cfg.elevation_datum_ft is not None:
        try:
            datum = float(cfg.elevation_datum_ft)
        except (TypeError, ValueError):
            datum = None
        if datum is not None and math.isfinite(datum):
            ui.elevation_datum_ft = datum
    return ui


def apply_ui_to_config(ui: UiState, cfg: ViewerConfig) -> None:
    """Copy the web-owned prefs from `ui` into `cfg` in place (the six display
    toggles + the two sensor auto-idle prefs; leaving `mode` and every non-web
    field alone), ready to `cfg.save()`."""
    cfg.color = ui.color_mode
    cfg.flatfield_enabled = bool(ui.calibrated)
    cfg.ir_colormap = ui.ir_colormap
    cfg.ir_freeze_range = bool(ui.ir_freeze)
    cfg.view_colormap = ui.view_colormap
    cfg.web_point_size = float(ui.point_size)
    cfg.web_point_size_auto = bool(ui.point_size_auto)
    cfg.web_see_through = float(ui.see_through)
    cfg.surface_enabled = bool(ui.surface_enabled)
    cfg.surface_mode = ui.surface_mode
    cfg.surface_threshold_pct = float(ui.surface_threshold_pct)
    cfg.web_view_mode = ui.view_mode
    for mode, keys in _VIEW_CAM_CONFIG_KEYS.items():
        cam = ui.view_cam[mode]
        for key, (attr, _range) in zip(keys, _VIEW_CAM_FIELDS):
            setattr(cfg, key, float(getattr(cam, attr)))
    cfg.web_orbit_enabled = bool(ui.orbit_enabled)
    cfg.web_orbit_speed_deg_s = float(ui.orbit_speed_deg_s)
    cfg.web_orbit_mode = ui.orbit_mode
    cfg.web_orbit_amplitude_deg = float(ui.orbit_amplitude_deg)
    tv = ui.thin_view
    cfg.thin_view_colormap = tv.colormap
    cfg.thin_view_distance_m = float(tv.distance_m)
    cfg.thin_view_height_m = float(tv.height_m)
    cfg.thin_view_rotation_deg = float(tv.rotation_deg)
    cfg.thin_view_orbit_enabled = bool(tv.orbit_enabled)
    cfg.thin_view_orbit_speed_deg_s = float(tv.orbit_speed_deg_s)
    cfg.thin_view_orbit_amplitude_deg = float(tv.orbit_amplitude_deg)
    cfg.thin_view_point_size = float(tv.point_size)
    cfg.thin_view_point_size_auto = bool(tv.point_size_auto)
    cfg.slam_trajectory = bool(ui.slam_trajectory)
    cfg.slam_walls = ui.slam_walls
    cfg.slam_follow = bool(ui.slam_follow)
    cfg.sensor_idle_enabled = bool(ui.idle_enabled)
    cfg.sensor_idle_level = ui.idle_level
    cfg.browser_idle_timeout_s = float(ui.browser_idle_timeout_s)
    cfg.web_browser_sort = ui.browser_sort
    cfg.web_browser_view = ui.browser_view
    cfg.web_browser_thumbs = bool(ui.browser_thumbs)
    cfg.orientation_mode = ui.orientation_mode
    cfg.orientation_labels = ",".join(ui.orientation_labels)
    cfg.yaw_offset_deg = float(ui.yaw_offset_deg)
    cfg.elevation_datum_ft = (None if ui.elevation_datum_ft is None
                              else float(ui.elevation_datum_ft))


def _persist_ui(state) -> None:
    """Best-effort write of the current UiState display prefs to roomscan.toml.
    A no-op when no `ViewerConfig` is attached (tests build state directly), and
    a swallowed-with-a-warning failure on any write error (read-only fs, etc.) --
    a viewer must never crash a color click because the config dir is unwritable.

    Re-loads the file first so any non-web field a concurrent editor changed is
    preserved (we only ever own the six display prefs); `ViewerConfig.load`
    tolerates a missing/corrupt file by returning defaults, so this never raises
    on the read side."""
    cfg = getattr(state, "config", None)
    if cfg is None:
        return
    cfg = ViewerConfig.load()
    apply_ui_to_config(state.ui_state, cfg)
    try:
        cfg.save()
    except OSError as exc:
        log.warning("could not persist settings to roomscan.toml: %s", exc)
        return
    state.config = cfg


# --- recording & playback pure helpers (no socket, no thread) ---------------

def speed_to_interval(speed_fps: float) -> float:
    """Playback fps -> per-frame pacer interval; 0 (or <=0) means as-fast-as-decoded."""
    return 1.0 / speed_fps if speed_fps and speed_fps > 0 else 0.0


def sanitize_capture_name(name, captures_dir) -> Path | None:
    """Resolve an inbound capture name to a real file under `captures_dir`, or
    None. Basename-only (no path separators / traversal), must end in `.bin`,
    must exist. The frontend only ever sends names we handed it, but a WS peer
    is untrusted, so this is the load path's whole security surface."""
    if not name or not isinstance(name, str):
        return None
    base = os.path.basename(name)
    if base != name or not base.endswith(".bin"):
        return None
    p = Path(captures_dir) / base
    return p if p.is_file() else None


def sanitize_new_capture_name(name, captures_dir) -> str | None:
    """User-typed rename target (post-recording naming modal) -> a safe basename
    ending in `.bin`, or None if empty/traversal/separator/already-exists.
    `.bin` is appended if the user didn't type it. Does not check the source
    file exists — that is the caller's job (it knows which file it's renaming)."""
    if not isinstance(name, str):
        return None
    stripped = name.strip()
    if not stripped:
        return None
    base = stripped if stripped.endswith(".bin") else stripped + ".bin"
    if os.path.basename(base) != base:
        return None                        # path separators / traversal
    if (Path(captures_dir) / base).exists():
        return None
    return base


def sanitize_video_name(name, captures_dir) -> Path | None:
    """Resolve an inbound source-video name to a real ``.mp4``/``.mov`` under
    `captures_dir`, or None. Basename-only (no traversal), extension allow-list,
    must exist -- the whole security surface for `/capture_video/{name}` and the
    `build_splat` command (a WS peer is untrusted). Mirrors sanitize_capture_name."""
    if not name or not isinstance(name, str):
        return None
    base = os.path.basename(name)
    if base != name or os.path.splitext(base)[1].lower() not in (".mp4", ".mov"):
        return None
    p = Path(captures_dir) / base
    return p if p.is_file() else None


_CAPTURE_INFO_CACHE: dict[tuple[str, int, int], dict] = {}


def scan_capture_metadata(path) -> dict:
    """Header-only library scan; avoids loading a multi-hundred-MB capture.

    The selected capture still receives the CRC-verified ``build_capture_index``
    needed for seek. This scan is display metadata only and stops safely at the
    first malformed/truncated frame.
    """
    frames, times, have_imu = 0, [], False
    with open(path, "rb") as f:
        while True:
            raw = f.read(HEADER_SIZE)
            if len(raw) < HEADER_SIZE:
                break
            try:
                hdr = FrameHeader.unpack(raw)
            except ProtocolError:
                break
            if hdr.payload_len < 0:
                break
            f.seek(hdr.payload_len + 4, os.SEEK_CUR)
            if hdr.frame_type != FrameType.DATA:
                continue
            have_imu = have_imu or hdr.stream_id == StreamId.IMU_QUAT
            if hdr.stream_id in (StreamId.RAW_3DMD, StreamId.DEPTH_ZF32):
                frames += 1
                times.append(hdr.t_us)
    valid = len(times) >= 2 and times[-1] > times[0] and all(b >= a for a, b in zip(times, times[1:]))
    return {"frames": frames, "has_stream_9": have_imu,
            "duration_s": round((times[-1] - times[0]) / 1e6 if valid else frames / 30.0, 3),
            "timestamped": valid}


def _capture_info(path) -> dict:
    """Cached lightweight metadata for the View library."""
    p = Path(path)
    st = p.stat()
    key = (str(p), st.st_size, st.st_mtime_ns)
    cached = _CAPTURE_INFO_CACHE.get(key)
    if cached is not None:
        return dict(cached)
    out = scan_capture_metadata(p)
    _CAPTURE_INFO_CACHE[key] = out
    return dict(out)


_SIDECAR_SUMMARY_CACHE: dict[tuple[str, int, int], dict] = {}


def _sidecar_summary(capture, results_dir) -> dict | None:
    """Reconstruction summary for the browser tile, or None if there is none.

    ``{exists, current, frames, path_m, gap_m, horizontal_gap_m,
    vertical_gap_m, vertical_divergence, area_m2}``. Distance travelled and area
    covered only exist where a reconstruction does -- they are outputs of the
    SLAM run, not of the capture -- so a capture with no sidecar renders an em
    dash rather than a zero.

    Cached on the MANIFEST's own `(path, size, mtime_ns)`, not the capture's: the
    sidecar changes independently (a rebuild rewrites it while the capture is
    byte-identical), so keying on the capture would serve a stale summary
    forever. `area_m2` is absent from every manifest written before 2026-07-31
    and reads as None -- deliberately not backfilled, since recomputing it means
    re-running the reconstruction.
    """
    mpath = sidecar_paths(capture, results_dir)["manifest"]
    try:
        st = mpath.stat()
    except OSError:
        return None
    key = (str(mpath), st.st_size, st.st_mtime_ns)
    cached = _SIDECAR_SUMMARY_CACHE.get(key)
    if cached is not None:
        return dict(cached)
    try:
        status = sidecar_status(capture, results_dir)
    except OSError:
        return None
    if not status.get("exists"):
        return None
    stats = (status.get("manifest") or {}).get("stats") or {}
    out = {"exists": True, "current": bool(status.get("current")),
           "frames": stats.get("frames"), "path_m": stats.get("path_m"),
           "gap_m": stats.get("gap_m"),
           "horizontal_gap_m": stats.get("horizontal_gap_m"),
           "vertical_gap_m": stats.get("vertical_gap_m"),
           "vertical_divergence": stats.get("vertical_divergence"),
           "area_m2": stats.get("area_m2")}
    _SIDECAR_SUMMARY_CACHE[key] = out
    return dict(out)


def _forget_capture_caches(path) -> None:
    """Drop every cache entry keyed on `path` (both the capture info scan and the
    sidecar summary), after a rename or a delete.

    Both caches are unbounded and keyed on `(path, size, mtime_ns)`, so without
    this a long-lived server accumulates one dead entry per renamed/deleted file
    forever -- and a rename back to an old name would serve the pre-rename scan.
    """
    p = str(Path(path))
    stem = Path(path).stem
    for key in [k for k in _CAPTURE_INFO_CACHE if k[0] == p]:
        _CAPTURE_INFO_CACHE.pop(key, None)
    for key in [k for k in _SIDECAR_SUMMARY_CACHE
                if Path(k[0]).name == f"{stem}.slam.json"]:
        _SIDECAR_SUMMARY_CACHE.pop(key, None)


def _move_sidecars_and_thumbs(old_path, new_path, results_dir) -> None:
    """Carry a renamed capture's derived artifacts with it.

    The reconstruction sidecar MUST follow (and its manifest be patched) or
    `sidecar_status` reports `stale` and the UI offers a pointless rebuild --
    see `detailed.rename_sidecar`. The thumbnail follows too: its cache key is
    `<stem>__<size>_<mtime_ns>`, and a POSIX rename leaves mtime untouched, so
    only the stem changes. Best-effort; a failure here costs a regenerated tile.
    """
    try:
        detailed_rename_sidecar(old_path, new_path, results_dir)
    except Exception:                                # never break a rename
        log.warning("sidecar rename failed for %s", Path(old_path).name, exc_info=True)
    old_stem, new_stem = Path(old_path).stem, Path(new_path).stem
    try:
        for t in Path(thumbs_mod.THUMBS_DIR).glob(f"{old_stem}__*.png"):
            os.replace(t, t.with_name(new_stem + t.name[len(old_stem):]))
    except OSError:
        pass
    _forget_capture_caches(new_path)


def _remove_thumbs(capture) -> None:
    """Delete every cached tile for a capture (any size / any mtime generation).
    An orphaned thumbnail is unreachable anyway -- `/thumb/<name>` 404s once the
    capture is gone -- so it would just occupy disk forever."""
    try:
        for t in Path(thumbs_mod.THUMBS_DIR).glob(f"{Path(capture).stem}__*.png"):
            t.unlink(missing_ok=True)
    except OSError:
        pass


def list_captures(captures_dir, results_dir=RESULTS_DIR,
                  thumbs_dir=thumbs_mod.THUMBS_DIR) -> list[dict]:
    """View-library entries including SLAM capability and real duration.

    `results_dir`/`thumbs_dir` are KEYWORD-defaulted so every existing caller and
    test keeps working unchanged; the browser (§12) is the only thing that reads
    the two fields they add:

      * `has_thumb` -- whether a cached tile already exists on disk. The client
        requests `/thumb/<name>` either way (the route generates on demand); this
        only lets it know which tiles will be instant.
      * `slam` -- `_sidecar_summary`, or None.
    """
    d = Path(captures_dir)
    if not d.is_dir():
        return []
    # The estimate is attached to the library item so the confirmation dialog
    # can state it before starting a potentially long offline job.
    preset = DetailedSlamPreset.load()
    cuda = preferred_device().startswith("CUDA")
    items = []
    for p in sorted(d.glob("*.bin")):
        try:
            st = p.stat()
        except OSError:
            continue
        try:
            info = _capture_info(p)
        except (OSError, ProtocolError):
            info = {"frames": 0, "has_stream_9": False, "duration_s": 0.0, "timestamped": False}
        try:
            has_thumb = thumbs_mod.thumb_path(p, thumbs_dir).is_file()
        except OSError:
            has_thumb = False
        items.append({"name": p.name, "bytes": st.st_size, "mtime": round(st.st_mtime, 1),
                      **info, "has_thumb": has_thumb,
                      "slam": _sidecar_summary(p, results_dir),
                      "detailed_estimate": estimate_seconds(
                          info["frames"], preset, cuda=cuda)})
    items.sort(key=lambda x: x["mtime"], reverse=True)
    return items


def build_captures_message(captures_dir) -> dict:
    return {"type": "captures", "items": list_captures(captures_dir)}


def build_splats_message(results_dir=RESULTS_DIR) -> dict:
    """The `splats` list for the Splat-source picker (built splats, newest first).

    Each entry carries a `ply_url` under the existing `/results` static mount and
    the levelling `transform`, so the client fetches + orients a splat with no new
    binary tag or route.
    """
    return {"type": "splats", "items": list_splats_on_disk(results_dir)}


def build_source_videos_message(captures_dir=CAPTURES_DIR, results_dir=RESULTS_DIR) -> dict:
    """The `source_videos` list for the Splat-mode capture viewer: the phone videos
    in `captures/`, each with the splats built from it, plus the `SplatPreset`
    defaults that seed the build-settings form."""
    return {"type": "source_videos",
            "items": list_source_videos(captures_dir, results_dir),
            "defaults": splat_defaults()}


def build_capture_index(path) -> dict:
    """Linear, CRC-verified scan of a capture's frame boundaries (§3).

    Returns {n_frames, offsets, seqs, calib_spans}: byte offsets + device seqs of
    each DATA depth frame (RAW_3DMD / DEPTH_ZF32), and the byte spans of CALIB
    frames in file order (a seek pre-feeds the governing CALIB so the transform
    stage has calibration). Frames are self-delimiting; the CRC check rejects a
    MAGIC that happens to fall inside a payload."""
    offsets: list[int] = []
    seqs: list[int] = []
    timestamps_us: list[int] = []
    calib_spans: list[tuple[int, int]] = []
    has_stream_9 = False
    with open(path, "rb") as f:
        data = f.read()
    n = len(data)
    i = 0
    while True:
        j = data.find(MAGIC, i)
        if j < 0 or j + HEADER_SIZE > n:
            break
        try:
            hdr = FrameHeader.unpack(data[j:j + HEADER_SIZE])
        except ProtocolError:
            i = j + 1
            continue
        total = HEADER_SIZE + hdr.payload_len + 4
        if j + total > n:
            break                                   # truncated tail frame
        (crc,) = struct.unpack_from("<I", data, j + total - 4)
        if zlib.crc32(data[j:j + total - 4]) != crc:
            i = j + 1                                # false magic inside a payload
            continue
        if hdr.frame_type == FrameType.DATA:
            has_stream_9 = has_stream_9 or hdr.stream_id == StreamId.IMU_QUAT
            if hdr.stream_id == StreamId.CALIB:
                calib_spans.append((j, j + total))
            elif hdr.stream_id in (StreamId.RAW_3DMD, StreamId.DEPTH_ZF32):
                offsets.append(j)
                seqs.append(hdr.seq)
                timestamps_us.append(hdr.t_us)
        i = j + total
    return {"n_frames": len(offsets), "offsets": offsets, "seqs": seqs,
            "timestamps_us": timestamps_us, "has_stream_9": has_stream_9,
            "calib_spans": calib_spans}


def build_session_message(mode, source_label, has_live, *, rec_active, rec_path,
                          rec_elapsed_s, rec_bytes, is_replay, capture_name,
                          paused, speed_fps, loop, position, total_frames,
                          rec_last_name=None, elapsed_s=None, duration_s=None,
                          timestamped=False) -> dict:
    """Assemble the `session` message (§4) from primitives (pure, unit-tested)."""
    return {
        "type": "session",
        "mode": mode,
        "source_label": source_label,
        "has_live": has_live,
        "recording": {
            "active": rec_active,
            "path": rec_path,
            "elapsed_s": rec_elapsed_s,
            "bytes": rec_bytes,
            "last_name": rec_last_name,
        },
        "playback": {
            "is_replay": is_replay,
            "capture_name": capture_name,
            "paused": paused,
            "speed_fps": speed_fps,
            "loop": loop,
            "position": position,
            "total_frames": total_frames,
            "elapsed_s": elapsed_s,
            "duration_s": duration_s,
            "timestamped": bool(timestamped),
        },
    }


# --- runtime source-swap + session controller (§2) --------------------------

class _NoCloseSource:
    """Delegating proxy whose `close()` is a no-op, so `pump()`'s
    `finally: source.close()` never closes the persistent live device when the
    reader is swapped to replay. Go Live re-uses the same open source (no UDP
    re-probe / serial re-open). Real teardown calls the underlying close."""

    def __init__(self, inner):
        self._inner = inner

    def read(self) -> bytes:
        return self._inner.read()

    def write(self, data: bytes) -> None:
        self._inner.write(data)

    def close(self) -> None:
        pass


class _PrefixSource:
    """Yields `prefix` bytes once, then delegates to an inner FileSource. Used
    for scrub-seek: the prefix is the governing CALIB frame(s) so the transform
    stage has calibration before the first RAW frame at the seek offset. Carries
    `eof_on_empty` so `pump()` stops at the inner file's EOF (it is not itself a
    FileSource)."""

    eof_on_empty = True

    def __init__(self, prefix: bytes, inner):
        self._prefix = prefix
        self._inner = inner

    def read(self) -> bytes:
        if self._prefix:
            p = self._prefix
            self._prefix = b""
            return p
        return self._inner.read()

    def write(self, data: bytes) -> None:
        pass

    def close(self) -> None:
        self._inner.close()


class SlamRunner:
    """Owns the SLAM compute for the web app (web Phase 4). Wraps the reused
    `make_slam_worker` (local CUDA:0 worker here; remote SlamService if
    configured) + `MeshPrep`, both off-thread, and turns their output into the
    `slam` JSON + MESH binary the broadcaster ships. Feeds/polls run on the
    async broadcaster; enter/leave/reset/save run off the event loop (to_thread)
    under a lock so they never race a poll.

    Lifecycle: `set_active(True)` arms it; the worker+meshprep are built lazily
    on the first `submit()` (which is when the frame width/height are known) so
    real-time mode constructs no Open3D/GPU state. `set_active(False)` and
    `reset()` tear the pipeline down; `reset()` is called on a source-swap so a
    new capture / Go Live starts a fresh map."""

    def __init__(self, *, bus: LogBus, fov_h: float = 55.0, fov_v: float = 42.0,
                 resource_sampler=None):
        self._bus = bus
        self._fov_h = float(fov_h)
        self._fov_v = float(fov_v)
        # Optional `ResourceSampler` (metrics.py), already running at its own
        # ~0.7 s cadence for the `metrics` message -- reused here (plan item
        # 2) so the `slam` message's GPU/VRAM fields cost nothing extra on
        # this loop; see `_slam_gpu_fields`. None in tests / a hand-built
        # runner, same as everywhere else this pattern appears.
        self._resource_sampler = resource_sampler
        self._lock = threading.Lock()
        self._active = False
        self._worker = None
        self._meshprep = None
        self._wh = None                 # (width, height) once known
        self._mesh_seq = 0
        self._last_mesh = object()      # identity sentinel; never == a real mesh
        self._last_source_verts = 0
        # Resolved compute device string (e.g. "CUDA:0"), for the `slam`
        # message / HUD (BUG-061 Part B -- SLAM's device was invisible: the
        # owner had to trust a log line). None until a worker exists.
        #
        # Plan item 2 (2026-08-02): this is refreshed from `worker.device`
        # on every `poll()`, not set once at construction time -- see that
        # property's docstring on Mapper/SlamWorker/RemoteSlamWorker. A
        # remote worker's device is unknown until its first POSE response,
        # so re-reading it here (cheap: a property read, no NVML/socket
        # call) is what lets it become known partway through a scan instead
        # of staying stuck at whatever the host guessed at construction time.
        self._device: str | None = None
        self._backend: str | None = None
        # Construction now happens on its own thread (BUG-060): `submit` is
        # called from the READER thread, and building the Open3D/CUDA pipeline
        # inline there would stall the reader long enough to overflow the UDP
        # socket. `_generation` invalidates a build that finishes after a
        # teardown, so a swap mid-construction can't install a stale worker.
        self._building = False
        self._generation = 0
        # Byte-rate governor state (BUG-060); see `poll`. The rate is replaced
        # from [slam] when the pipeline is built -- this default only governs
        # the window before that, and a hand-built runner in tests.
        self._mesh_bytes_per_s = 12_000_000.0
        self._next_mesh_at = 0.0
        # #224 (E2 productised). With `[slam] backend = "remote"` the worker is
        # a RemoteSlamWorker; in its default `packet` mesh format the SERVICE
        # runs MeshPrep and ships finished MESH bytes, so `_meshprep` stays
        # None here and `poll()` only forwards -- that is the whole point
        # (tick_share 0.79 -> 0.97, host/tools/spikes/e2_results.md). The
        # supervisor owns the service subprocess and outlives worker
        # teardowns (a map reset must not restart a process); `close()` ends it.
        self._packet_mode = False
        self._supervisor = None

    # ---- lifecycle (inbound thread, via to_thread) --------------------------
    def set_active(self, on: bool) -> None:
        with self._lock:
            if on == self._active:
                return
            self._active = on
            if not on:
                self._teardown_locked()

    def reset(self) -> None:
        """Drop the current map (fresh worker on the next frame). Called on a
        source-swap; safe whether or not SLAM is active."""
        with self._lock:
            self._teardown_locked()

    def _teardown_locked(self) -> None:
        for obj in (self._worker, self._meshprep):
            if obj is not None:
                try:
                    obj.stop()
                except Exception:
                    pass
        self._worker = None
        self._meshprep = None
        self._wh = None
        self._mesh_seq = 0
        self._last_mesh = object()
        self._last_source_verts = 0
        self._device = None
        self._backend = None
        self._packet_mode = False
        self._next_mesh_at = 0.0     # a fresh map publishes its first mesh at once
        self._generation += 1        # orphan any build still in flight

    def _ensure_service(self, cfg, device) -> None:
        """`[slam] backend = "remote"` + `remote_spawn`: make sure the service
        subprocess is listening before `make_slam_worker` tries to connect --
        and, when it has died since (poll() tore the worker down), start it
        again. `make_slam_worker` still falls back to local if this fails, so a
        broken service degrades to today's behaviour, loudly on the bus."""
        from ..slam.supervisor import SlamServiceSupervisor
        if cfg.backend != "remote" or not cfg.remote_spawn:
            return
        sup = self._supervisor
        if sup is None or sup.addr != cfg.remote_addr:
            if sup is not None:
                sup.stop()
            sup = SlamServiceSupervisor(addr=cfg.remote_addr,
                                        device=cfg.remote_device or str(device),
                                        publish=self._bus.publish)
            self._supervisor = sup
        if not sup.ensure():
            self._bus.publish("[slam] service did not come up; make_slam_worker will fall back to local")

    def _construct(self, width: int, height: int):
        # Mirror panel._maybe_start_slam (panel.py:1539): fov from args, device
        # auto (CUDA:0 here), backend picked by make_slam_worker from [slam].
        # MeshPrep budgets from the [slam] view config, same as the desktop.
        from ..slam.backend import make_slam_worker
        from ..slam.config import SlamConfig, preferred_device
        from ..slam.meshprep import MeshPrep
        cfg = SlamConfig.load()
        device = preferred_device()
        self._ensure_service(cfg, device)
        # BUG-062: this used to hand-pick five `[slam]` keys, so icp_mode,
        # voxel_size, max_iter, max_dist, the quality gates and the stationarity
        # knobs were silently ignored by Live SLAM while the CLI and Detailed
        # paths honoured them. `mapper_kwargs()` is the single source; the only
        # live-specific overrides are the measured sensor FOV and the resolved
        # device, applied after so a config key can never shadow them.
        mapper_kwargs = cfg.mapper_kwargs()
        mapper_kwargs.update(fov_h=self._fov_h, fov_v=self._fov_v, device=device)
        worker = make_slam_worker(width, height, **mapper_kwargs)
        worker.start()
        # Packet mode (#224): the service preps + packs, so there is no
        # MeshPrep in this process at all -- `poll()` forwards its bytes.
        packet_mode = (getattr(worker, "backend", "local") == "remote"
                       and getattr(worker, "mesh_format", "arrays") == "packet")
        if packet_mode:
            meshprep = None
        else:
            # `packer`: serialising the packet is O(map) numpy work and used to
            # run on the broadcaster, i.e. on the event loop. It belongs to the
            # prep thread (BUG-060). Decimation stays OFF here -- see MeshPrep.
            meshprep = MeshPrep(vertex_budget=cfg.live_vertex_budget,
                                fps_budget_ms=cfg.fps_budget_ms, packer=pack_mesh)
            meshprep.start()
        self._mesh_bytes_per_s = float(cfg.live_mesh_bytes_per_s)
        # `worker.device`/`worker.backend`: ask the object that was actually
        # built, not the `preferred_device()` guess used to select it (plan
        # item 2 -- see Mapper.device's docstring). For a local worker these
        # agree by construction; for a remote one `worker.device` is None
        # until the first POSE response, which is the honest state to log --
        # `poll()` re-reads it every tick and updates once it's known.
        reported_device = getattr(worker, "device", None) or str(device)
        backend = getattr(worker, "backend", "local")
        # `icp_device` is logged from the built worker, not from `cfg`: item 5
        # made it a `[slam]` knob, and the whole point of BUG-062's lesson is
        # that "what was configured" and "what was constructed" are different
        # claims. None for a remote worker, which owns its own.
        icp_device = getattr(worker, "icp_device", None)
        self._bus.publish(
            f"[slam] worker started, backend={backend} device={reported_device} "
            f"{'icp_device=' + icp_device + ' ' if icp_device else ''}"
            f"{'mesh_format=packet ' if packet_mode else ''}"
            f"({width}x{height})")
        return worker, meshprep, reported_device, backend

    def _build_async(self, width: int, height: int, generation: int) -> None:
        """Construct off the caller's thread, then install under the lock --
        unless a teardown/swap happened meanwhile, in which case the freshly
        built pipeline is stopped rather than adopted."""
        worker = meshprep = device = backend = None
        try:
            worker, meshprep, device, backend = self._construct(width, height)
        except Exception as exc:
            self._bus.publish(f"[slam] worker construction failed: {exc!r}")
        with self._lock:
            self._building = False
            stale = worker is None or not self._active or generation != self._generation
            if not stale:
                self._worker, self._meshprep, self._wh = worker, meshprep, (width, height)
                self._device = device
                self._backend = backend
                self._packet_mode = meshprep is None
        if stale:
            for obj in (worker, meshprep):
                if obj is not None:
                    try:
                        obj.stop()
                    except Exception:
                        pass

    # ---- feed (reader thread) + poll (broadcaster) --------------------------
    def submit(self, depth, quat, pressure, reflectance=None, confidence=None,
               imu_rate_hz=None, imu_raw=None, quat_offset_us=None,
               t_device_us=None) -> None:
        """Forward the newest frame to the worker (latest-wins drop). No-op when
        inactive or when there is no orientation prior yet (SLAM needs the quat;
        without it the mapper loses tracking immediately -- see the 07-08
        no-stream-9 capture note in docs/…web-phase4…).

        `imu_raw` (the latest stream-11 batch) powers the accelerometer ZUPT
        (BUG-069) when `[slam] zupt_enabled` is set; it is a no-op otherwise, so
        passing it always is harmless. `quat_offset_us` (#181) is the phase lead
        from stream 13 when available. `t_device_us` is the device timestamp.

        Called from the READER thread (BUG-060), so it must never block on
        anything slow: the first frame after arming kicks an async build and is
        itself dropped, and every frame until that build lands is dropped too.
        That costs the map its first ~second of frames, which is the same cost
        the old inline build paid -- but pays it without stalling the reader.

        `imu_rate_hz` (Task 8): the applied IMU/env poll rate concurrent with
        this frame (`web._applied_imu_env_rate_hz`), forwarded unchanged to
        `worker.submit` so `Mapper.set_imu_rate_hz` rescales `baro_tau_frames`
        on the worker thread -- see `SlamWorker.run_once`."""
        if quat is None:
            return
        with self._lock:
            if not self._active:
                return
            worker = self._worker
            if worker is None:
                if not self._building:
                    h, w = np.asarray(depth).shape
                    self._building = True
                    threading.Thread(target=self._build_async,
                                     args=(w, h, self._generation),
                                     daemon=True).start()
                return
        worker.submit(depth, quat, pressure, reflectance=reflectance, confidence=confidence,
                      imu_rate_hz=imu_rate_hz, imu_raw=imu_raw, quat_offset_us=quat_offset_us,
                      t_device_us=t_device_us)

    def poll(self, wall_mode: str) -> tuple[dict | None, bytes | None]:
        """Latest (`slam` message, MESH bytes-or-None). MESH is emitted only when
        the worker published a new mesh (identity check), the byte-rate governor
        allows another one, and MeshPrep has a packet ready; the `slam` message
        ticks every processed frame."""
        with self._lock:
            worker, meshprep, packet_mode = self._worker, self._meshprep, self._packet_mode
        if worker is None or (meshprep is None and not packet_mode):
            return None, None
        # Remote liveness (#224): the service process died (CUDA OOM -- the
        # isolation BUG-053 asked for -- or a crash) or dropped us. Tear the
        # worker down so the next frame rebuilds it; `_ensure_service`
        # restarts the subprocess on that path. One line on the bus, one
        # lost map, the server keeps running.
        if getattr(worker, "backend", "local") == "remote" and not getattr(worker, "alive", True):
            self._bus.publish("[slam] remote service connection lost; "
                              "rebuilding the worker on the next frame")
            with self._lock:
                if self._worker is worker:
                    self._teardown_locked()
            return None, None
        res = worker.latest()
        if res is None:
            return None, None
        # Refresh device/backend from the worker itself, every tick (plan item
        # 2) -- cheap property reads, not an NVML/socket call, and this is
        # what lets a remote worker's device go from "unknown" to "CUDA:0"
        # once its first POSE response arrives (see `_construct`'s comment).
        dev = getattr(worker, "device", None)
        if dev is not None:
            self._device = dev
        self._backend = getattr(worker, "backend", self._backend)
        mesh, trajectory, step = res
        # Byte-rate governor (BUG-060). The map is re-sent WHOLE every update
        # and grows without bound, so at a fixed cadence a big map saturates
        # the link and stalls the broadcaster on socket backpressure. Space
        # publishes by how big the last one actually was: a small map is
        # unaffected (0.27 s at 3.2 MB, below the extraction cadence anyway), a
        # 31 MB map drops to one update per ~2.6 s -- which is fine, because a
        # map that big changes slowly. This also bounds MeshPrep's GIL cost,
        # since prep only runs on a submitted mesh.
        now = time.monotonic()
        mesh_bytes = None
        if packet_mode:
            # The service governs its own prep cadence (same byte-rate rule)
            # and holds at most one mesh in flight; taking the packet returns
            # its credit. The bytes are a memoryview over the receive buffer
            # -- no copy here, and nothing reuses that buffer.
            worker.set_wall_mode(wall_mode)
            got = worker.latest_packet()
            if got is not None:
                mesh_bytes, meta = got
                self._mesh_seq = int(meta.get("mesh_seq", self._mesh_seq + 1))
                self._last_source_verts = int(meta.get("source_vertex_count", 0))
            prep_src = worker
        else:
            if mesh is not None and mesh is not self._last_mesh and now >= self._next_mesh_at:
                self._mesh_seq += 1
                meshprep.submit(mesh, mesh_seq=self._mesh_seq, glow_origin=None,
                                wall_mode=wall_mode)
                self._last_mesh = mesh
            pkt = meshprep.latest()
            if pkt is not None:
                self._last_source_verts = pkt.source_vertex_count
                mesh_bytes = _packed_or_pack(pkt)
                rate = self._mesh_bytes_per_s
                self._next_mesh_at = now + (len(mesh_bytes) / rate if rate > 0 else 0.0)
            prep_src = meshprep
        frames_integrated = max(0, len(trajectory) - worker.tracking_lost_count)
        resources = (self._resource_sampler.latest()
                     if self._resource_sampler is not None else None)
        msg = build_slam_message(
            step, trajectory, frames_integrated=frames_integrated,
            mesh_seq=self._mesh_seq, source_vertex_count=self._last_source_verts,
            device=self._device, backend=self._backend,
            frames_submitted=getattr(worker, "frames_submitted", None),
            frames_processed=getattr(worker, "frames_processed", None),
            frames_overwritten=getattr(worker, "frames_overwritten", None),
            mesh_extract_ms=getattr(worker, "mesh_extract_ms", None),
            mesh_prep_ms=getattr(prep_src, "prep_ms", None),
            mesh_pack_ms=getattr(prep_src, "pack_ms", None),
            mesh_payload_bytes=getattr(prep_src, "payload_bytes", None),
            gpu=_slam_gpu_fields(resources))
        return msg, mesh_bytes

    @property
    def has_map(self) -> bool:
        with self._lock:
            worker = self._worker
        if worker is None:
            return False
        if getattr(worker, "has_mesh", False):      # packet-mode remote (#224)
            return True
        res = worker.latest()
        return bool(res is not None and res[0] is not None)

    # ---- save (inbound thread, via to_thread) -------------------------------
    def save(self, ply_path, tum_path) -> int:
        """Write the full-res map + trajectory. Returns the mesh vertex count;
        raises ValueError on an empty map. Uses the worker's latest published
        mesh (full-res -- MeshPrep decimation is display-only and never touches
        it), so it works identically for the local and remote workers."""
        import open3d as o3d
        from ..slam.metrics import write_tum
        with self._lock:
            worker = self._worker
        if worker is None:
            raise ValueError("SLAM is not running")
        res = worker.latest()
        if res is None:
            raise ValueError("map is empty (no frames integrated yet)")
        mesh, trajectory, _step = res
        if mesh is None and hasattr(worker, "fetch_mesh"):
            # Packet-mode remote (#224): this process never holds a mesh, so
            # ask the service for its newest full-res one over the wire.
            mesh = worker.fetch_mesh()
        if mesh is None:
            raise ValueError("map is empty (no frames integrated yet)")
        legacy = mesh.cpu().to_legacy() if hasattr(mesh, "to_legacy") else mesh
        if len(legacy.vertices) == 0:
            raise ValueError("map is empty (no vertices)")
        Path(ply_path).parent.mkdir(parents=True, exist_ok=True)
        o3d.io.write_triangle_mesh(str(ply_path), legacy)
        # Synthetic monotonic timestamps at the ~28 Hz frame cadence, matching
        # the roomscan-slam CLI's --out-traj.
        ts = [i / 28.0 for i in range(len(trajectory))]
        write_tum(str(tum_path), ts, trajectory)
        return len(legacy.vertices)

    @property
    def service_supervisor(self):
        """The `SlamServiceSupervisor` owning the spawned service subprocess
        (None unless `[slam] backend = "remote"` + `remote_spawn`)."""
        return self._supervisor

    def close(self) -> None:
        with self._lock:
            self._teardown_locked()
            sup, self._supervisor = self._supervisor, None
        if sup is not None:
            sup.stop()


def _last_tum_pose(path: Path) -> np.ndarray | None:
    """Read the final world<-camera pose from a Detailed sidecar trajectory.

    A cached Detailed mesh has no worker to report progress from, but its `.tum`
    sidecar is written atomically with the mesh.  Reusing that final scanner
    pose keeps FPV/Mirror meaningful when reopening a completed build.
    """
    try:
        with Path(path).open("r", encoding="utf-8") as f:
            lines = [line for line in f if line.strip()]
        fields = [float(v) for v in lines[-1].split()]
    except (OSError, IndexError, ValueError):
        return None
    if len(fields) != 8 or not all(math.isfinite(v) for v in fields):
        return None
    _ts, tx, ty, tz, qx, qy, qz, qw = fields
    pose = np.eye(4, dtype=np.float64)
    pose[:3, :3] = quat_to_matrix(qw, qx, qy, qz)
    pose[:3, 3] = (tx, ty, tz)
    return pose


def _stat_sig(path: Path):
    try:
        st = Path(path).stat()
    except OSError:
        return None
    return (st.st_mtime_ns, st.st_size)


class DetailedRunner:
    """Server-owned offline reconstruction job for one immutable capture.

    Unlike ``SlamRunner`` this never receives the broadcaster's latest-wins
    frames: it owns a ``BuildProcess`` (a child process) reading the selected capture,
    processes every frame, and exposes the same MESH presentation path.  The
    job intentionally survives a source/display switch; only shutdown stops it.
    """

    def __init__(self, *, bus: LogBus, results_dir=RESULTS_DIR):
        self._bus, self.results_dir = bus, Path(results_dir)
        self._lock = threading.Lock()
        self._worker = None
        self._meshprep = None
        self._capture = None
        self._cached_mesh = None
        self._cached_pose = None
        self._loading_capture = None
        self._loading_started_at = None
        self._load_error = None
        self._last_mesh = object()
        self._mesh_seq = 0
        # Packed MESH bytes for the current `_mesh_seq`, RETAINED. `MeshPrep.latest()`
        # pops, and a finished Detailed build produces no further packets ever, so
        # without this the mesh is deliverable exactly once -- any client that
        # connects or reloads afterwards gets nothing (#186). Unlike live SLAM,
        # where the next frame's packet re-fills the slot within ~33 ms, there is
        # no next frame here.
        self._mesh_bytes = None
        self._committed = False
        self._started_at = None
        # Wall time the build took, frozen the first time it reports done.
        # `_started_at` alone keeps ticking after completion, so a finished
        # build's "Completed in" grew forever (a 3.5-minute build was reporting
        # 81:01 an hour later).
        self._elapsed_at_done = None
        # #190: the delivered view mesh is simplified and built in a spawned
        # child (slam/viewmesh.py); the full-resolution `.ply` sidecar is only
        # ever READ there. Each record is keyed to a mesh identity so a new
        # build/load invalidates it without `start()` having to know about it.
        self._view_job = None            # (key, ViewMeshJob) while one is in flight
        self._view_error = None          # (key, message)
        self._mesh_view = None           # (packed bytes object, info dict, key)
        self._sidecar_fresh = False      # this build wrote a NEW sidecar
        self.view_vertex_budget = VIEW_VERTEX_BUDGET
        self.view_byte_ceiling = VIEW_BYTE_CEILING
        self._view_job_factory = ViewMeshJob
        self.preset = DetailedSlamPreset.load()

    def start(self, capture, *, force: bool = False) -> dict:
        capture = Path(capture)
        with self._lock:
            if self._loading_capture is not None:
                return {"started": False, "reason": "a saved Detailed mesh is still loading"}
            if self._worker is not None:
                latest = self._worker.latest()
                if latest is None or not latest.done:
                    return {"started": False, "reason": "another Detailed build is running"}
                # A completed job is only presentation state; release its
                # worker so a manual Regenerate can start immediately.
                for obj in (self._worker, self._meshprep):
                    if obj is not None:
                        obj.stop()
                self._worker = self._meshprep = None
            status = sidecar_status(capture, self.results_dir, self.preset)
            if status["current"] and not force:
                return {"started": False, "reason": "current sidecar exists", "status": status}
            kw = self.preset.mapper_kwargs()
            worker = BuildProcess(
                capture, scratch_dir=self.results_dir, mesh_every=self.preset.mesh_every,
                loop_closure=self.preset.loop_closure, **kw)
            worker.start()
            prep = MeshPrep(vertex_budget=150000, fps_budget_ms=8.0,
                            packer=pack_mesh)
            prep.start()
            self._worker, self._meshprep, self._capture = worker, prep, capture
            self._cached_mesh = None
            self._cached_pose = None
            self._loading_capture = None
            self._loading_started_at = None
            self._load_error = None
            self._last_mesh, self._mesh_seq, self._committed = object(), 0, False
            self._mesh_bytes = None
            self._started_at = time.monotonic()
            self._elapsed_at_done = None
        self._bus.publish(f"[detailed] started {capture.name} ({self.preset.fingerprint()})")
        return {"started": True, "capture": capture.name, "phase": "frames",
                "processed": 0, "total": len(worker.timestamps), "fraction": 0.0,
                "done": False, "elapsed_s": 0.0, "eta_s": None,
                "mesh_every": self.preset.mesh_every,
                "estimate": estimate_seconds(
                    len(worker.timestamps), self.preset,
                    cuda=preferred_device().startswith("CUDA"))}

    def begin_load_cached(self, capture) -> bool:
        """Start loading a saved Detailed mesh without blocking the UI loop."""
        capture = Path(capture)
        paths = sidecar_paths(capture, self.results_dir)
        if not paths["ply"].is_file():
            return False
        with self._lock:
            if self._worker is not None or self._loading_capture is not None:
                return False
            old_prep = self._meshprep
            self._meshprep = None
            self._capture = capture
            self._cached_mesh = None
            self._cached_pose = None
            self._last_mesh, self._mesh_seq = object(), 0
            self._mesh_bytes = None
            self._started_at = None
            self._elapsed_at_done = None
            self._loading_capture = capture
            self._loading_started_at = time.monotonic()
            self._load_error = None
        if old_prep is not None:
            old_prep.stop()
        threading.Thread(target=self._load_cached_worker, args=(capture, paths), daemon=True).start()
        return True

    # Kept as a compatibility spelling for callers outside the websocket
    # handler.  Loading is deliberately asynchronous now.
    load_cached = begin_load_cached

    def _load_cached_worker(self, capture: Path, paths: dict) -> None:
        """Locate a saved sidecar off the websocket/event-loop path.

        The mesh itself is NOT read here any more (#190): a 265 MB `.ply` parsed
        into this process was 3.5 M vertices of GIL-holding Open3D work followed
        by a 180 MB packet. `poll()` hands the path to the view-mesh child."""
        try:
            pose = _last_tum_pose(paths["tum"])
            if not paths["ply"].is_file():
                raise FileNotFoundError(paths["ply"].name)
        except Exception as exc:
            with self._lock:
                if self._loading_capture == capture:
                    self._loading_capture = None
                    self._loading_started_at = None
                    self._load_error = f"could not load saved mesh: {exc}"
            self._bus.publish(f"[detailed] failed to load {capture.name}: {exc}")
            return
        with self._lock:
            if self._loading_capture == capture:
                self._cached_mesh = _PlyRef(paths["ply"])
                self._cached_pose = pose
                self._loading_capture = None
                self._loading_started_at = None
                self._load_error = None

    # ---- bounded view mesh, built out of process (#190) ---------------------
    def _offer_view(self, key, ply: Path, wall_mode: str) -> None:
        """Start the child for `ply`; `key` is the mesh identity it answers."""
        self._mesh_seq += 1
        job = self._view_job_factory(
            ply, wall_mode=wall_mode, mesh_seq=self._mesh_seq,
            vertex_budget=self.view_vertex_budget,
            byte_ceiling=self.view_byte_ceiling)
        job.start()
        self._view_job = (key, job)
        self._view_error = None

    def _view_owns(self, mesh) -> bool:
        """True once the child owns `mesh`'s view bytes (in flight, delivered or
        failed), so no in-process packet may overwrite the retained result."""
        for rec in (self._view_job, self._view_error):
            if rec is not None and rec[0] is mesh:
                return True
        mv = self._mesh_view
        return mv is not None and mv[2] is mesh

    def _view_pending(self) -> bool:
        pending = self._view_job
        return pending is not None and pending[0] is self._last_mesh and not pending[1].done

    def _collect_view(self) -> None:
        """Adopt a finished child's bytes, or its failure. Never silent."""
        pending = self._view_job
        if pending is None or not pending[1].done:
            return
        key, job = pending
        self._view_job = None
        if key is not self._last_mesh:
            return                       # superseded by a newer build/load
        if job.data is not None:
            self._retain(job.data)
            self._mesh_view = (job.data, job.info, key)
            info = job.info or {}
            self._bus.publish(
                f"[detailed] view mesh {info.get('view_vertices')}/"
                f"{info.get('source_vertices')} vertices, "
                f"{(info.get('bytes') or 0) / 1e6:.1f} MB in {info.get('total_s')} s "
                "(full-resolution sidecar unchanged)")
        else:
            self._view_error = (key, job.error or "view-mesh build failed")
            self._bus.publish(f"[detailed] {self._view_error[1]}")

    def _annotate_view(self, state: dict) -> dict:
        """Say in the status that the delivered mesh is simplified (`view`), or
        that preparing it failed -- as a `failed` phase the UI already renders
        with its `reason`, rather than a blank viewport."""
        mv = self._mesh_view
        if mv is not None and mv[0] is self._mesh_bytes:
            state["view"] = dict(mv[1])
        err = self._view_error
        if err is not None and err[0] is self._last_mesh:
            state.update({"phase": "failed", "done": True, "reason": err[1],
                          "view_error": err[1]})
        return state

    def status(self) -> dict | None:
        with self._lock:
            worker, capture, started_at = self._worker, self._capture, self._started_at
            elapsed_at_done = self._elapsed_at_done
            loading_capture, loading_started_at, load_error = (
                self._loading_capture, self._loading_started_at, self._load_error)
        if loading_capture is not None:
            elapsed_s = max(0.0, time.monotonic() - loading_started_at) if loading_started_at else 0.0
            return {"type": "detailed", "capture": loading_capture.name,
                    "phase": "loading_cached", "processed": 0, "total": 0,
                    "fraction": 0.0, "done": False, "stats": None,
                    "elapsed_s": round(elapsed_s, 1), "eta_s": None,
                    "mesh_every": self.preset.mesh_every}
        if load_error is not None and capture is not None:
            return {"type": "detailed", "capture": capture.name, "phase": "failed",
                    "processed": 0, "total": 0, "fraction": 0.0, "done": True,
                    "stats": None, "elapsed_s": 0.0, "eta_s": None,
                    "mesh_every": self.preset.mesh_every, "reason": load_error}
        if worker is None or capture is None:
            return None
        progress = worker.latest()
        total = len(worker.timestamps)
        elapsed_s = max(0.0, time.monotonic() - started_at) if started_at is not None else 0.0
        if progress is None:
            return {"type": "detailed", "capture": capture.name, "phase": "frames", "processed": 0,
                    "total": total, "fraction": 0.0, "done": False, "stats": None,
                    "elapsed_s": round(elapsed_s, 1), "eta_s": None,
                    "mesh_every": self.preset.mesh_every}
        pose = None
        trajectory = getattr(progress, "trajectory", ())
        if trajectory:
            latest_pose = np.asarray(trajectory[-1], dtype=np.float64)
            if latest_pose.shape == (4, 4) and np.all(np.isfinite(latest_pose)):
                pose = [round(float(v), 5) for v in latest_pose.reshape(-1)]
        if progress.done:
            # Freeze on the first done report; every later poll reuses it.
            if elapsed_at_done is None:
                with self._lock:
                    if self._elapsed_at_done is None:
                        self._elapsed_at_done = elapsed_s
                    elapsed_at_done = self._elapsed_at_done
            elapsed_s = elapsed_at_done
            # DELIBERATELY not reset here -- only start()/begin_load_cached()/
            # close() clear it, so a completed build's time cannot drift.
        processed = round(progress.fraction * total)
        eta_s = None
        if processed > 0 and not progress.done:
            eta_s = elapsed_s * max(0, total - processed) / processed
        status = {"type": "detailed", "capture": capture.name,
                  "phase": getattr(progress, "phase", "offline_only" if progress.done else "frames"),
                  "processed": processed, "total": total, "fraction": round(progress.fraction, 6),
                  "done": progress.done, "stats": progress.stats,
                  "elapsed_s": round(elapsed_s, 1),
                  "eta_s": 0.0 if progress.done else (round(eta_s, 1) if eta_s is not None else None),
                  "mesh_every": self.preset.mesh_every}
        if pose is not None:
            status["pose"] = pose
        if (progress.stats or {}).get("error"):
            status["reason"] = progress.stats["error"]
        return status

    def _retain(self, mesh_bytes: bytes | None) -> None:
        """Hold the newest packed MESH bytes. `MeshPrep.latest()` pops, so this is
        the runner's only copy; `poll()` re-offers it every tick and the caller
        de-dupes on identity, which is what lets a client that arrives after the
        build finished -- or after a source-generation reset dropped
        `state.latest_mesh` -- still be served (#186)."""
        if mesh_bytes is not None:
            self._mesh_bytes = mesh_bytes

    def _retire(self, worker, progress) -> None:
        """Release a COMPLETED build's worker, handing its mesh to the cached path.

        A finished job is presentation state only. Leaving `_worker` set wedges the
        runner: `poll()` stays in the worker branch (which never resubmits, since
        `progress.mesh is _last_mesh`), and `begin_load_cached()` early-returns on
        `_worker is not None` so the cached path can never take over either (#186).
        `start()` already said as much in a comment, but only ever did the release
        on the next Regenerate."""
        with self._lock:
            if self._worker is not worker:
                return
            pose = None
            trajectory = getattr(progress, "trajectory", ())
            if trajectory:
                latest = np.asarray(trajectory[-1], dtype=np.float64)
                if latest.shape == (4, 4) and np.all(np.isfinite(latest)):
                    pose = latest
            self._worker = None
            self._cached_mesh = progress.mesh
            self._cached_pose = pose
        worker.stop()

    def poll(self, wall_mode: str) -> tuple[dict | None, bytes | None]:
        with self._lock:
            worker, prep, capture, cached_pose, cached_mesh, loading_capture = (
                self._worker, self._meshprep, self._capture, self._cached_pose,
                self._cached_mesh, self._loading_capture)
        if loading_capture is not None:
            return self.status(), None
        if capture is None or (prep is None and not isinstance(cached_mesh, _PlyRef)):
            return self.status(), None
        if worker is None and cached_mesh is not None:
            if isinstance(cached_mesh, _PlyRef) and cached_mesh is not self._last_mesh:
                self._last_mesh = cached_mesh
                self._offer_view(cached_mesh, cached_mesh.path, wall_mode)
            elif cached_mesh is not self._last_mesh:
                self._mesh_seq += 1
                prep.submit(cached_mesh, mesh_seq=self._mesh_seq, glow_origin=None, wall_mode=wall_mode)
                self._last_mesh = cached_mesh
            self._collect_view()
            if prep is not None and not self._view_owns(cached_mesh):
                self._retain(_packed_or_pack(prep.latest()))
            state = {"type": "detailed", "capture": capture.name, "phase": "cached", "done": True,
                     "mesh_seq": self._mesh_seq}
            if self._view_pending():
                # Same banner as a saved-mesh load: the child is reading it.
                state.update({"phase": "loading_cached", "done": False, "processed": 0,
                              "total": 0, "fraction": 0.0, "stats": None,
                              "elapsed_s": 0.0, "eta_s": None,
                              "mesh_every": self.preset.mesh_every})
            if cached_pose is not None:
                state["pose"] = [round(float(v), 5) for v in cached_pose.reshape(-1)]
            return self._annotate_view(state), self._mesh_bytes
        if worker is None:             # a failed build, already released
            return self.status(), self._mesh_bytes
        if isinstance(worker, BuildProcess):
            worker.set_wall_mode(wall_mode)
        progress = worker.latest()
        if progress is None:
            return self.status(), None
        if progress.done and not self._committed:
            ply = sidecar_paths(capture, self.results_dir)["ply"]
            before = _stat_sig(ply)
            try:
                self._commit(capture, worker, progress)
            except Exception as exc:
                # poll() runs inside the broadcaster: raising here would end
                # telemetry for every connected browser, not just this build.
                log.exception("saving the Detailed build of %s failed", capture.name)
                progress.stats = {**(progress.stats or {}),
                                  "error": f"could not save the map: {exc}"}
                progress.phase = "failed"
            self._committed = True
            self._sidecar_fresh = _stat_sig(ply) not in (None, before)
        if isinstance(progress.mesh, PackedMesh) and progress.mesh is not self._last_mesh:
            self._last_mesh = progress.mesh
            self._mesh_seq = progress.mesh.mesh_seq
            self._retain(progress.mesh.data)
        owned = self._view_owns(progress.mesh)
        if (progress.done and self._committed and self._sidecar_fresh
                and progress.mesh is not None and not owned):
            # The finished mesh is the multi-million-vertex one: the child reads
            # the sidecar just written instead of this process preparing it.
            self._last_mesh = progress.mesh
            self._offer_view(progress.mesh, sidecar_paths(capture, self.results_dir)["ply"],
                             wall_mode)
        elif (not owned and progress.mesh is not None
                and not isinstance(progress.mesh, _PlyRef)
                and progress.mesh is not self._last_mesh):
            self._mesh_seq += 1
            prep.submit(progress.mesh, mesh_seq=self._mesh_seq, glow_origin=None, wall_mode=wall_mode)
            self._last_mesh = progress.mesh
        self._collect_view()
        if not self._view_owns(progress.mesh):
            self._retain(_packed_or_pack(prep.latest()))
        state = self.status() or {}
        state.update({"type": "detailed", "mesh_seq": self._mesh_seq})
        self._annotate_view(state)
        if progress.done and progress.phase == "failed":
            # Let go of the build, or it would block opening any saved map.
            with self._lock:
                if self._worker is worker:
                    self._worker, self._load_error = None, state.get("reason", "build failed")
            worker.stop()
            return state, self._mesh_bytes
        # Retire only once the mesh is actually packed, so the completion banner
        # stays up for the whole extract-and-pack tail rather than vanishing the
        # instant the sidecar lands.
        if (self._committed and not self._view_pending()
                and (self._mesh_bytes is not None or self._view_error is not None)):
            self._retire(worker, progress)
        return state, self._mesh_bytes

    def _commit(self, capture: Path, worker, progress) -> None:
        error = (progress.stats or {}).get("error")
        if error:
            # The build stopped early (e.g. the map outgrew the GPU -- see
            # TsdfCapacityError). Writing a sidecar here would mark a partial
            # reconstruction "current", and every later load would show two
            # thirds of a room with nothing saying so.
            self._bus.publish(f"[detailed] build stopped at frame "
                              f"{(progress.stats or {}).get('frames', '?')}; "
                              f"sidecar NOT written: {error}")
            return
        if progress.mesh is None:
            self._bus.publish("[detailed] no mesh; sidecar not written")
            return
        import open3d as o3d
        paths = sidecar_paths(capture, self.results_dir)
        self.results_dir.mkdir(parents=True, exist_ok=True)
        # Keep the final suffix on temporaries: Open3D picks the encoder from
        # the extension and refuses an opaque `.tmp` path.
        ply_tmp = paths["ply"].with_name(paths["ply"].stem + ".tmp.ply")
        tum_tmp = paths["tum"].with_name(paths["tum"].stem + ".tmp.tum")
        if isinstance(progress.mesh, _PlyRef):
            os.replace(progress.mesh.path, ply_tmp)      # the build process already wrote it
            progress.mesh.path = paths["ply"]
        else:
            mesh = progress.mesh.cpu() if hasattr(progress.mesh, "cpu") else progress.mesh
            o3d.t.io.write_triangle_mesh(str(ply_tmp), mesh)
        write_tum(str(tum_tmp), worker.timestamps, progress.trajectory)
        os.replace(ply_tmp, paths["ply"])
        os.replace(tum_tmp, paths["tum"])
        est = estimate_seconds(len(worker.timestamps), self.preset,
                               cuda=preferred_device().startswith("CUDA"))
        manifest = build_manifest(capture, self.preset, stats=progress.stats or {}, estimate=est,
                                  loop_closure=(progress.stats or {}).get("loop_closure"))
        write_manifest_atomic(paths["manifest"], manifest)  # commit marker is deliberately last
        self._bus.publish(f"[detailed] saved {paths['ply'].name}")

    def close(self) -> None:
        with self._lock:
            worker, prep = self._worker, self._meshprep
            self._worker = self._meshprep = None
            self._mesh_bytes = None
            self._cached_mesh = None
            self._cached_pose = None
            self._loading_capture = None
            self._loading_started_at = None
            self._load_error = None
            self._started_at = None
            self._elapsed_at_done = None
        for obj in (worker, prep):
            if obj is not None:
                try:
                    obj.stop()
                except Exception:
                    pass


class SplatRunner:
    """Server-owned offline Gaussian-splat build for one source video.

    Unlike ``DetailedRunner`` (which owns an in-process Open3D worker) this spawns
    the ``roomscan-splat`` CLI as a **subprocess**, exactly as the ``splat_build``
    MCP tool does. That isolation is deliberate: gsplat/COLMAP JIT-compile CUDA
    kernels and a CUDA OOM or mesher fault can crash the *process* uncatchably
    (BUG-053), and the web server must survive it. Progress is read from a
    ``--progress-file`` the child writes atomically; the ``--json`` report is the
    completion marker. Only ONE build runs at a time -- the 8 GB card cannot hold
    two trainings -- and the guard also refuses while the detached CLI build (or any
    other ``roomscan.splat.cli``) holds the GPU.
    """

    # Global-progress emit throttle: the child's progress file updates at the CLI's
    # cadence (~every 200 train steps), so re-broadcasting every 30 Hz tick would be
    # pure spam. Emit on a fraction change or every this-many seconds (to keep
    # elapsed/ETA ticking on the banner).
    _EMIT_MIN_INTERVAL_S = 2.0

    def __init__(self, *, bus: LogBus, results_dir=RESULTS_DIR, captures_dir=CAPTURES_DIR):
        self._bus = bus
        self.results_dir = Path(results_dir)
        self.captures_dir = captures_dir
        self._lock = threading.Lock()
        self._proc = None
        self._thread = None
        self._workdir = None
        self._progress_path = None
        self._report_path = None
        self._video = None
        self._name = None
        self._slug = None
        self._started_at = None          # monotonic
        self._done = False
        self._error = None
        self._report = None
        self._elapsed_at_done = None
        self._done_sent = False
        self._last_emit_t = 0.0
        self._last_emit_frac = -1.0

    @staticmethod
    def _external_build_running() -> bool:
        """True if some OTHER ``roomscan.splat.cli`` process is running (the detached
        Sam Office resume, or a build from another session). Only meaningful when we
        hold no child of our own, so any match is external -- the GPU cross-process
        guard the single-process lock can't see."""
        try:
            r = subprocess.run(["pgrep", "-f", "roomscan.splat.cli"],
                               capture_output=True, text=True, timeout=5)
            return bool(r.stdout.strip())
        except (OSError, subprocess.SubprocessError):
            return False   # no pgrep: fall back to the in-process lock alone

    def _build_cmd(self, video: Path, name: str, params: dict, force: bool) -> list:
        cmd = [sys.executable, "-m", "roomscan.splat.cli",
               "--results-dir", str(self.results_dir),
               "--json", str(self._report_path),
               "--progress-file", str(self._progress_path),
               "build", str(video), "--name", name]
        if force:
            cmd.append("--force")
        for k, v in params.items():
            cmd += [f"--{k.replace('_', '-')}", str(v)]
        return cmd

    def _spawn(self, cmd: list, env: dict):
        """Overridable seam (tests inject a stub). Child stderr is a PIPE the watcher
        MUST drain or a full buffer deadlocks the build."""
        return subprocess.Popen(cmd, cwd=str(REPO_ROOT), env=env,
                                stdout=subprocess.DEVNULL, stderr=subprocess.PIPE, text=True)

    def _cuda_env(self) -> dict:
        env = dict(os.environ)
        cuda_home = env.get("CUDA_HOME") or "/usr/local/cuda"
        if Path(cuda_home).is_dir():
            env["CUDA_HOME"] = cuda_home
            env["PATH"] = os.pathsep.join(
                [str(Path(sys.executable).parent), str(Path(cuda_home) / "bin"),
                 env.get("PATH", "")])
        # Fidelity-preserving VRAM safety: avoids fragmentation OOM at no quality cost.
        env["PYTORCH_CUDA_ALLOC_CONF"] = "expandable_segments:True"
        return env

    def start(self, video: Path, name: str, params: dict, *, force: bool) -> dict:
        video = Path(video)
        with self._lock:
            if self._proc is not None and self._proc.poll() is None:
                return {"started": False, "reason": "a splat build is already running"}
            if self._external_build_running():
                return {"started": False,
                        "reason": "another splat build is running (GPU busy); try again when it finishes"}
            self._workdir = Path(tempfile.mkdtemp(prefix="splatrun-"))
            self._progress_path = self._workdir / "progress.json"
            self._report_path = self._workdir / "report.json"
            self._video, self._name, self._slug = video.name, name, slugify(name)
            self._started_at = time.monotonic()
            self._done = self._done_sent = False
            self._error = self._report = self._elapsed_at_done = None
            self._last_emit_t, self._last_emit_frac = 0.0, -1.0
            cmd = self._build_cmd(video, name, params, force)
            try:
                self._proc = self._spawn(cmd, self._cuda_env())
            except OSError as exc:
                self._done, self._error = True, f"could not launch build: {exc}"
                return {"started": False, "reason": self._error}
            self._thread = threading.Thread(target=self._watch, args=(self._proc,), daemon=True)
            self._thread.start()
        self._bus.publish(f"[splat] build started: {name} <- {video.name}")
        return {"started": True, "type": "splat_build", "video": video.name,
                "name": name, "slug": self._slug, "phase": "frames", "fraction": 0.0,
                "done": False, "elapsed_s": 0.0, "eta_s": None}

    def _watch(self, proc) -> None:
        """Drain child stderr to the log bus, then finalise on exit."""
        try:
            if proc.stderr is not None:
                for line in proc.stderr:
                    line = line.rstrip()
                    if line:
                        self._bus.publish(f"[splat] {line}")
            proc.wait()
        finally:
            report, error = None, None
            try:
                report = json.loads(self._report_path.read_text(encoding="utf-8"))
                if not report.get("ok"):
                    error = report.get("reason") or "build failed"
            except (OSError, json.JSONDecodeError):
                error = (f"build exited {proc.returncode} without a report"
                         if proc.returncode else "build produced no report")
            with self._lock:
                self._report = report
                self._error = error
                self._done = True
                if self._elapsed_at_done is None and self._started_at is not None:
                    self._elapsed_at_done = time.monotonic() - self._started_at
            shutil.rmtree(self._workdir, ignore_errors=True)
            self._bus.publish(f"[splat] build {'failed: ' + error if error else 'done'}")

    def _read_progress(self) -> dict | None:
        try:
            return json.loads(self._progress_path.read_text(encoding="utf-8"))
        except (OSError, json.JSONDecodeError):
            return None   # absent / mid-write -> caller holds last

    def poll(self) -> dict | None:
        """A `splat_build` message when there's something new to say, else None.

        Throttled so a 45-min build doesn't broadcast at 30 Hz: while running, emit
        on a fraction change or every `_EMIT_MIN_INTERVAL_S`; on completion, emit the
        terminal message exactly once."""
        with self._lock:
            if self._proc is None and self._report is None and self._error is None:
                return None
            done, error, report = self._done, self._error, self._report
            video, name, slug = self._video, self._name, self._slug
            started_at, elapsed_done = self._started_at, self._elapsed_at_done
        if done:
            if self._done_sent:
                return None
            self._done_sent = True
            stats = (report or {}).get("stats") if report else None
            msg = {"type": "splat_build", "video": video, "name": name, "slug": slug,
                   "phase": "failed" if error else "done", "fraction": 1.0,
                   "done": True, "elapsed_s": round(elapsed_done or 0.0, 1),
                   "eta_s": 0.0, "stats": stats}
            if error:
                msg["error"] = error
            return msg
        prog = self._read_progress() or {}
        frac = float(prog.get("fraction", 0.0))
        elapsed_s = max(0.0, time.monotonic() - started_at) if started_at else 0.0
        now = time.monotonic()
        if abs(frac - self._last_emit_frac) < 1e-4 and (now - self._last_emit_t) < self._EMIT_MIN_INTERVAL_S:
            return None
        self._last_emit_t, self._last_emit_frac = now, frac
        eta_s = elapsed_s * (1 - frac) / frac if frac > 1e-3 else None
        return {"type": "splat_build", "video": video, "name": name, "slug": slug,
                "phase": prog.get("phase", "frames"), "fraction": round(frac, 4),
                "done": False, "elapsed_s": round(elapsed_s, 1),
                "eta_s": round(eta_s, 1) if eta_s is not None else None}

    def close(self) -> None:
        with self._lock:
            proc, thread, workdir = self._proc, self._thread, self._workdir
        if proc is not None and proc.poll() is None:
            proc.terminate()
            try:
                proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                proc.kill()
        if thread is not None:
            thread.join(timeout=5)
        if workdir is not None:
            shutil.rmtree(workdir, ignore_errors=True)


def _applied_imu_env_rate_hz(state) -> float | None:
    """The IMU/env poll rate actually driving streams 9/10/11 right now, for
    `Mapper.set_imu_rate_hz()` (Task 8) -- never the ToF target FPS.

    Precedence:
      1. Task 7's decoupled rate readback (`ImuEnvRateState.applied_rate_hz`),
         when it reports a real, nonzero, device-confirmed rate.
      2. Coupled mode (rate 0/None) with a genuine LIVE profile target: streams
         9/10/11 arrive once per ToF trigger by definition, so the ToF rate IS
         the IMU/env rate here -- "as before" Task 7. Prefers the measured
         cadence, falling back to the applied target if metrics hasn't ticked
         yet.
      3. No live profile target at all (a replay, or before the device's first
         readback): the ToF rate is not known to describe streams 9/10/11 --
         measure stream 9's OWN capture-timestamp cadence
         (`ImuEnvRateState.measured_quat_hz`) instead of assuming 30 Hz for
         what might be a 90 Hz recording.
      4. `None` when nothing above is known yet.
    """
    rs = getattr(state, "ranging_state", None)
    ie = getattr(state, "imu_env_state", None)
    if ie is not None and ie.applied_rate_hz:
        return float(ie.applied_rate_hz)
    live_profile = rs is not None and rs.initialized and rs.transport != "replay"
    if live_profile:
        if rs.measured_fps:
            return float(rs.measured_fps)
        if rs.applied_fps:
            return float(rs.applied_fps)
    if ie is not None and ie.measured_quat_hz:
        return float(ie.measured_quat_hz)
    return None


def make_slam_feed(state):
    """Reader-thread tap that feeds the SLAM mapper at the STREAM's rate.

    Sub-phase of BUG-060. This used to live in the broadcaster, which made
    reconstruction throughput a function of display health: the broadcaster is
    also the thing that serialises and fans out the mesh, so every event-loop
    stall starved the mapper. Measured on the live rig, Live SLAM ran at
    5.0 fps against a 30.3 Hz stream -- 5 frames in 6 never reached the TSDF,
    silently, which is a reconstruction-quality bug and not only a UI one.

    Everything downstream is already latest-wins (`SlamWorker._in_slot`), so
    feeding faster costs the reader nothing but the submit itself; the mapper
    still processes exactly as many frames as it can."""
    def _feed(header, outputs):
        ui = getattr(state, "ui_state", None)
        slam = getattr(state, "slam_runner", None)
        if slam is None or ui is None or ui.display != "slam":
            return
        depth = outputs.get("depth")
        if depth is None:
            return
        sensor = getattr(state, "sensor_state", None)
        if sensor is None:
            return
        env_fn = getattr(sensor, "latest_env", None)
        env = env_fn() if env_fn is not None else None
        raw_fn = getattr(sensor, "latest_imu_raw", None)
        imu_raw = raw_fn() if raw_fn is not None else None

        # Timestamped quaternion alignment (#155 / #181):
        # Query the orientation at the frame-ready edge when available.
        # Fall back to fused_quat() / latest_quat().
        quat = None
        quat_at_frame = getattr(sensor, "quat_at_frame_ready", None)
        if quat_at_frame is not None:
            quat = quat_at_frame()
        if quat is None:
            fused_fn = getattr(sensor, "fused_quat", None)
            quat = fused_fn() if fused_fn is not None else getattr(sensor, "latest_quat", lambda: None)()

        offset_fn = getattr(sensor, "latest_quat_offset_us", None)
        offset_us = offset_fn() if offset_fn is not None else None

        t_us = getattr(header, "t_us", None)

        slam.submit(depth, quat,
                    env.pressure_pa if env is not None else None,
                    reflectance=outputs.get("reflectance"),
                    confidence=outputs.get("confidence"),
                    imu_rate_hz=_applied_imu_env_rate_hz(state),
                    imu_raw=imu_raw,
                    quat_offset_us=offset_us,
                    t_device_us=t_us)
    return _feed


class _GenerationSlot:
    """Adapts the shared render slot (a `queue.Queue(maxsize=1)`) so every
    entry the reader thread puts is tagged with the generation active when it
    was produced (issue #101 step 1). `_broadcaster` reads the tag back and
    discards anything from a generation the controller has already
    superseded, so a frame the OLD reader queued just before being stopped
    can never be mistaken for the new source's first frame.

    `get_nowait`/`put` are the only two `queue.Queue` methods
    `reader._run_reader` calls, so this is a drop-in substitute -- the
    underlying slot still holds at most one item, same as before."""

    def __init__(self, slot, generation: int):
        self._slot = slot
        self._generation = generation

    def get_nowait(self):
        return self._slot.get_nowait()

    def put(self, item) -> None:
        header, outputs = item
        self._slot.put((self._generation, header, outputs))


class _GenerationSensorState:
    """Generation-guards `SensorState.feed` (issue #101 step 1): a frame from
    an already-superseded reader thread (still draining its socket/file when
    the controller swapped) must not write orientation/env state a NEWER
    reader has already reset via `_begin_new_timeline`. Checks the
    CONTROLLER's LIVE `.generation` on every call, not the generation
    captured at construction, so a swap that lands mid-read takes effect on
    the very next frame rather than only the next reader spawn."""

    def __init__(self, controller: "SessionController", generation: int, state):
        self._controller = controller
        self._generation = generation
        self._state = state

    def feed(self, frame) -> None:
        if self._controller.generation == self._generation:
            self._state.feed(frame)


class _GenerationMetrics:
    """Same generation guard as `_GenerationSensorState`, for the two
    `MetricsRegistry` calls `reader._run_reader` makes directly from the
    reader thread (`record`/`tick_transform`) -- issue #101 step 1."""

    def __init__(self, controller: "SessionController", generation: int, metrics):
        self._controller = controller
        self._generation = generation
        self._metrics = metrics

    def record(self, header, nbytes, now) -> None:
        if self._controller.generation == self._generation:
            self._metrics.record(header, nbytes, now)

    def tick_transform(self, now) -> None:
        if self._controller.generation == self._generation:
            self._metrics.tick_transform(now)


class _GenerationOnFrame:
    """Generation-guards the `on_frame` tap (`make_slam_feed`, SLAM
    submission) -- issue #101 step 1: an obsolete reader must not submit
    frames to a mapper that has already been reset for the new source."""

    def __init__(self, controller: "SessionController", generation: int, on_frame):
        self._controller = controller
        self._generation = generation
        self._on_frame = on_frame

    def __call__(self, header, outputs) -> None:
        if self._controller.generation == self._generation:
            self._on_frame(header, outputs)


class SessionController:
    """Owns the reader-thread lifecycle so the source can be swapped live<->replay
    at runtime without disturbing the single broadcaster or the shared `slot`
    (§2). One reader thread runs at a time; swaps stop it, retarget, and respawn
    under a lock. The broadcaster reads `.mode`/`.index` for the `session`
    message; everything mutating runs off the event loop via `asyncio.to_thread`.
    """

    def __init__(self, *, live_source, live_label, stage, stats, slot, fault, bus,
                 client, recorder, pacer, sensor_state, metrics,
                 captures_dir=CAPTURES_DIR, results_dir=RESULTS_DIR,
                 initial_replay_path=None, initial_speed_fps=_SPEED_BASE_FPS,
                 on_frame=None, on_discontinuity=None):
        self._live_underlying = live_source
        self._live_proxy = _NoCloseSource(live_source) if live_source is not None else None
        self.live_label = live_label
        self.has_live = live_source is not None
        self.stage = stage
        self.stats = stats
        self.slot = slot
        self.fault = fault
        self.bus = bus
        self.client = client
        self.recorder = recorder
        self.pacer = pacer
        self.sensor_state = sensor_state
        self.metrics = metrics
        self.captures_dir = str(captures_dir)
        # Per-frame tap handed to the reader body, so a consumer that must run
        # at stream rate (the SLAM mapper) is not paced by the broadcaster.
        # Survives every source swap because `_run` reads it on each respawn.
        self.on_frame = on_frame
        # Called by `_begin_new_timeline` on every operation that starts a NEW
        # replay timeline, in the window where no reader is running. Wired to
        # `make_slam_discontinuity` in `create_app`; None in tests that do not
        # care about SLAM. See `_begin_new_timeline` for why the window matters.
        self.on_discontinuity = on_discontinuity
        # Where reconstruction sidecars live, so rename/delete can carry them
        # with the capture. Keyword-defaulted: every existing caller is unchanged.
        self.results_dir = str(results_dir)

        self._lock = threading.Lock()
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._started = False
        # Source generation (issue #101 step 1): bumped on every live/replay
        # source switch (`switch_to_live`/`switch_to_replay` -- NOT `seek`/
        # `restart`, which stay on the same capture). Read by `_broadcaster`
        # (`stream_generation` on the `state` echo, and to discard render-slot
        # entries tagged with an old value) and captured into a
        # `_GenerationSlot`/`_GenerationSensorState`/`_GenerationMetrics`/
        # `_GenerationOnFrame` each time `_run` (re)spawns a reader, so a
        # callback from a reader the controller has already superseded is
        # discarded rather than corrupting the new source's state.
        self.generation = 0
        self._record_started: HostMono = HostMono(0.0)
        self._last_recorded_name = None
        # Whether the CURRENT take was started automatically on entering Live
        # SLAM (owner ask, 2026-07-31). It exists so leaving Live SLAM stops
        # only what Live SLAM started: a recording the operator pressed Record
        # for is theirs, and a display switch must never end it.
        self._auto_recording = False
        self._seek_prefix = b""
        self._seek_offset = 0
        self.loop = False

        if initial_replay_path is not None:
            self.mode = "replay"
            self.replay_path = str(initial_replay_path)
            self.index = build_capture_index(self.replay_path)
            self.speed_fps = float(initial_speed_fps)
        else:
            self.mode = "live"
            self.replay_path = None
            self.index = None
            # Preserve the default 1× selection for the first later View swap;
            # live streaming itself always uses a zero-interval pacer.
            self.speed_fps = float(initial_speed_fps)

    # ---- lifecycle ----

    @property
    def source_label(self) -> str:
        if self.mode == "replay" and self.replay_path:
            return f"Replay · {os.path.basename(self.replay_path)}"
        return self.live_label

    def start(self) -> None:
        self._started = True
        self.pacer.interval = speed_to_interval(self.speed_fps) if self.mode == "replay" else 0.0
        self._spawn()

    def _spawn(self) -> None:
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def _open_source(self):
        if self.mode == "live":
            return self._live_proxy
        if self._seek_prefix:
            return _PrefixSource(self._seek_prefix,
                                 FileSource(self.replay_path, start=self._seek_offset))
        return FileSource(self.replay_path, start=self._seek_offset)

    def _run(self) -> None:
        """Reader loop: (re)build decoder+source, run the shared reader body, then
        loop on natural replay EOF or exit on manual stop (§2)."""
        while True:
            decoder = StreamDecoder()
            source = self._open_source()
            client = self.client if self.mode == "live" else None
            # Capture THIS spawn's generation and wrap every per-frame sink so
            # a callback landing after a later swap is discarded rather than
            # writing state / submitting frames / queuing a render item under
            # a generation the controller has already moved past (issue #101
            # step 1). Replay looping (below) respawns without bumping
            # `generation` -- deliberately: a loop wrap is a timeline
            # discontinuity (`_begin_new_timeline`), not a source switch.
            generation = self.generation
            slot = _GenerationSlot(self.slot, generation)
            state = (_GenerationSensorState(self, generation, self.sensor_state)
                     if self.sensor_state is not None else None)
            metrics = (_GenerationMetrics(self, generation, self.metrics)
                      if self.metrics is not None else None)
            on_frame = (_GenerationOnFrame(self, generation, self.on_frame)
                       if self.on_frame is not None else None)
            _run_reader(
                source, decoder, self.stage, self.stats, slot, self.fault,
                self.bus, client, self.recorder, self.pacer, self._stop.is_set,
                state=state, metrics=metrics, on_frame=on_frame)
            if self._stop.is_set():
                return                                    # manual stop / swap
            if self.mode == "replay" and self.loop:
                self._seek_prefix = b""
                self._seek_offset = 0
                # EOF -> frame 0 is as much a jump as a manual seek: without
                # this, the second pass integrates frame 0 on top of the first
                # pass's final pose and the map grows a duplicate room every
                # lap. Safe on THIS thread: `_begin_new_timeline` takes no lock
                # of its own, so it cannot deadlock against a concurrent swap
                # that is joining us. It does block while the SLAM worker tears
                # down -- but only ever on a replay wrap, where the source is a
                # file and there is no socket to overflow (unlike the reader
                # stall BUG-060 was about).
                self._begin_new_timeline()
                self.bus.publish("replay looping")
                continue
            if self.mode == "replay":
                self.bus.publish("replay finished")
            return                                        # park at EOF

    def _stop_reader(self) -> None:
        self._stop.set()
        self.pacer.paused.clear()                         # unblock a paused reader
        t = self._thread
        if t is not None:
            t.join(timeout=2.0)
        self._thread = None

    def _drain_slot(self) -> None:
        """Discard whatever the just-stopped reader last queued (issue #101
        step 2: "cached frames ... can survive a live -> capture transition").
        Belt-and-suspenders alongside the generation tag every render-slot
        entry now carries (`_GenerationSlot`) -- `_broadcaster` would already
        ignore a stale-generation item, but there is no reason to leave one
        sitting there for it to have to."""
        try:
            self.slot.get_nowait()
        except queue.Empty:
            pass

    # ---- timeline discontinuity (BUG-091 / issue #102) ----

    def _begin_new_timeline(self) -> None:
        """Declare that the frames about to be read are NOT a continuation of the
        ones just read, and drop every piece of state carried over from them.

        Load capture, Go Live, seek, restart and replay loop-wraparound all do
        this; pause / resume / speed / loop-toggle deliberately do not -- they
        leave the read position alone, so the current map is still valid.

        Callers must invoke this **after `_stop_reader()` and before
        `_spawn()`**. That window is the whole point: with no reader running,
        nothing can feed the old map between the reset and the new reader's
        first frame. Reset *after* the spawn and the new reader races the reset,
        integrating post-seek frames into the pre-seek map -- which is the
        non-determinism this fixes.

        Takes no lock of its own, so it is also safe to call from the reader
        thread at loop wraparound (where `_lock` may be held by a concurrent
        swap that is joining this very thread)."""
        # Order matters only in that the sensor reset is what SLAM would read;
        # both must land before any new frame arrives, and none can here.
        self.sensor_state.reset_source()
        cb = self.on_discontinuity
        if cb is not None:
            try:
                cb()
            except Exception:
                # A SLAM teardown failure must not strand the session with no
                # reader running -- the caller still has to `_spawn()`.
                log.exception("on_discontinuity hook failed")

    # ---- swaps (run under _lock, off the event loop) ----

    def switch_to_replay(self, path) -> None:
        with self._lock:
            self._stop_reader()
            if self.recorder.active:
                self.recorder.stop()                      # never record a replay
            self._auto_recording = False
            # Drops the stale stream-11 gravity batch (owner ask, 2026-07-28
            # "World" orientation mode: a capture with no stream 11 must fall
            # back to the quat-derived vector, not inherit the old source's
            # real one) along with the rest of the old timeline's sensor state.
            self._begin_new_timeline()
            self.stats.new_stream()   # per-source seq numbering; see Stats.new_stream
            self.mode = "replay"
            self.replay_path = str(path)
            self.index = build_capture_index(self.replay_path)
            self._seek_prefix = b""
            self._seek_offset = 0
            self.pacer.interval = speed_to_interval(self.speed_fps)
            self.pacer.paused.clear()
            # issue #101 step 1: a genuine source switch, not a same-capture
            # seek -- bump the generation so `_broadcaster` discards anything
            # still tagged with the reader we just stopped, and drop whatever
            # that reader last queued so a stale frame is never the first
            # thing the new generation's consumers see.
            self.generation += 1
            self._drain_slot()
            if self._started:
                self._spawn()
            self.bus.publish(f"loaded capture {os.path.basename(self.replay_path)}")

    def switch_to_live(self) -> None:
        with self._lock:
            if not self.has_live:
                self.bus.publish("go live -> no device source available")
                return
            self._stop_reader()
            try:                                          # drop stale serial RX bytes
                ser = getattr(self._live_underlying, "_ser", None)
                if ser is not None:
                    ser.reset_input_buffer()
            except Exception:
                pass
            self._begin_new_timeline()                     # see switch_to_replay's comment
            self.stats.new_stream()   # per-source seq numbering; see Stats.new_stream
            self.mode = "live"
            self.replay_path = None
            self.index = None
            self._seek_prefix = b""
            self._seek_offset = 0
            self.pacer.interval = 0.0
            self.pacer.paused.clear()
            self.generation += 1        # see switch_to_replay's comment
            self._drain_slot()
            if self._started:
                self._spawn()
            self.bus.publish("switched to live device")

    def seek(self, frac: float) -> None:
        """Jump to a fraction of the capture. A seek is a timeline discontinuity
        (BUG-091): the frames on the far side of it are not a continuation of
        the ones already integrated, so the ephemeral map and the sensor state
        both restart here."""
        with self._lock:
            if self.mode != "replay" or not self.index or self.index["n_frames"] == 0:
                return
            self._stop_reader()
            self._begin_new_timeline()
            n = self.index["n_frames"]
            i = max(0, min(n - 1, int(round(frac * (n - 1)))))
            off = self.index["offsets"][i]
            prefix = b""
            spans = [s for s in self.index["calib_spans"] if s[0] <= off]
            if spans:
                # Read only the governing CALIB span bytes (not the whole file):
                # a long recording can be hundreds of MB, and we just need the
                # ~2 KB calib blob to seed the transform stage.
                with open(self.replay_path, "rb") as f:
                    parts = []
                    for (s, e) in spans:
                        f.seek(s)
                        parts.append(f.read(e - s))
                prefix = b"".join(parts)
            self._seek_offset = off
            self._seek_prefix = prefix
            self.pacer.paused.clear()
            self._drain_slot()
            if self._started:
                self._spawn()

    def restart(self) -> None:
        """Rewind to frame 0 -- a seek to 0.0 by another name, and the same
        discontinuity."""
        with self._lock:
            if self.mode != "replay":
                return
            self._stop_reader()
            self._begin_new_timeline()
            self._seek_prefix = b""
            self._seek_offset = 0
            self.pacer.paused.clear()
            self._drain_slot()
            if self._started:
                self._spawn()

    # ---- lightweight transport (no reader restart) ----

    def pause(self) -> None:
        self.pacer.paused.set()

    def resume(self) -> None:
        self.pacer.paused.clear()

    def set_speed(self, fps: float) -> None:
        self.speed_fps = float(fps)
        self.pacer.interval = speed_to_interval(self.speed_fps)

    def set_loop(self, on: bool) -> None:
        self.loop = bool(on)

    # ---- recording ----

    def start_record(self) -> None:
        if self.mode != "live":
            self.bus.publish("record -> not available in replay")
            return
        Path(self.captures_dir).mkdir(parents=True, exist_ok=True)
        path = str(Path(self.captures_dir) / f"web_{time.strftime('%Y%m%d_%H%M%S')}.bin")
        self.recorder.start(path)
        self._record_started = now_mono()
        self._last_recorded_name = None    # clear the previous take's "just finished" name
        self._auto_recording = False       # manual unless start_auto_record says otherwise
        self.bus.publish(f"recording -> {path}")

    def stop_record(self) -> None:
        if not self.recorder.active:
            return
        path = self.recorder.path
        self.recorder.stop()
        self._auto_recording = False
        self._last_recorded_name = os.path.basename(path) if path else None
        self.bus.publish(f"recording stopped -> {path}")

    # ---- auto-record (Live SLAM, owner ask 2026-07-31) ----------------------
    #
    # A live scan is unrepeatable -- the same reason BUG-043 kept Live SLAM's
    # one-shot Save. Recording it makes it replayable and
    # Detailed-reconstructable afterwards, so entering Live SLAM starts a take
    # and leaving it stops one. Both are no-ops (never errors) when there is no
    # live source or a take is already running for another reason.

    def start_auto_record(self) -> bool:
        """Start a take on behalf of Live SLAM. Returns True only if THIS call
        started it. A no-op in replay, with no live device, or while any
        recording is already running -- including a manual one, which must keep
        its manual ownership."""
        if self.mode != "live" or not self.has_live or self.recorder.active:
            return False
        self.start_record()
        if not self.recorder.active:
            return False               # start_record refused (e.g. unwritable dir)
        self._auto_recording = True
        return True

    def stop_auto_record(self) -> bool:
        """Stop the take only if it was auto-started. Returns True if it did."""
        if not self._auto_recording:
            return False
        if not self.recorder.active:
            self._auto_recording = False
            return False
        self.stop_record()              # clears _auto_recording
        return True

    def rename_last_recording(self, new_name: str) -> str | None:
        """Rename the just-finished recording (the Web UI's post-stop naming
        modal) to `new_name` under `captures_dir`. Returns the resolved
        basename on success, None if there is nothing to rename or the target
        name is invalid/already taken."""
        old_name = self._last_recorded_name
        if not old_name:
            return None
        new_base = sanitize_new_capture_name(new_name, self.captures_dir)
        if new_base is None:
            return None
        old_path = Path(self.captures_dir) / old_name
        new_path = Path(self.captures_dir) / new_base
        if not old_path.is_file() or new_path.exists():
            return None
        old_path.rename(new_path)
        _forget_capture_caches(old_path)
        _move_sidecars_and_thumbs(old_path, new_path, self.results_dir)
        self._last_recorded_name = new_base
        return new_base

    # ---- rename / delete ANY capture (§12, the View-page file browser) ------

    def rename_capture(self, old_name, new_name) -> str | None:
        """Rename an arbitrary capture in the library. Returns the new basename,
        or None if it was refused.

        Distinct from `rename_last_recording`, which addresses "the take that
        just stopped" and is what the post-recording modal uses. Refusals:

          * the source doesn't resolve (traversal / separators / not a `.bin` /
            missing) or the target is invalid or already taken;
          * the source is the **active recording target** -- `Recorder` holds an
            open write handle and `_last_recorded_name` would go stale. Renaming
            it is the one case that is genuinely wrong rather than merely
            awkward, so it is refused rather than silently no-op'd (the caller
            publishes which file and why).

        The currently-**replaying** capture is HANDLED, not refused: POSIX
        `rename(2)` keeps `FileSource`'s already-open fd valid, so the replay
        does not even hiccup -- we rename under the lock and then repoint
        `self.replay_path` so the session label and any later seek are correct.
        On Windows that `rename` raises `OSError` (the open handle blocks it);
        we catch it and report the refusal rather than crashing the handler.
        """
        src = sanitize_capture_name(old_name, self.captures_dir)
        if src is None:
            return None
        if self.recorder.active and self.recorder.path and \
                Path(self.recorder.path).resolve() == src.resolve():
            return None                              # active write handle
        new_base = sanitize_new_capture_name(new_name, self.captures_dir)
        if new_base is None:
            return None
        dst = Path(self.captures_dir) / new_base
        with self._lock:
            try:
                os.replace(src, dst)
            except OSError:
                return None                          # Windows: open replay handle
            if self.replay_path and Path(self.replay_path).resolve() == src.resolve():
                self.replay_path = str(dst)
            if self._last_recorded_name == src.name:
                self._last_recorded_name = new_base
        _forget_capture_caches(src)
        _move_sidecars_and_thumbs(src, dst, self.results_dir)
        self.bus.publish(f"renamed {src.name} -> {new_base}")
        return new_base

    def delete_capture(self, name, *, sidecars: bool = True) -> dict | None:
        """Unlink one capture (and, by default, its sidecar + thumbnail).

        Returns ``{name, bytes, sidecars: [...]}`` or None when the name does not
        resolve. **Refusing** the actively-recording or currently-replaying file
        is the CALLER's job (`_handle_inbound`), because the fix for a replaying
        file is to switch the source away first -- which needs the event loop.
        """
        src = sanitize_capture_name(name, self.captures_dir)
        if src is None:
            return None
        try:
            size = src.stat().st_size
        except OSError:
            size = 0
        removed: list[str] = []
        freed = 0
        if sidecars:
            removed, freed = detailed_delete_sidecar(src, self.results_dir)
            _remove_thumbs(src)
        try:
            src.unlink()
        except OSError:
            return None
        _forget_capture_caches(src)
        if self._last_recorded_name == src.name:
            self._last_recorded_name = None
        self.bus.publish(f"deleted {src.name}")
        return {"name": src.name, "bytes": size + freed, "sidecars": removed}

    def close(self) -> None:
        self._started = False
        self._stop_reader()
        try:
            self.recorder.close()
        except Exception:
            pass
        if self._live_underlying is not None:
            try:
                self._live_underlying.close()
            except Exception:
                pass

    # ---- session snapshot ----

    def session_message(self, position, now=None) -> dict:
        """`now` is accepted for callers' convenience and DELIBERATELY unused for
        the recording clock -- see BUG-050. Every caller passed `time.time()`,
        but `_record_started` is a `time.monotonic()` stamp, so subtracting them
        yielded the Unix epoch (a 90 s take reported elapsed_s = 1784067285.5).
        The two clocks share no origin; read the recording elapsed off the same
        clock that started it."""
        rec_active = self.recorder.active
        rec_path = self.recorder.path
        rec_bytes = 0
        rec_elapsed = 0.0
        if rec_active:
            rec_elapsed = max(0.0, mono_elapsed_s(now_mono(), self._record_started))
            try:
                rec_bytes = os.path.getsize(rec_path) if rec_path else 0
            except OSError:
                rec_bytes = 0
        is_replay = self.mode == "replay"
        total = self.index["n_frames"] if (is_replay and self.index) else 0
        times = self.index.get("timestamps_us", []) if self.index else []
        timestamped = (len(times) >= 2 and times[-1] > times[0] and
                       all(b >= a for a, b in zip(times, times[1:])))
        duration_s = ((times[-1] - times[0]) / 1e6 if timestamped else total / 30.0) if is_replay else None
        elapsed_s = (None if position is None else round(float(position) * (duration_s or 0.0), 3))
        return build_session_message(
            self.mode, self.source_label, self.has_live,
            rec_active=rec_active, rec_path=rec_path,
            rec_elapsed_s=round(rec_elapsed, 1), rec_bytes=rec_bytes,
            rec_last_name=self._last_recorded_name,
            is_replay=is_replay,
            capture_name=(os.path.basename(self.replay_path) if self.replay_path else None),
            paused=self.pacer.paused.is_set(), speed_fps=self.speed_fps, loop=self.loop,
            position=position, total_frames=total, elapsed_s=elapsed_s,
            duration_s=duration_s, timestamped=timestamped)


def _replay_position(ctrl: SessionController, last_item) -> float | None:
    """Current replay progress from TIM2 header time, then sequence fallback."""
    if ctrl is None or ctrl.mode != "replay" or not ctrl.index or last_item is None:
        return None
    times = ctrl.index.get("timestamps_us", [])
    if len(times) >= 2 and times[-1] > times[0] and all(b >= a for a, b in zip(times, times[1:])):
        return max(0.0, min(1.0, (last_item[0].t_us - times[0]) / (times[-1] - times[0])))
    seqs = ctrl.index["seqs"]
    if not seqs:
        return None
    lo, hi = seqs[0], seqs[-1]
    if hi <= lo:
        return 0.0
    seq = last_item[0].seq
    return max(0.0, min(1.0, (seq - lo) / (hi - lo)))



def transport_counters(state) -> dict | None:
    """UDP fragment-level health, or None when the source isn't UDP.

    `gaps` says a frame went missing; these say *why*, which the seq counter
    structurally cannot. `reordered` is the one that used to be indistinguishable
    from loss -- before BUG-042 a reordered datagram destroyed its frame, so it
    showed up as a gap and looked exactly like a dropped packet. Splitting them
    is what makes "did the pacer help?" answerable: pacing changes loss, not
    reordering.

    Reported here rather than on a HUD row because it is a diagnostic surface
    (rig_status / MCP), and the left dock is already at its height budget.

    Task 6 step 5 (2026-08-03) adds `link_bytes_per_s` (`UdpSource`'s own
    rolling-window total, EVERY reassembled frame's wire bytes -- DATA+EVENT+ACK
    -- unlike `metrics.link_bytes_per_s`, which sums only per-stream DATA meters)
    and the firmware's own TX-pacer queue telemetry (EVENT 7 `TX_QUEUE_STATS`,
    `UdpSource._maybe_capture_firmware_stats`): queue high-water, pending
    fragments, cumulative enqueue drops / stack stalls / emitted bytes, and which
    transport the firmware itself is actively sending DATA on. All of these are
    `None` -- "when available", never a fabricated 0 -- until the first
    TX_QUEUE_STATS event has actually arrived (older firmware, or a capture
    predating this feature, never sends one). `fw_stats_age_s` is how stale that
    last sample is, so a UI showing it can tell "healthy" from "the firmware
    stopped talking" instead of silently repeating a frozen number.
    """
    controller = getattr(state, "controller", None)
    src = getattr(controller, "_live_underlying", None) if controller else None
    if not isinstance(src, UdpSource):
        return None
    fw_stats_age_s = (time.time() - src.fw_stats_updated_at
                      if src.fw_stats_updated_at is not None else None)
    return {
        "frames_incomplete": src.frames_incomplete,
        "frags_lost": src.frags_lost,
        "frags_reordered": src.frags_reordered,
        "frags_duplicate": src.frags_duplicate,
        "frags_invalid": src.frags_invalid,
        "link_bytes_per_s": src.link_bytes_per_s,
        "fw_tx_queue_high_water": src.fw_tx_queue_high_water,
        "fw_tx_pending_fragments": src.fw_tx_pending_fragments,
        "fw_tx_enqueue_drops": src.fw_tx_enqueue_drops,
        "fw_tx_stack_stalls": src.fw_tx_stack_stalls,
        "fw_tx_emitted_bytes": src.fw_tx_emitted_bytes,
        "fw_active_transport": src.fw_active_transport,
        "fw_stats_age_s": fw_stats_age_s,
    }


# --- sensor auto-idle (SET_STANDBY, laser-wear reduction) -------------------
#
# The device streams continuously once a host attaches, firing the VCSEL every
# frame even when nobody is looking. To spare the laser, the server idles it
# whenever the ACTIVE viewer count hits zero and wakes it the instant one
# reappears. The idle is DEBOUNCED (sensor_idle_delay_s) so a tab reload doesn't
# thrash the sensor FSM. It acts only on a live device we're actually streaming
# from -- not during a replay excursion, where the command-ACK path is the
# capture file, not the device (so a standby command would never be
# acknowledged). The device only ever idles when commanded, so a headless
# capture.py session (no web server) keeps streaming exactly as before.
#
# "Active" deliberately means more than "a socket is open": a `/ws` connection
# that never engages (an agent's one-shot probe, a tab left open unattended)
# used to keep `state.clients` non-empty forever, so the sensor never idled --
# the actual reported problem this section fixes. A client counts as active
# only while it has sent something recently (Phase C's `idle_state` heartbeat,
# or literally any other inbound message refreshes it -- see `_handle_inbound`),
# tracked per `client_id` (query param on `/ws`/`/ws-mesh`, `_resolve_client_id`)
# so both sockets of one tab share one activity clock. A brand-new connection is
# active for one full `sensor_idle_activity_timeout_s` window by construction
# (nothing needs a separate grace constant). A `/ws-thin` connection (#194) is a
# live viewer exactly like a `/ws` tab -- it self-touches every render tick
# rather than waiting on an inbound message, since a v1 thin client never sends
# one after its initial hello (see `websocket_thin_endpoint`/
# `_thin_render_loop`). A live recording always counts as active regardless of
# viewer engagement -- a take must never be interrupted mid-scan (same
# reasoning as Live SLAM's auto-record, see `_start_slam_auto_record`).


def _resolve_client_id(websocket: WebSocket) -> str:
    """The `client_id` query param correlates a tab's `/ws` and `/ws-mesh`
    sockets under one activity clock (Phase A.5). A connection without one --
    a raw MCP probe, an old cached client -- still gets tracked, just under its
    own unshared identity, so it ages out on its own exactly like today's
    per-socket behavior."""
    params = getattr(websocket, "query_params", None)
    cid = params.get("client_id") if params is not None else None
    return cid if cid else f"anon-{id(websocket)}"


def _touch_client_active(state, client_id: str) -> None:
    if not hasattr(state, "client_active"):
        state.client_active = {}
    state.client_active[client_id] = time.monotonic()


def _mark_client_inactive(state, client_id: str) -> None:
    """Force-stale: an explicit park (`idle_state: active=false`) must act
    immediately, not wait out the activity timeout."""
    if not hasattr(state, "client_active"):
        state.client_active = {}
    state.client_active[client_id] = 0.0


def _client_is_active(state, client_id: str, now: float | None = None) -> bool:
    if now is None:
        now = time.monotonic()
    timeout = float(getattr(state, "activity_timeout_s", 60.0) or 60.0)
    ts = getattr(state, "client_active", {}).get(client_id, now)
    return now - ts < timeout


def _active_viewer_count(state) -> int:
    """Number of `/ws` + `/ws-thin` connections that count as an
    actively-engaged viewer for auto-idle purposes -- see the module comment
    above for why this is not simply `len(state.clients)`. A connection with
    no resolved `client_id` (mid-handshake in the real endpoint, or a
    hand-built test `state.clients` entry that never goes through it) counts
    as active by default -- the same fail-open rule `_engaged_clients` uses --
    so only a connection that has actually been tracked and gone stale is
    excluded. A `/ws-thin` client is a viewer too (a CrowPanel or other
    thin-client screen someone is looking at) -- its render loop touches its
    own activity every tick, so a connected thin client never goes stale on
    its own; see `websocket_thin_endpoint`/`_thin_render_loop`."""
    ctrl = getattr(state, "controller", None)
    if ctrl is not None and getattr(getattr(ctrl, "recorder", None), "active", False):
        return 1
    now = time.monotonic()
    ids = getattr(state, "ws_client_id", {})
    count = 0
    for ws in itertools.chain(state.clients, _thin_clients(state)):
        cid = ids.get(ws)
        if cid is None or _client_is_active(state, cid, now):
            count += 1
    return count


def _engaged_clients(state, now: float | None = None) -> set:
    """The subset of `state.clients` that isn't parked (Phase A.5) -- what the
    broadcaster should actually spend `send_bytes` calls on for the heavy
    binary payloads (POINT_CLOUD/IR_IMAGE). A client with no resolved
    `client_id` yet (mid-connect) is treated as engaged so the very first
    frame after a handshake isn't dropped."""
    if now is None:
        now = time.monotonic()
    ids = getattr(state, "ws_client_id", {})
    return {ws for ws in state.clients
            if ws not in ids or _client_is_active(state, ids[ws], now)}


def _auto_idle_active(state) -> bool:
    """True iff auto-idle should act now: enabled, a live device exists, and the
    controller is streaming from it (mode == "live", not a replay excursion)."""
    ui = getattr(state, "ui_state", None)
    if ui is None or not getattr(ui, "idle_enabled", False):
        return False
    ctrl = getattr(state, "controller", None)
    return ctrl is not None and ctrl.has_live and ctrl.mode == "live"


def _cancel_idle_timer(state) -> None:
    timer = getattr(state, "idle_timer", None)
    if timer is not None:
        timer.cancel()
        state.idle_timer = None


def _dispatch_standby(state, level: int, label: str) -> None:
    """Fire-and-forget a SET_STANDBY at `level` via the shared dispatcher (which
    spawns its own worker thread, so this never blocks the event loop). The
    result/ACK lands on the LogBus like any other command."""
    dispatcher = getattr(state, "dispatcher", None)
    if dispatcher is None:
        return
    state.command_labels.add(label)
    dispatcher.dispatch(int(CommandCode.SET_STANDBY), int(level), label)


async def _viewer_arrived(state) -> None:
    """A tab connected. Cancel any pending idle and, if we had idled the sensor,
    wake it back to streaming. Safe to call on every connect: a no-op unless the
    sensor was actually idled."""
    if not hasattr(state, "sensor_idled"):
        return  # partially-built app.state (unit tests) -- nothing to manage
    _cancel_idle_timer(state)
    if state.sensor_idled:
        _dispatch_standby(state, int(StandbyLevel.ACTIVE), "auto-wake")
        state.sensor_idled = False


async def _viewer_left(state) -> None:
    """A tab disconnected, went idle, or a reconcile tick found nobody
    actively watching. If no ACTIVE viewer remains, arm the debounced idle
    timer; when it fires (and one still hasn't shown up), idle the sensor."""
    if not hasattr(state, "sensor_idled"):
        return
    if _active_viewer_count(state) > 0:     # someone is still actively watching
        return
    _cancel_idle_timer(state)
    if not _auto_idle_active(state):
        return

    def _fire() -> None:
        state.idle_timer = None
        # Re-check under the event loop at fire time: a viewer may have
        # reappeared during the debounce, or the source swapped to replay.
        if _active_viewer_count(state) > 0 or not _auto_idle_active(state):
            return
        level = idle_standby_level(state.ui_state.idle_level)
        _dispatch_standby(state, level, f"auto-idle ({state.ui_state.idle_level})")
        state.sensor_idled = True

    loop = asyncio.get_event_loop()
    state.idle_timer = loop.call_later(float(getattr(state, "idle_delay_s", 5.0)), _fire)


async def _reconcile_idle_once(state) -> None:
    """Recurring safety net alongside the event-driven `_viewer_arrived`/
    `_viewer_left` calls: ages out a client that went silent without ever
    cleanly disconnecting -- the reported failure mode (an agent/probe
    connection left open indefinitely) never trips a connect/disconnect event
    at all, so nothing else would re-evaluate it. Guarded against redundant
    re-dispatch: only acts when the idle/active state actually needs to change."""
    if _active_viewer_count(state) > 0:
        if getattr(state, "sensor_idled", False):
            await _viewer_arrived(state)
    else:
        if not getattr(state, "sensor_idled", False) and getattr(state, "idle_timer", None) is None:
            await _viewer_left(state)


async def _idle_reconcile_loop() -> None:
    """Background task (started from `_lifespan`, same pattern as
    `_broadcaster`): the periodic half of the idle/wake decision. Cadence
    matches `sensor_idle_activity_timeout_s` -- there is no point checking
    more often than a client can possibly go stale."""
    state = _get_app_state()
    while True:
        interval = float(getattr(state, "activity_timeout_s", 60.0) or 60.0)
        await asyncio.sleep(interval)
        try:
            await _reconcile_idle_once(state)
        except Exception as exc:
            log.warning("idle reconcile tick failed: %r", exc)


# --- comm-status indicator (top-bar link health, owner ask 2026-08-05) -------

COMM_PROBE_INTERVAL_S = 3.0    # ping cadence; slow enough to be free, fast enough to feel live

_SCANNER_IP_RE = re.compile(r"(\d{1,3}(?:\.\d{1,3}){3})")


def _scanner_ip(state) -> str:
    """The scanner's address to probe. Prefer the live UDP source's actual peer
    (the truth, discovered via mDNS) over the configured default -- parsed from
    the current source label (`Ethernet/UDP · 172.17.2.58:5000`) so it tracks a
    re-resolved board without reaching into the reader thread's source object. A
    replay label, a broadcast fallback, or no match -> the default."""
    ctrl = getattr(state, "controller", None)
    label = getattr(ctrl, "source_label", "") if ctrl is not None else ""
    if "Replay" not in label:
        m = _SCANNER_IP_RE.search(label)
        if m and m.group(1) != "255.255.255.255":
            return m.group(1)
    return commstatus.DEFAULT_SCANNER_IP


def _scanner_transport(state) -> str | None:
    """The transport half of the source label (`Ethernet/UDP`, `USB CDC`), for
    the Bridge/Scanner chip's Device-health section (#209). A replay or an
    empty label isn't a live transport, so this returns None rather than a
    misleading guess -- the UI shows nothing in that case, not a stale value."""
    ctrl = getattr(state, "controller", None)
    label = getattr(ctrl, "source_label", "") if ctrl is not None else ""
    if not label or "Replay" in label:
        return None
    return label.split("·", 1)[0].strip() or None


def _scanner_fps(state) -> float | None:
    """Live receive rate for the scanner detail line: the fastest per-stream
    host rate (the ToF stream dominates). None when no metrics/frames."""
    metrics = getattr(state, "metrics", None)
    if metrics is None:
        return None
    try:
        snap = metrics.snapshot(time.monotonic())
    except Exception:
        return None
    rates = [s.host_hz for s in snap.streams if s.host_hz]
    return max(rates) if rates else None


def _crowpanel_status(state) -> dict | None:
    """Facts about the connected `/ws-thin` v2 client(s), for the CrowPanel
    chip (#209) -- pure dict-building over whatever `_thin_clients` already
    holds; no I/O of its own. Picks the first flow when several are connected
    (the common case is exactly one CrowPanel) and folds the rest into `count`
    so the chip never silently hides a second client."""
    flows = getattr(state, "thin_clients", None)
    if not flows:
        return None
    flow = next(iter(flows.values()))
    tx_fps, tx_bytes_per_s = thin_tx_stats(flow)
    return {
        "connected": True,
        "count": len(flows),
        "format": flow.format,
        "fps": flow.fps,
        "width": flow.width,
        "height": flow.height,
        "proto": flow.proto,
        "credits": flow.credits,
        "credits_max": flow.credits_max,
        "dropped": flow.dropped,
        "tx_fps": tx_fps,
        "tx_bytes_per_s": tx_bytes_per_s,
    }


BRIDGE_HEALTH_INTERVAL_S = 45.0   # ssh hop cadence (#193): 30-60s, off the hot path
BRIDGE_HEALTH_TIMEOUT_S = 8.0     # per-attempt ssh budget
BRIDGE_HEALTH_WAIT_S = 12.0       # wall-clock guard around the executor call


async def _resolve_bridge_host(state) -> str:
    """The bridge address to hand `tools.pi_bridge` as an explicit `host=`
    (#209 mDNS follow-up): resolves `roomscan-bridge.local` first, falling
    back to the configured `bridge_ip` (env `ROOMSCAN_BRIDGE_IP` / config
    `bridge_ip`, itself defaulting to `commstatus.DEFAULT_BRIDGE_IP`). Shares
    `commstatus`'s TTL cache with the ICMP loop -- one resolution policy for
    every ssh caller (health poll, reboot, logs), not one per call site."""
    bridge_ip = getattr(getattr(state, "config", None), "bridge_ip", None) \
        or commstatus.DEFAULT_BRIDGE_IP
    resolved = await commstatus.resolve_bridge_target(bridge_ip)
    return resolved["addr"]


def _pi_bridge_module():
    """Import `tools.pi_bridge`, adding `host/` to `sys.path` first if needed.

    `pi_bridge.py` lives under `host/tools/`, a sibling of the installed
    `roomscan` package, not inside it (same layout `mcp_server/tools_bridge.py`
    already relies on). Under the MCP server `PYTHONPATH=host/src:host` makes
    this a plain import; under `roomscan-web` (systemd `WorkingDirectory` is
    the repo root, no such `PYTHONPATH`) it is not, so this adds the one path
    entry needed -- once, not on every call."""
    import sys as _sys
    host_dir = str(REPO_ROOT / "host")
    if host_dir not in _sys.path:
        _sys.path.insert(0, host_dir)
    from tools import pi_bridge
    return pi_bridge


async def _bridge_health_loop(state) -> None:
    """Background task (started from `_lifespan`): low-rate ssh poll of the Pi
    bridge's own status script (#193). Deliberately its own loop, far slower
    than `_comm_probe_loop`'s ICMP cadence -- an ssh round-trip is a real
    network hop with real latency, and running it on the fast cadence would
    mean a wedged bridge stalls a poll every 3 s instead of every ~45 s. Run in
    an executor thread with a wall-clock guard so a hung ssh can never touch
    the event loop (the Open3D/GIL lesson applies here too: a blocking call
    off-thread is still a blocking call if nothing bounds how long it runs).
    Result is cached on `state.last_bridge_health`; `None` on any failure --
    `_comm_probe_loop` already treats that as 'no data yet', never a fabricated
    reading.

    Target resolution (#209 mDNS follow-up) is the SAME `resolve_bridge_target`
    the ICMP loop uses, and the two loops share its module-level TTL cache --
    so this poll almost never pays its own resolution cost, it just reads
    whatever the ICMP loop (or a previous tick of this one) already resolved
    and cached. The resolved address is handed to `pi_bridge.status` as an
    explicit `host=`, which short-circuits `pi_bridge.resolve_host`'s own
    argument/env/mDNS/fallback cascade -- deliberately, so there is exactly
    one resolution policy in force rather than two that could disagree."""
    while True:
        try:
            host = await _resolve_bridge_host(state)
            pi_bridge = _pi_bridge_module()
            result = await asyncio.wait_for(
                asyncio.to_thread(pi_bridge.status, host, timeout=BRIDGE_HEALTH_TIMEOUT_S),
                timeout=BRIDGE_HEALTH_WAIT_S)
            state.last_bridge_health = result if result.get("ok") else None
        except Exception as exc:
            log.info("bridge health poll failed (informational): %r", exc)
            state.last_bridge_health = None
        await asyncio.sleep(BRIDGE_HEALTH_INTERVAL_S)


async def _comm_probe_loop(state) -> None:
    """Background task (started from `_lifespan`): probe CrowPanel / Bridge /
    Scanner / ST-Link / CrowPanel Prog on a slow cadence and broadcast the
    `comm` message. Fully decoupled from `_broadcaster` so a `ping` stall can
    never touch the frame stream. The latest result is cached on
    `state.last_comm` so a freshly-connected client gets it immediately,
    without waiting a whole interval. `bridge_health` and `crowpanel` are read
    from whatever the slower/local sources already have -- this loop never
    performs an ssh hop itself (see `_bridge_health_loop`); CrowPanel's own
    ICMP reachability is resolved/pinged inside `commstatus.probe` using its
    module-level defaults (`DEFAULT_CROWPANEL_IP`/`DEFAULT_CROWPANEL_HOSTNAME`)
    -- there is no per-deployment config override for it yet, unlike the
    Bridge's `bridge_ip`."""
    bridge_ip = getattr(getattr(state, "config", None), "bridge_ip", None) \
        or commstatus.DEFAULT_BRIDGE_IP
    while True:
        try:
            msg = await commstatus.probe(
                bridge_ip, _scanner_ip(state), _scanner_fps(state),
                scanner_transport=_scanner_transport(state),
                bridge_health=getattr(state, "last_bridge_health", None),
                crowpanel=_crowpanel_status(state))
            state.last_comm = msg
            await _bc()._broadcast_text(state.clients, json.dumps(msg))
        except Exception as exc:
            log.warning("comm probe tick failed: %r", exc)
        await asyncio.sleep(COMM_PROBE_INTERVAL_S)



# --- Pi-bridge camera (#226 Stage A, spec §5.4) -----------------------------

#: Fastest the `camera` message may go out. Human-rate by contract (§5.4: "the
#: cadence is human-rate (<=4 Hz)"): a viewer reads a state word and a
#: resolution, not a per-frame telemetry stream. The pixels have their own HTTP
#: path and never touch `/ws`.
CAMERA_STATE_MIN_INTERVAL_S = 0.25
#: Slow heartbeat for the unchanged case, so counters and fps still refresh.
CAMERA_STATE_HEARTBEAT_S = 2.0


#: `ROOMSCAN_CAMERA=0` turns the ingest off entirely. Default ON, per spec
#: §5.4 -- but a bridge with no camera daemon means one refused connection
#: every backoff period for the life of the server, so there has to be a way to
#: say "there is no camera here" that does not involve editing code. Off means
#: `app.state.camera is None`, which every route already reports honestly as
#: "camera ingest is not running" rather than as a fault.
_CAMERA_OFF = {"0", "off", "false", "no"}


def build_camera_client(state):
    """Construct the lifespan-owned `CameraClient` for this server, or None.

    Bridge resolution is shared, not re-invented: `_resolve_bridge_host` is the
    same mDNS-first, TTL-cached resolver the ICMP probe and the ssh health poll
    already use, so there is one resolution policy for the whole process rather
    than a fourth that could disagree about where the Pi is (#209's lesson).
    """
    from ..camera import CameraClient, CameraIngestConfig

    if (os.environ.get("ROOMSCAN_CAMERA") or "").strip().lower() in _CAMERA_OFF:
        log.info("camera ingest disabled by ROOMSCAN_CAMERA")
        return None
    cfg = CameraIngestConfig()
    port = int(os.environ.get("ROOMSCAN_CAMERA_PORT") or 0)
    if port:
        cfg.port = port
    # `ROOMSCAN_CAMERA_HOST` pins the daemon's address and SKIPS the resolver
    # entirely -- a literal beats mDNS, rather than racing it. Needed by
    # `host/tools/camera_shutdown_probe.py`, which stands up its own daemon on
    # loopback: with the resolver in play the probe would silently attach to the
    # real bridge and stop being a hermetic test of this host.
    host = (os.environ.get("ROOMSCAN_CAMERA_HOST") or "").strip()
    if host:
        cfg.host = host
        return CameraClient(cfg)
    return CameraClient(cfg, resolve=lambda: _resolve_bridge_host(state))


async def _camera_state_loop(state) -> None:
    """Background task (started from `_lifespan`): broadcast the `camera` state
    message, edge-triggered with a slow heartbeat.

    Its own loop, like `_comm_probe_loop` and for the same reason: the camera
    is an independent subsystem and its status must not ride -- or be able to
    stall -- the frame broadcaster's tick (§5.4). The message carries state,
    never pixels.

    Cadence is bounded from BOTH ends: at most one message per
    `CAMERA_STATE_MIN_INTERVAL_S` (so a camera flapping between live and stale
    cannot turn into a JSON flood), and at least one per
    `CAMERA_STATE_HEARTBEAT_S` (so `age_ms`/`host_fps`/drop counters stay
    current on a card nobody is otherwise touching).
    """
    from ..camera import camera_message, camera_message_changed

    previous: dict | None = None
    last_sent = 0.0
    while True:
        await asyncio.sleep(CAMERA_STATE_MIN_INTERVAL_S)
        try:
            client = getattr(state, "camera", None)
            if client is None:
                continue
            status = client.status()
            now = time.monotonic()
            due = (now - last_sent) >= CAMERA_STATE_HEARTBEAT_S
            if not (due or camera_message_changed(previous, status)):
                continue
            msg = camera_message(status)
            state.last_camera = msg
            previous, last_sent = status, now
            await _bc()._broadcast_text(state.clients, json.dumps(msg))
        except Exception as exc:
            log.warning("camera state tick failed: %r", exc)


async def _apply_record(state, ctrl, on: bool) -> None:
    """Start/stop recording and tell every browser client about it.

    Shared by the browser's `record` message and `/ws-thin`'s `thin_record`, so
    the two entry points can never drift apart -- there is exactly one place
    that knows what recording involves.
    """
    if on:
        ctrl.start_record()
    else:
        ctrl.stop_record()
    await _bc()._broadcast_session(state)
    await _bc()._broadcast_captures(state, ctrl)


def reset_slam_state(state) -> None:
    """Drop the SLAM map + the cached `/ws-mesh` mesh. Blocking; safe to call
    from any thread (`SlamRunner.reset` takes its own lock).

    The one implementation behind two front ends: `_reset_slam` awaits it off
    the event loop for the async handlers, and `make_slam_discontinuity` hands
    it to `SessionController` so a reader swap can reset the map *between*
    stopping the old reader and spawning the new one.

    Dropping the cached mesh matters for BUG-061 -- a stale big map must not
    keep being resent once the map itself is gone. Existing flows keep their
    `last_sent_obj` identity untouched: the fresh map's first mesh is a brand
    new bytes object, so it reads as "new" automatically -- no seq bookkeeping
    needed here."""
    slam = getattr(state, "slam_runner", None)
    if slam is not None:
        slam.reset()
    state.latest_mesh = None
    state.latest_mesh_seq = 0


def make_slam_discontinuity(state):
    """`SessionController.on_discontinuity` hook: reset ephemeral SLAM for a new
    replay timeline. Reads `state` lazily, so it can be built before the rest of
    `app.state` exists (same contract as `make_slam_feed`)."""
    def _discontinuity() -> None:
        reset_slam_state(state)
    return _discontinuity


async def _reset_slam(state) -> None:
    """Drop the SLAM map (off the event loop) after a source-swap, so a new
    capture / Go Live rebuilds a fresh map. No-op if SLAM was never armed."""
    await asyncio.to_thread(reset_slam_state, state)


# --- magnetometer sweep / calibration modal (owner ask, 2026-07-29) ---------
#
# Additive diagnostic layer: nothing here touches `display_rotation`, the
# point-cloud path, `fused_quat()`, or anything SLAM reads. The ONE thing that
# reaches into the live system is `install_mag_calibration`, and only on an
# explicit user Save -- which is the whole point of the feature. Collecting,
# fitting and previewing are pure observation (guarded by
# `test_magcal_preview_does_not_touch_display_path`).


def _magcal_session(state) -> MagSweepSession:
    """Lazily-created sweep session, same pattern as `orientation_smoother` --
    a hand-built `app.state` (tests) needn't know about it."""
    session = getattr(state, "magcal_session", None)
    if session is None:
        session = state.magcal_session = MagSweepSession()
    return session


def _magcal_clients(state) -> set:
    clients = getattr(state, "magcal_clients", None)
    if clients is None:
        clients = state.magcal_clients = set()
    return clients


def _magcal_report(state, full: bool = False) -> dict:
    """The slow TRUTH channel. `full=True` (only on `open`) adds the two
    deterministic constants the client caches -- `cell_dirs` + `t_world_to_cv`."""
    return build_magcal_report(
        _magcal_session(state), getattr(state, "mag_cal", None),
        view=getattr(state, "magcal_view", "current"),
        saved_path=getattr(state, "mag_cal_path", "mag_cal.json"),
        full=full)





# --- MAGPOSE (binary tag 5): the fast half of the magcal channel -------------
#
# WHY A SECOND CHANNEL. The `magcal` JSON is 1982 B; at 30 Hz that would be
# 60 kB/s and 30 x JSON.parse per second on the UI thread, to move data (cell
# counts, verdicts, coverage) that changes at HUMAN speed. Split by rate of
# change instead, exactly as the rest of the app does: high-rate render payloads
# are tagged binary, human-rate state is JSON.
#
# `filled_cell` is the trick that keeps the JSON slow: the 30 Hz channel carries
# the DELTA ("this sample just lit cell 47"), so a cell goes solid the instant it
# fills, while the 5 Hz JSON remains the truth that reconciles counts and
# verdicts (and corrects the delta -- `MagSweepSession.sync_occupied`).
#
# Binary rather than a small 30 Hz JSON because orientation must not be measured
# off a rounded decimal (`sensor.rot` is 5 dp); f32 avoids inventing a second
# rounding policy and matches `pack_point_cloud`'s precedent.
MAGPOSE_COLLECTING = 1 << 0
MAGPOSE_STATIONARY = 1 << 1
MAGPOSE_ANOMALY = 1 << 2        # reserved: anomalous-sample detection is Phase 2
MAGPOSE_HAVE_QUAT = 1 << 3
MAGPOSE_PROVISIONAL = 1 << 4    # binning on a provisional/raw estimate, not a real cal
MAGPOSE_REJECTED = 1 << 5

# u32 tag - u32 seq - f32[4] quat(w,x,y,z) - f32[3] field_dir_body -
# f32[3] gravity_body - f32 field_ut - f32 dev_pct - f32 dip_deg -
# i16 live_cell - i16 filled_cell - u16 flags - u16 pad   => 68 bytes.
_MAGPOSE = struct.Struct("<II13fhhHH")
MAGPOSE_SIZE = _MAGPOSE.size


def pack_magpose(seq: int, quat, field_dir, gravity, field_ut: float,
                 dev_pct: float, dip_deg: float, live_cell: int,
                 filled_cell: int, flags: int) -> bytes:
    """Pack one MAGPOSE frame. Pure; every value already resolved by
    `build_magpose`. `live_cell`/`filled_cell` use -1 for "none"."""
    return _MAGPOSE.pack(
        TAG_MAGPOSE, int(seq) & 0xFFFFFFFF,
        float(quat[0]), float(quat[1]), float(quat[2]), float(quat[3]),
        float(field_dir[0]), float(field_dir[1]), float(field_dir[2]),
        float(gravity[0]), float(gravity[1]), float(gravity[2]),
        float(field_ut), float(dev_pct), float(dip_deg),
        int(live_cell), int(filled_cell), int(flags) & 0xFFFF, 0)


def build_magpose(session: MagSweepSession, current, sensor_state, seq: int,
                  view: str = "current", stored: bool = False) -> bytes | None:
    """One 30 Hz pose+field sample for the open magcal modals, or None when
    there is no magnetometer sample to report (a ToF-only source, or a replay
    with no stream 10 -- the modal then says *nothing is arriving* rather than
    animating a convincingly empty sphere).

    ISOLATION: reads `fused_quat()` / `latest_imu_raw()` and writes nothing to
    them. The only mutation is `session.mark_occupied`, which is the magcal
    session's own state. Guarded by
    `test_magcal_preview_does_not_touch_display_path`."""
    raw = session.live_raw
    if raw is None:
        return None
    bin_cal = session.binning_calibration(current)
    dirs = calibrated_directions([raw], bin_cal)
    if dirs.shape[0] == 0:
        return None
    d = dirs[0]
    live_cell = int(assign_cells(dirs, session.n)[0])

    view_cal, _ = view_calibration(session, current, view)
    if view_cal is not None:
        field_ut = float(calibrated_norms([raw], view_cal)[0])
        expected = float(view_cal.field_ut)
        dev_pct = 100.0 * (field_ut - expected) / expected if expected > 1e-9 else math.nan
    else:
        # No calibration at all: |B| of the raw vector is a meaningless number
        # to plot against a ramp, so say "unknown" rather than draw a colour.
        field_ut = float(np.linalg.norm(np.asarray(raw, dtype=np.float64)))
        dev_pct = math.nan

    quat = sensor_state.fused_quat() if sensor_state is not None else None
    have_quat = quat is not None
    if not have_quat:
        quat = (1.0, 0.0, 0.0, 0.0)

    # Gravity: stream-11 SFLP gravity when the device streams it (~16x finer in
    # tilt than the fp16 quaternion), else the quat-derived down vector -- the
    # same order `build_sensor_message` already uses. Do not re-derive.
    gravity = None
    if sensor_state is not None:
        gravity = gravity_body_from_imu_raw(sensor_state.latest_imu_raw())
    if gravity is None and have_quat:
        gravity = tuple(float(v) for v in
                        (quat_to_matrix(*quat).T @ np.array([0.0, 0.0, -1.0])))
    if gravity is None:
        gravity = (0.0, 0.0, 0.0)
        dip_deg = math.nan
    else:
        # The dip arc: angle(B, g). For a CORRECT calibration this is a constant
        # of the location (90 deg + magnetic dip) -- both vectors are fixed in
        # the world, so their mutual angle cannot depend on attitude. It is also
        # immune to scale error, so it catches the soft-iron / axis-misalignment
        # faults a self-consistent-but-wrong-magnitude calibration sails past.
        dip_deg = math.degrees(math.acos(
            float(np.clip(np.dot(d, np.asarray(gravity, dtype=np.float64)), -1.0, 1.0))))

    filled = live_cell if (stored and session.mark_occupied(live_cell)) else -1

    flags = 0
    if session.collecting:
        flags |= MAGPOSE_COLLECTING
    if have_quat:
        flags |= MAGPOSE_HAVE_QUAT
    # Derived from the LATCHED binning kind (`coverage_binning_kind`), not a
    # fresh preference-order guess -- a fresh guess is exactly the BUG-046 /
    # issue #57 defect class in this channel: it would flip to "not
    # provisional" the instant Fit produces a candidate, even though `bin_cal`
    # (above, from the same latch) is still, correctly, binning on the
    # provisional estimate. `kind in ("provisional", "raw")` already implies
    # `bin_cal is None` iff "raw" (the latch only ever stores a non-None
    # value), so no separate `bin_cal is None` check is needed.
    if session.coverage_binning_kind() in ("provisional", "raw"):
        flags |= MAGPOSE_PROVISIONAL
    if session.last_rejected:
        flags |= MAGPOSE_REJECTED
    if motion_state(session.recent, bin_cal)["stationary"]:
        flags |= MAGPOSE_STATIONARY

    return pack_magpose(seq, quat, d, gravity, field_ut, dev_pct, dip_deg,
                        live_cell, filled, flags)


def install_mag_calibration(state, cal: MagCalibration) -> None:
    """Adopt a newly-saved calibration WITHOUT a server restart.

    Three consumers hold a reference to the calibration and all three are
    updated here, which is what makes hot-reload real rather than partial:
      * `state.mag_cal` -- read every tick by `build_sensor_message` /
        `_mag_validity` / `orientation_view`'s World mode (heading, mag-validity
        gate, the mag readout);
      * the `YawFusion` filter's own `cal` -- it captured the object at
        construction, so reassigning `state.mag_cal` alone would leave the
        FUSED heading running on the old calibration indefinitely;
      * the accumulated yaw offset, cleared via `reset_fusion()` so the filter
        re-snaps to the new calibration's heading instead of low-passing from a
        delta computed under the old one over the next ~20 s time constant.

    Deliberately does NOT touch `display_rotation`/the point cloud/SLAM: those
    consume `fused_quat()`'s tilt, which is SFLP gravity, not magnetic."""
    state.mag_cal = cal
    fusion = getattr(state, "fusion", None)
    if fusion is not None:
        fusion.cal = cal
    sensor_state = getattr(state, "sensor_state", None)
    if sensor_state is not None:
        sensor_state.reset_fusion()



def _thin_clients(state) -> dict:
    return getattr(state, "thin_clients", {})


def thin_tx_stats(flow, now=None):
    from .ws_thin import thin_tx_stats as _tts
    return _tts(flow, now)


__all__ = [k for k in globals() if not k.startswith("__")]
