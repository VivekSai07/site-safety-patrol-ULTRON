"""Stand-in for `depth_points.py` (written on another branch): an object's depth points in the camera.

Same interface: `object_points(depth, outline, calibration, kind) -> DepthPoints` and
`load_camera_mount(path) -> 4x4 T_base_camera`. It reuses lift.py's existing logic unchanged
(floor removal, the nearest dense depth peak, the per-column band; for kinds that may lie, rays cut
at a plane just above the floor), so the voxel layer depends only on this interface. Once
`depth_points.py` lands, `voxels`' callers import it instead (see `survey.py`).
"""
from dataclasses import dataclass
import json
import math
from pathlib import Path

import numpy as np

from . import lift
from .catalog import KINDS
from ..protocol.lidar import MIN_POINTS, MIN_RANGE


@dataclass
class DepthPoints:
    points: np.ndarray        # Nx3 float32, camera optical frame (x right, y down, z forward), metres
    weights: np.ndarray       # N float32
    range: float = None       # metres to the object's near surface, None without one
    reason: str = ""          # how the points were found, or why there are none
    lying: bool = False       # flat on the floor: points are where its rays meet a plane over the floor


_EMPTY = np.zeros((0, 3), np.float32)
_plane_cache = {}


def _plane(depth, calibration):
    key = (id(depth), depth.shape)
    if key not in _plane_cache:
        _plane_cache.clear()  # one frame at a time
        _plane_cache[key] = lift.floor_plane(depth, calibration)
    return _plane_cache[key]


def remember_floor(depth, plane):
    """Hand over a floor plane already fitted to this depth image (lift.frame_floor), so that it is
    not fitted twice."""
    _plane_cache.clear()
    _plane_cache[(id(depth), depth.shape)] = plane


def floor_of(depth, calibration):
    """The floor plane (a, b, c) of a depth image, computed once per image."""
    return _plane(np.asarray(depth), calibration)


def _rays(rows, columns, depth_shape, calibration):
    u = (columns + 0.5) * calibration.width / depth_shape[1]
    v = (rows + 0.5) * calibration.height / depth_shape[0]
    return (u - calibration.cx) / calibration.fx, (v - calibration.cy) / calibration.fy


def _lying(depth, mask, plane, calibration):
    """lift.flat_on_floor's test and ray cut, returning camera points instead of map cells."""
    a, b, c = plane
    rows, columns = np.nonzero(mask)
    if rows.size < MIN_POINTS:
        return None
    right, below = _rays(rows, columns, depth.shape, calibration)
    descent = below - a * right - b
    if (descent <= 0).mean() > lift.LYING_HIGH:
        return None
    z = depth[rows, columns]
    measured = np.isfinite(z) & (z > MIN_RANGE)
    if measured.sum() < MIN_POINTS:
        return None
    with np.errstate(divide="ignore", invalid="ignore"):
        above = np.where(measured, (a * right + b - below) * z + c, np.nan)
        reach = np.where(descent > 0, (c - lift.LYING_RAY) / descent, np.inf)
    if (above[measured] > lift.LYING_TOP).mean() > lift.LYING_HIGH:
        return None
    agrees = measured & (z >= lift.NEARER * reach) & (z <= reach / lift.NEARER)
    raised = agrees & (above >= lift.RAISED)
    usable = (reach > MIN_RANGE) & (reach <= lift.LYING_FAR)
    hit = usable & ((raised if (usable & raised).sum() >= MIN_POINTS else agrees) | ~measured)
    if hit.sum() < MIN_POINTS:
        return None
    if agrees.sum() >= MIN_POINTS:
        reach = reach * float(np.median(z[agrees] / reach[agrees]))
    r = reach[hit]
    points = np.stack([right[hit] * r, below[hit] * r, r], axis=1).astype(np.float32)
    return DepthPoints(points, np.ones(len(points), np.float32), float(np.median(r)), "lying", True)


def object_points(depth, outline, calibration, kind):
    """Depth points of the object inside `outline` (thousandths), in the camera optical frame."""
    if depth is None or calibration is None or not outline:
        return DepthPoints(_EMPTY, np.zeros(0, np.float32), None, "no depth or outline")
    depth = np.asarray(depth, dtype=np.float32)
    mask = lift._mask(depth.shape, outline)
    plane = _plane(depth, calibration)
    if KINDS[kind].lying and plane is not None:
        flat = _lying(depth, mask, plane, calibration)
        if flat is not None:
            return flat
    valid = mask & np.isfinite(depth) & (depth > MIN_RANGE)
    keep = np.ones(depth.shape, dtype=bool)
    if plane is not None:
        rows, columns = np.nonzero(valid)
        right, below = _rays(rows, columns, depth.shape, calibration)
        z = depth[rows, columns]
        a, b, c = plane
        keep[rows, columns] = a * right * z + b * z + c - below * z > lift.FLOOR_BAND
    distance = lift._outline_range(depth, outline, keep)
    if not distance:
        return DepthPoints(_EMPTY, np.zeros(0, np.float32), None, "no range")
    rows, columns = np.nonzero(valid & keep)
    z = depth[rows, columns]
    near = np.abs(z - distance) <= KINDS[kind].extent
    rows, columns, z = rows[near], columns[near], z[near]
    order = np.lexsort((z, columns))
    rows, columns, z = rows[order], columns[order], z[order]
    starts = np.unique(columns, return_index=True)[1]
    front = np.repeat(z[starts], np.diff(np.append(starts, len(z))))
    band = z <= front + lift.COLUMN_BAND
    rows, columns, z = rows[band], columns[band], z[band]
    if z.size < MIN_POINTS:
        return DepthPoints(_EMPTY, np.zeros(0, np.float32), distance, "too few points")
    right, below = _rays(rows, columns, depth.shape, calibration)
    points = np.stack([right * z, below * z, z], axis=1).astype(np.float32)
    return DepthPoints(points, np.ones(len(points), np.float32), float(distance), "peak")


def load_camera_mount(path=None):
    """4x4 T_base_camera (camera link axes: x forward, y left, z up) from a JSON file holding
    {"T_base_camera": 4x4} (or "T_base_cam" / "matrix"); identity without one, which keeps the
    pipeline's earlier assumption that the frame's pose is the camera's."""
    if path is None or not Path(path).is_file():
        return np.eye(4)
    data = json.loads(Path(path).read_text())
    for key in ("T_base_camera", "T_base_cam", "matrix"):
        if key in data:
            return np.asarray(data[key], dtype=np.float64).reshape(4, 4)
    if "xyz" in data:  # {"xyz": [x, y, z], "rpy": [roll, pitch, yaw]}
        roll, pitch, yaw = data.get("rpy", (0.0, 0.0, 0.0))
        cr, sr, cp, sp, cy, sy = (math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch),
                                  math.cos(yaw), math.sin(yaw))
        out = np.eye(4)
        out[:3, :3] = [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                       [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr], [-sp, cp * sr, cp * cr]]
        out[:3, 3] = data["xyz"]
        return out
    raise ValueError(f"{path}: no T_base_camera in it")
