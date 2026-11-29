"""Place a detection in the map: range from depth image or lidar, bearing from the camera model.

Needs the robot pose on the frame and a `Calibration` measured on the real robot. Without a
range sensor hit the object is placed at an assumed range and marked approximate.
"""

import math

import numpy as np

from ..protocol.lidar import BOX_CORE, MIN_POINTS, MIN_RANGE, NEAR_PERCENTILE, locate
from .catalog import KINDS
from .depth_points import (
    FLOOR_BAND,
    NEARER,  # noqa: F401
    _mask,
    _outline_range,
    camera_to_base,
    floor_height,
    floor_plane,
    lying_rays,
    object_points,
)
from .types import Sighting

ASSUMED_RANGE = 2.5  # metres, used only when neither depth nor lidar hits the box
CELL = 0.1  # metres: floor grid of object footprints
# The depth logic (floor plane, depth peaks, lying-ladder constants) lives in depth_points.py.


def _depth_range(depth, box):
    """Range to the object from an aligned depth image: the near surface in the middle of the box."""
    height, width = depth.shape
    x0, y0, x1, y1 = (
        box[0] * width / 1000,
        box[1] * height / 1000,
        box[2] * width / 1000,
        box[3] * height / 1000,
    )
    mx, my = (x1 - x0) * (1 - BOX_CORE) / 2, (y1 - y0) * (1 - BOX_CORE) / 2
    core = depth[int(y0 + my) : int(math.ceil(y1 - my)), int(x0 + mx) : int(math.ceil(x1 - mx))]
    valid = core[np.isfinite(core) & (core > MIN_RANGE)]
    return float(np.percentile(valid, NEAR_PERCENTILE)) if valid.size >= MIN_POINTS else None


def frame_floor(frame, depth, calibration):
    """`floor_plane` of the frame's depth image, computed once per frame."""
    cached = getattr(frame, "_floor_plane", False)
    if cached is not False and getattr(frame, "_floor_shape", None) == depth.shape:
        return cached
    plane = floor_plane(depth, calibration)
    try:
        frame._floor_plane, frame._floor_shape = plane, depth.shape
    except AttributeError:
        pass
    return plane


def off_floor(frame, depth, calibration):
    """Pixels of `depth` that are not floor (all of them when no floor is seen); kept on the frame."""
    cached = getattr(frame, "_off_floor", None)
    if cached is not None and cached.shape == depth.shape:
        return cached
    keep = np.ones(depth.shape, dtype=bool)
    plane = frame_floor(frame, depth, calibration)
    if plane is not None:
        rows, columns = np.nonzero(np.isfinite(depth) & (depth > MIN_RANGE))
        keep[rows, columns] = floor_height(depth, calibration, plane, rows, columns) > FLOOR_BAND
    try:
        frame._off_floor = keep
    except AttributeError:
        pass
    return keep


def _cells(points, calibration, pose):
    """Floor cells (CELL metres) under camera-frame `points` and their centroid, in the map frame.
    Uses the camera mount (calibration.mount, T_base_cam) when the calibration carries one."""
    base = camera_to_base(points, getattr(calibration, "mount", None))
    x, y, yaw = pose
    xs = x + base[:, 0] * math.cos(yaw) - base[:, 1] * math.sin(yaw)
    ys = y + base[:, 0] * math.sin(yaw) + base[:, 1] * math.cos(yaw)
    cells = np.unique(np.stack([np.floor(xs / CELL), np.floor(ys / CELL)], axis=1).astype(int), axis=0)
    return cells.tolist(), (float(xs.mean()), float(ys.mean()))


def flat_on_floor(frame, depth, detection, calibration):
    """(cells, centre, distance, zband) of an object lying flat on the floor, or None when its mask
    says otherwise (or its kind never lies, or no floor is seen). zband is floor to measured top,
    relative to the camera. See depth_points.lying_rays."""
    if not KINDS[detection.kind].lying or not detection.outline:
        return None
    plane = frame_floor(frame, depth, calibration)
    if plane is None:
        return None
    flat = lying_rays(depth, _mask(depth.shape, detection.outline), calibration, plane)
    if flat is None:
        return None
    c = plane[2]
    cells, centre = _cells(flat.points, calibration, frame.pose)
    return cells, centre, flat.range, (round(-c, 3), round(flat.top - c, 3))


def lying(site_object):
    """Whether a stored object lies on the floor: its measured height band is lower than its kind
    stands (an upright one shorter than that never passes the size check)."""
    kind, band = KINDS.get(site_object.kind), site_object.zband
    return bool(kind and kind.lying and band and band[1] - band[0] < kind.size[0])


# A defence against detections on glass (with the vision model's reflection rule; the operator's
# no-cross lines do not filter objects). On the hall recording the depth camera looks through an interior window and reads 12-18 m
# where the wall around it is 2.5-6 m away. A reflection is matched at its mirror depth, also
# behind the glass, or not at all; then the outline range falls back to an assumed 2.5 m, inside
# the room. Every real sighting of the hall recording passes both
# tests (226 with depth, at rate 8).
# Share of the outline with depth: hall outlines 0.43 and up (ladders 0.68 and up); a rendered ladder
# in front of glass that gives no depth 0.42-0.50 (rails, rungs and floor); a reflection on such glass
# about none. Far ladders are mostly gaps, hence the margin.
MIN_VALID = 0.15
DEPTH_WORKS = 0.5  # share of the whole image with depth for that test to apply: else the sensor failed
# A window or glass wall starts above a sill (wall, radiator band). Seen from the robot's camera
# (0.75 m up) through glass that starts higher, a reflected or a far object shows only its upper
# part, and right below its outline is the sill: an upright surface clearly nearer than it. Below
# a real object is floor, its own feet, or the wall it hangs on at its own range.
SILL_BAND = 0.3  # metres below the outline's bottom, at the object's range, that are looked at
SILL_SHARE = 0.5  # share of that band's measured pixels that are upright and nearer
SILL_GAP = 0.5  # metres nearer at least (and SILL_GAP_SHARE of the range)
SILL_GAP_SHARE = 0.15


def doubt(frame, detection, calibration):
    """Why this detection is likely not an object in the room ("no depth", "over a sill"), or None.
    Needs a depth image and an outline; says nothing without them."""
    depth = getattr(frame, "depth", None)
    if depth is None or calibration is None or not detection.outline:
        return None
    depth = np.asarray(depth, dtype=float)
    measured = np.isfinite(depth) & (depth > MIN_RANGE)
    if measured.mean() < DEPTH_WORKS:
        return None
    mask = _mask(depth.shape, detection.outline)
    if not mask.any():
        return None
    if (measured & mask).sum() < MIN_VALID * mask.sum():
        return "no depth"
    keep = off_floor(frame, depth, calibration)
    distance = _outline_range(depth, detection.outline, keep)
    if not distance:
        return None
    rows, columns = np.nonzero(mask)
    height = depth.shape[0]
    bottom = rows.max() + 1
    span = max(2, int(math.ceil(SILL_BAND * calibration.fy / distance * height / calibration.height)))
    if bottom >= height:
        return None  # reaches the image's lower edge: nothing below it in view
    band = (slice(bottom, min(bottom + span, height)), slice(columns.min(), columns.max() + 1))
    seen = measured[band]
    if seen.sum() < MIN_POINTS:
        return None
    nearer = seen & keep[band] & (depth[band] < distance - max(SILL_GAP, SILL_GAP_SHARE * distance))
    return "over a sill" if nearer.sum() >= SILL_SHARE * seen.sum() else None


def _along_bearing(frame, box, calibration, distance):
    """Map position `distance` metres along the ray through the box centre."""
    u = (box[0] + box[2]) / 2000 * calibration.width
    angle = -math.atan2(u - calibration.cx, calibration.fx)  # image right is robot's right: negative yaw
    x, y, yaw = frame.pose
    return (x + distance * math.cos(yaw + angle), y + distance * math.sin(yaw + angle))


def _zband(box, calibration, distance):
    """Heights relative to the camera that the box spans at `distance`; None for a box cut off
    at the top or bottom of the image, which shows only part of the object."""
    if box[1] <= 10 or box[3] >= 990:
        return None
    return tuple(
        round((calibration.cy - v / 1000 * calibration.height) / calibration.fy * distance, 3)
        for v in (box[3], box[1])
    )


def _box_height(box, calibration, distance):
    """Height in metres of what the box spans at `distance`."""
    return (box[3] - box[1]) / 1000 * calibration.height / calibration.fy * distance


def lift(frame, detection, calibration=None):
    """A `Sighting` for this detection; without pose or calibration only the detection is kept."""
    if frame.pose is None or calibration is None:
        return Sighting(detection)
    sighting = _lift(frame, detection, calibration)
    sighting.doubt = doubt(frame, detection, calibration)
    return sighting


def _lift(frame, detection, calibration):
    if frame.points is not None:
        position = locate(frame.points, detection.box, calibration, frame.pose)
        if position:
            distance = math.dist(position, frame.pose[:2])
            return Sighting(
                detection, position, distance, height=_box_height(detection.box, calibration, distance)
            )
    depth = getattr(frame, "depth", None)
    distance = None
    if depth is not None:
        depth = np.asarray(depth, dtype=float)
        found = None
        if detection.outline:
            plane = frame_floor(frame, depth, calibration)
            found = object_points(depth, detection.outline, calibration, detection.kind, floor=plane)
            detection.depth_points = found  # the survey's object voxels use the same points
            if found.lying:
                # No height: a lying ladder's box height is its length foreshortened, not its size.
                cells, centre = _cells(found.points, calibration, frame.pose)
                zband = (round(-plane[2], 3), round(found.top - plane[2], 3))
                return Sighting(detection, centre, found.range, cells=cells, zband=zband, lying=True)
            distance = found.range
        distance = distance or _depth_range(depth, detection.box)
        if found is not None and len(found) and distance:
            cells, centre = _cells(found.points, calibration, frame.pose)
            # The middle of the visible surface, not a point along the box's centre ray.
            return Sighting(
                detection,
                centre,
                distance,
                height=_box_height(detection.box, calibration, distance),
                cells=cells,
                zband=_zband(detection.box, calibration, distance),
            )
    if distance:
        return Sighting(
            detection,
            _along_bearing(frame, detection.box, calibration, distance),
            distance,
            height=_box_height(detection.box, calibration, distance),
        )
    return Sighting(
        detection, _along_bearing(frame, detection.box, calibration, ASSUMED_RANGE), ASSUMED_RANGE, True
    )
