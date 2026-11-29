"""Which part of a ladder answers which row of the form, and where the robot must stand to see it.

The B2's colour camera is fixed to the body: it cannot tilt, so the robot chooses only where it stands
and which way it faces. From range d a level camera at height h sees heights h - d*t .. h + d*t
(t = tan of half the vertical field of view), at fy / slant range pixels per metre. A part is a
height band of the ladder; the planner puts the robot as close as the band still fits the image,
which is the most detail the camera can give that part. Where that is less than a row needs
(`form.py`: feet on the floor are never sharper than about 400 px/m from 0.89 m up), the row stays
open: that is the camera's ceiling, not something a better model or prompt can lift.

The vision model may name parts it could not see (`PART_NAMES`); only this module turns that into
a place to stand. Nothing here moves the robot: requests go to whichever navigator the caller has.
"""

import math
import os
from dataclasses import dataclass, replace

import numpy as np

from ..protocol import form
from .types import SIDE_STEP, ViewRequest

# Simulation choice, not a hardware measurement: the ladderworld B2 rig (b2_patrol_v1.yaml), base
# 0.534 m over the floor standing (main4 trajectory median) + head_link 0.351 m, pitched 0.8 deg down,
# colour camera 1280x720 with fy 643.6 px.
CAMERA_HEIGHT = 0.885
CAMERA_PITCH = math.radians(0.8)
MIN_STANDOFF = 0.5  # metres: closer than this the ladder fills more than the frame and the body nears it
MARGIN = 0.9  # share of the half field of view a band may use (keeps it off the image edge)
CAMERA_FORWARD = 0.34  # metres the camera sits ahead of the base the goal positions (rig head_link x)
CELL = 0.1  # metres per footprint cell (lift.CELL)


@dataclass(frozen=True)
class Camera:
    """Pinhole and mounting parameters of the inspection camera used to plan part views."""

    fy: float = 643.64
    cy: float = 359.5
    height_px: int = 720
    height: float = CAMERA_HEIGHT  # metres over the floor
    pitch: float = CAMERA_PITCH  # radians, positive = looking down
    forward: float = CAMERA_FORWARD  # metres ahead of the base pose a goal positions
    default_extent: float = 0.3  # metres centre to near face when the footprint is not known

    @classmethod
    def from_env(cls, fy=None, cy=None, height_px=None):
        """Defaults, the calibration's focal length and centre where known, ULTRON_CAMERA_HEIGHT /
        ULTRON_CAMERA_PITCH_DEG (simulation choices until measured on the robot) where set."""
        camera = cls()
        changes = {k: v for k, v in (("fy", fy), ("cy", cy), ("height_px", height_px)) if v}
        if os.environ.get("ULTRON_CAMERA_HEIGHT"):
            changes["height"] = float(os.environ["ULTRON_CAMERA_HEIGHT"])
        if os.environ.get("ULTRON_CAMERA_PITCH_DEG"):
            changes["pitch"] = math.radians(float(os.environ["ULTRON_CAMERA_PITCH_DEG"]))
        return replace(camera, **changes)

    @property
    def half_fov(self):
        return math.atan2(self.height_px / 2, self.fy)

    def row(self, z, distance):
        """Image row (pixels) of height z at horizontal range `distance`."""
        return self.cy + self.fy * math.tan(math.atan2(self.height - z, max(distance, 1e-3)) - self.pitch)

    def nearest(self, z0, z1):
        """Closest range at which the band z0..z1 fits the image (with MARGIN)."""
        t_down = math.tan(MARGIN * self.half_fov + self.pitch)
        t_up = math.tan(MARGIN * self.half_fov - self.pitch)
        return max(MIN_STANDOFF, (self.height - z0) / t_down, (z1 - self.height) / t_up)

    def detail(self, z, distance):
        """Pixels per metre on something at height z and horizontal range `distance`."""
        return self.fy / math.hypot(distance, self.height - z)


@dataclass(frozen=True)
class Part:
    """A height band of a ladder (feet, lower, middle, top) and the form rows it answers."""

    name: str
    english: str
    low: float  # band, metres over the floor (fractions of the ladder's height where `relative`)
    high: float
    criteria: tuple  # form rows this part answers
    relative: bool = False
    lying: bool = False  # the part of a ladder lying on the floor

    def band(self, ladder_height):
        if not self.relative:
            return self.low, min(self.high, ladder_height)
        return self.low * ladder_height, self.high * ladder_height


RAILS = ("1.1", "1.2", "1.3", "1.4", "1.5")
RUNGS = ("2.1", "2.2", "2.3", "2.4", "2.5")
SPREADER = ("3.1", "3.2", "3.3")
FITTINGS = ("4.1", "4.2", "4.3", "4.4", "4.5")
FEET = ("5.1", "5.2", "5.3")

# A standing ladder, bottom to top. Bands overlap so a part is never lost between two views; their
# heights are chosen for the camera (above): the middle band fits one view from about 0.65 m.
STANDING = (
    Part("feet", "feet / caps on the floor", 0.0, 0.2, FEET),
    Part("lower", "lower rails, rungs, spreader", 0.15, 0.7, RAILS + RUNGS + SPREADER + FITTINGS + ("6.1",)),
    Part(
        "middle",
        "middle rails, rungs, spreader, label",
        0.6,
        1.25,
        RAILS + RUNGS + SPREADER + FITTINGS + ("7.1",),
    ),
    Part("upper", "upper rails and rungs", 1.15, 1.9, RAILS + RUNGS + FITTINGS),
    Part("top", "top cap, hinge, platform", 1.8, 9.0, RAILS + RUNGS + FITTINGS),
)
# Which part view to ask first when the budget is short: the middle band is the only one a condition row
# (form.CONDITION) can be judged from, then the feet, the rest by height.
PRIORITY = ("middle", "feet", "lower", "lying", "upper", "top")
MAX_PLAN_RANGE = 3.0  # metres: a band that only fits from further is left to the overview frames
LYING = (
    Part(
        "lying",
        "whole ladder lying on the floor",
        0.0,
        0.15,
        RAILS + RUNGS + FEET + ("6.1", "7.1"),
        lying=True,
    ),
)
LABEL = Part("label", "type label and inspection sticker", 0.0, 0.0, ("7.1",))
PART_NAMES = tuple(p.name for p in STANDING + LYING) + (LABEL.name,)
DEFAULT_HEIGHT = 2.0  # metres, a ladder whose height was never measured
MAX_PART_VIEWS = 4  # part close-ups asked per ladder before its first read (bounded drive)


def ladder_height(site_object):
    """Height of the ladder over the floor in metres, from its mean height band, else DEFAULT_HEIGHT."""
    zband = getattr(site_object, "zband", None)
    if zband and len(zband) == 2 and zband[1] > zband[0]:
        return max(0.2, float(zband[1] - zband[0]))
    return DEFAULT_HEIGHT


def is_lying(site_object, sightings_lying=None):
    """Lying flat on the floor: as told, else the object's own `lying` flag where the survey keeps one
    (hook: the per-sighting `Sighting.lying` vote is not stored on SiteObject yet), else a height band
    under 0.35 m."""
    if sightings_lying is not None:
        return sightings_lying
    if isinstance(getattr(site_object, "lying", None), bool):
        return site_object.lying
    zband = getattr(site_object, "zband", None)
    return bool(zband and len(zband) == 2 and zband[1] - zband[0] < 0.35)


def parts_for(site_object, lying=None):
    """The parts worth a view for this ladder, each with its band clipped to the ladder's height."""
    if is_lying(site_object, lying):
        return list(LYING)
    height = ladder_height(site_object)
    out = []
    for part in STANDING:
        low, high = part.band(height)
        if high - low >= 0.1:
            out.append(replace(part, low=low, high=min(high, height), relative=False))
    return out


def plan_range(part, camera):
    """(range, pixels per metre at the band's middle): where to stand for the most detail on the part."""
    distance = camera.nearest(part.low, part.high)
    return distance, camera.detail((part.low + part.high) / 2, distance)


def ceiling(part, camera):
    """{criterion: bool} whether this camera can give the part the detail each of its rows needs."""
    _, detail = plan_range(part, camera)
    return {c: detail >= form.BY_ID[c].detail for c in part.criteria if form.BY_ID[c].mode == form.VISUAL}


def parts_needed(open_criteria, parts):
    """Parts that could still settle one of these open rows (in the order of `parts`)."""
    wanted = set(open_criteria)
    return [p for p in parts if wanted & set(p.criteria)]


def face_sides(site_object, lying=None):
    """Viewing directions (45 degree steps) facing the ladder's broad side, best first, or [] unknown.

    The footprint's long axis is the spread of an A-frame and the lean of a leaning ladder: its rungs
    face along it. A lying ladder is seen best across its length."""
    cells = getattr(site_object, "cells", None) or {}
    if len(cells) < 6:
        return []
    points = np.array([[float(v) for v in key.split(",")] for key in cells], dtype=float)
    points -= points.mean(axis=0)
    values, vectors = np.linalg.eigh(np.cov(points.T))
    if values[1] < 1.5 * max(values[0], 1e-9):
        return []
    axis = vectors[:, 1] if not is_lying(site_object, lying) else vectors[:, 0]
    bearing = math.atan2(axis[1], axis[0])
    sides = []
    for b in (bearing, bearing + math.pi):
        side = int(round(b / SIDE_STEP)) % 8
        if side not in sides:
            sides.append(side)
    return sides


def frame_sees(part, camera, distance, box_rows=None, need=None):
    """Whether a frame taken from `distance` shows this part whole and, given `need` px/m, sharp enough.
    `box_rows` (top, bottom pixels) limits it to where the object is in that frame."""
    if distance is None:
        return False
    top, bottom = camera.row(part.high, distance), camera.row(part.low, distance)
    if top < 0 or bottom > camera.height_px:
        return False
    if box_rows and (min(bottom, box_rows[1]) - max(top, box_rows[0])) < 0.6 * (bottom - top):
        return False
    return need is None or camera.detail((part.low + part.high) / 2, distance) >= need


LABEL_STANDOFF = 0.35  # metres camera to label at the closest (the catalog's detail view starts at 0.3 m)


def height_in_frame(camera, distance, row):
    """Height over the floor of what image row `row` (pixels) shows at horizontal range `distance`."""
    return camera.height - distance * math.tan(math.atan2(row - camera.cy, camera.fy) + camera.pitch)


def label_request(site_object, side, z, camera, is_free=None, exclude=(), keyframes=()):
    """A view close enough to read a label seen at height `z` from `side` (form.READING px/m), or None:
    when no standable range both resolves it and keeps it in the image, or a keyframe already does."""
    reach = camera.fy / form.READING
    dz = abs(camera.height - z)
    if dz >= reach or ("part:label", side) in exclude:
        return None
    distance = 0.95 * math.sqrt(reach**2 - dz**2)
    t = math.tan(MARGIN * camera.half_fov - (camera.pitch if z > camera.height else -camera.pitch))
    if distance < LABEL_STANDOFF or dz > distance * t:
        return None
    if any(k.side == side and k.distance and camera.detail(z, k.distance) >= form.READING for k in keyframes):
        return None
    goal = _goal(
        site_object,
        side,
        distance,
        "part:label",
        camera=camera,
        reason=f"part label: read the label seen at {z:.2f} m from {distance:.2f} m "
        f"(~{camera.detail(z, distance):.0f} px/m)",
    )
    return goal if is_free is None or is_free(goal.x, goal.y) else None


def extent(site_object, side, default=0.3):
    """Metres from the object's position to its footprint's edge facing `side`: ranges are planned to
    the near face, as keyframe distances are measured, not to the centre of a 1.2 m wide A-frame."""
    cells = getattr(site_object, "cells", None) or {}
    if not cells or site_object.position is None:
        return default
    direction = np.array([math.cos(side * SIDE_STEP), math.sin(side * SIDE_STEP)])
    repeated = {
        key: n for key, n in cells.items() if n >= 2
    } or cells  # a stray single sighting is not the face
    points = (np.array([[float(v) for v in key.split(",")] for key in repeated]) + 0.5) * CELL
    reach = (points - np.asarray(site_object.position[:2], float)) @ direction
    return max(0.0, float(np.percentile(reach, 95)) + CELL / 2)


def _goal(site_object, side, distance, view, reason, camera):
    """Base pose that puts the camera `distance` from the near face, facing the object."""
    distance = distance + extent(site_object, side, camera.default_extent) + camera.forward
    x = site_object.position[0] + distance * math.cos(side * SIDE_STEP)
    y = site_object.position[1] + distance * math.sin(side * SIDE_STEP)
    yaw = math.atan2(site_object.position[1] - y, site_object.position[0] - x)
    return ViewRequest(site_object.id, view, side, round(x, 2), round(y, 2), round(yaw, 3), reason)


def part_requests(
    site_object, keyframes, camera=None, is_free=None, exclude=(), only=None, lying=None, limit=6, faces=1
):
    """View requests for the parts no keyframe shows well yet, most useful first, at most `limit`.

    A keyframe shows a part when the band fits its frame and it is within 80 % of the detail the
    planned view would give. `only` restricts to these part names (the replan after a read), `exclude`
    holds (view, side) pairs already tried. The view name is "part:<name>"; the keyframe store files
    the frame by its range as usual. A part is wanted from `faces` sides (the broad side first; the
    replan asks both, A-frames have rungs on both); a side tried in vain passes to the next. Without a
    known footprint the sides already seen are used."""
    if site_object.position is None:
        return []
    camera = camera or Camera()
    seen_sides = sorted({k.side for k in keyframes if k.side is not None})
    sides = face_sides(site_object, lying) or seen_sides
    if not sides:
        return []
    order = []
    for side in sides[:2] + [(f + d) % 8 for f in sides[:2] for d in (1, -1)]:
        if side not in order:
            order.append(side)  # the broad sides first, then 45 degrees off them when those are blocked
    requests = []
    for part in sorted(parts_for(site_object, lying), key=lambda p: PRIORITY.index(p.name)):
        if only is not None and part.name not in only:
            continue
        distance, detail = plan_range(part, camera)
        if distance > MAX_PLAN_RANGE:
            continue
        need = 0.8 * detail
        done = {
            k.side
            for k in keyframes
            if k.side is not None
            and frame_sees(
                part,
                camera,
                k.distance,
                (k.box[1] * camera.height_px / 1000, k.box[3] * camera.height_px / 1000),
                need,
            )
        }
        wanted = faces - len(done)
        for side in order:
            if wanted <= 0:
                break
            if side in done or ("part:" + part.name, side) in exclude:
                continue
            for stand in (distance, distance + 0.15, distance + 0.3):
                goal = _goal(
                    site_object,
                    side,
                    stand,
                    "part:" + part.name,
                    camera=camera,
                    reason=f"part {part.name}: {part.english} from {stand:.2f} m "
                    f"(~{camera.detail((part.low + part.high) / 2, stand):.0f} px/m)",
                )
                if is_free is None or is_free(goal.x, goal.y):
                    requests.append(goal)
                    wanted -= 1
                    break
            if len(requests) >= limit:
                return requests
    return requests
