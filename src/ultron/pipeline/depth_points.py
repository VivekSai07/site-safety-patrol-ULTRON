"""The 3D points of one detected object from an aligned depth image.

`object_points(depth, outline, calibration, kind)` turns a detection's outline (or box) and the
depth image registered to the colour camera into a clean point set of that object in the camera's
optical frame (x right, y down, z forward, metres), with a weight per point, the object's robust
range and a reason when the result is empty or degraded. lift.py and the object map build on it.

numpy and OpenCV only: it runs on the robot's CPU next to SLAM and Nav2.
"""

import functools
import math
import os
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw

from ..protocol.lidar import MIN_POINTS, MIN_RANGE
from .catalog import KINDS

# Inside a ladder's outline most pixels may be background seen between rails and rungs (seen 10 m
# away the rails are a pixel or two wide: on the simulated yard a quarter of the outline is ladder).
# The object is a dense peak of the depths: NEAR_SHARE of them within +-WINDOW of one range. Of
# such peaks the nearest is taken that reaches across the outline (the detector drew the outline
# around the object), as background seen through the object does too; something smaller in front,
# caught by a sloppy outline, does not.
NEAR_SHARE = 0.15  # of the outline's pixels
WINDOW = 0.1  # share of the range: depth spread of an object, and coarser depth further away
SPAN = 0.7  # share of the widest-reaching peak's rows and columns a peak must reach
# A mask that takes in floor (the object's shadow, the ground around its feet) gives depths from
# the camera to the object and beyond. The floor is found as a plane in the lower half of each
# depth image and left out.
FLOOR_BAND = 0.08  # metres above the floor plane still taken as floor
FLOOR_FIT = 0.03  # metres from the plane that a floor pixel lies within
FLOOR_TILT = 0.2  # largest slope of the floor seen from the camera (about 11 degrees of pitch or roll)
FLOOR_SHARE = 0.2  # of the lower half's pixels that must lie on it
COLUMN_BAND = (
    0.25  # metres: per image column, pixels this far behind the nearest one are background seen through gaps
)
# A ladder lying on the floor is a strip 5-15 cm high. FLOOR_BAND removes most of it, its box height
# is its length foreshortened (the size check rejects it), and per image column its far end lies
# far behind its near end (COLUMN_BAND would keep 25 cm of a ladder pointing away). For kinds that
# may lie (catalog `lying`), a mask below the horizon with (almost) nothing measured higher than
# LYING_TOP above the floor lies flat. Its footprint is where the mask's rays meet a plane LYING_RAY
# above the floor: that needs the floor plane, not depth on thin, shiny rails or blurred by stereo.
LYING_TOP = 0.4  # metres above the floor: a ladder flat on the floor stays far below this ...
LYING_HIGH = 0.1  # ... share of the mask's pixels allowed above it (or above the horizon)
LYING_RAY = 0.05  # metres above the floor the rays are cut at: about half a rail's height
LYING_FAR = 10.0  # metres: rays meeting the floor further away graze it, too coarse to place
# Floor pixels about the fitted plane on the hall recording (71 frames): sd 0.9 cm at 1-2 m, 1.4 cm
# at 2-3 m, 2.6 cm at 4-6 m, mode +0.5 cm out to 8 m.
RAISED = 0.04  # metres over the floor plane: the object, not the floor
NEARER = (
    0.8  # share of a ray's floor range: a pixel measured nearer is something in front (a wall past its end)
)


def _camera_points(depth, calibration, rows, columns):
    """(x, y, z) in the colour camera (x right, y down) of depth pixels at `rows`, `columns`."""
    z = depth[rows, columns]
    u = (columns + 0.5) * calibration.width / depth.shape[1]
    v = (rows + 0.5) * calibration.height / depth.shape[0]
    return (u - calibration.cx) / calibration.fx * z, (v - calibration.cy) / calibration.fy * z, z


def floor_plane(depth, calibration, tries=60):
    """(a, b, c): the floor at y = a*x + b*z + c in the camera (y down, c its height), or None."""
    height, width = depth.shape
    rows, columns = (g.ravel() for g in np.mgrid[height // 2 : height : 4, 0:width:4])
    valid = np.isfinite(depth[rows, columns]) & (depth[rows, columns] > MIN_RANGE)
    if valid.sum() < 50:
        return None
    x, y, z = _camera_points(depth, calibration, rows[valid], columns[valid])
    design = np.stack([x, z, np.ones_like(z)], axis=1)
    random = np.random.default_rng(0)
    best = None
    for _ in range(tries):
        pick = random.choice(len(z), 3, replace=False)
        try:
            a, b, c = np.linalg.solve(design[pick], y[pick])
        except np.linalg.LinAlgError:
            continue
        if abs(a) > FLOOR_TILT or abs(b) > FLOOR_TILT or c <= 0.1:
            continue
        inliers = np.abs(design @ (a, b, c) - y) < FLOOR_FIT
        if best is None or inliers.sum() > best.sum():
            best = inliers
    if best is None or best.sum() < FLOOR_SHARE * len(z):
        return None
    return tuple(np.linalg.lstsq(design[best], y[best], rcond=None)[0])


def _mask(shape, outline):
    height, width = shape
    mask = Image.new("1", (width, height))
    ImageDraw.Draw(mask).polygon([(x * width / 1000, y * height / 1000) for x, y in outline], fill=1)
    return np.asarray(mask, dtype=bool)


def _mask_patch(shape, outline, margin=1):
    """(row0, column0, mask) of a polygon (thousandths) rasterised like `_mask`, but only over its
    bounding box plus `margin` pixels (clipped to the image); None when nothing of it is inside."""
    height, width = shape
    xs = [x * width / 1000 for x, _ in outline]
    ys = [y * height / 1000 for _, y in outline]
    c0, c1 = max(int(math.floor(min(xs))) - margin, 0), min(int(math.ceil(max(xs))) + margin + 1, width)
    r0, r1 = max(int(math.floor(min(ys))) - margin, 0), min(int(math.ceil(max(ys))) + margin + 1, height)
    if c1 <= c0 or r1 <= r0:
        return None
    mask = Image.new("1", (c1 - c0, r1 - r0))
    ImageDraw.Draw(mask).polygon([(x - c0, y - r0) for x, y in zip(xs, ys)], fill=1)
    mask = np.asarray(mask, dtype=bool)
    return (r0, c0, mask) if mask.any() else None


def _outline_range(depth, outline, keep=None):
    """Range to the object from the depth pixels inside its outline (and `keep`): the median of
    the depths around the nearest dense range that reaches across the outline."""
    mask = _mask(depth.shape, outline) & np.isfinite(depth) & (depth > MIN_RANGE)
    rows, columns = np.nonzero(mask if keep is None else mask & keep)
    if rows.size < MIN_POINTS:
        return None
    depths = depth[rows, columns]
    peaks = []  # (nearest depth, reach, pixels)
    for low, high in _peaks(depths):
        inside = (depths >= low) & (depths < high)
        reach = min(
            len(np.unique(rows[inside])) / len(np.unique(rows)),
            len(np.unique(columns[inside])) / len(np.unique(columns)),
        )
        peaks.append((low, reach, depths[inside]))
    widest = max(reach for _, reach, _ in peaks)
    return float(np.median(min((p for p in peaks if p[1] >= SPAN * widest), key=lambda p: p[0])[2]))


def _peaks(depths, share=NEAR_SHARE):
    """(low, high) depth windows (+-WINDOW, relative) around each dense peak of `depths`; the
    densest one when none holds `share` of them."""
    logs = np.log(depths)
    width = WINDOW / 5
    bins = ((logs - logs.min()) / width).astype(int)
    mass = np.convolve(np.bincount(bins), np.ones(11, dtype=int), "same")  # +-5 bins: +-WINDOW
    top = (mass >= np.append(0, mass[:-1])) & (mass >= np.append(mass[1:], 0))
    found = np.nonzero(top & (mass >= share * depths.size))[0]
    found = found if found.size else [int(np.argmax(mass))]
    return [(math.exp(logs.min() + (i - 5) * width), math.exp(logs.min() + (i + 6) * width)) for i in found]


# ------------------------------------------------------------------------------------------------
# object_points: the object's own depth pixels, lifted to 3D.
#
# Measured on the hall recording against the lidar (scripts/depth_eval.py, docs/DEPTH_POINTS.md):
# registered D455 depth scatters about the lidar by a MAD of 1.7 cm at 1-2 m, 3.7 cm at 2-3 m,
# 6-7 cm at 3-5 m, 15 cm at 5-6 m, 24 cm at 6-8 m and 40 cm at 8-12 m (about 0.8 cm * z^1.7),
# and reads 1-2 % long past 3 m. Past about 4 m one pixel is coarser than a 10 cm voxel.
MAX_RANGE = 10.0  # metres: further depth is too coarse to place anything (MAD 40 cm)
NOISE_A, NOISE_POWER = 0.008, 1.7  # depth noise (MAD, metres) = NOISE_A * z ** NOISE_POWER
NOISE_REF = 0.05  # metres: a point with this much depth noise gets weight 1/2
EDGE_GAP = 0.05  # metres, and EDGE_SHARE of the range: depth steps between neighbours larger than
EDGE_SHARE = 0.03  # this are edges: a pixel with a nearer AND a farther neighbour is a flying pixel
# On ladders (thin, shiny aluminium) the D455 reads long, increasingly with range: against the
# lidar, along the same ray (after the metric's own offset, measured on the lidar's points), about
# -4 cm at 1-3 m, +5 cm at 3-4 m, +13 cm at 4-5 m and +26 cm at 5-6 m on both real recordings
# (walls read only +5 to +9 cm at 4-6 m). Stereo matching on a rail one or two pixels wide takes in
# the background behind it. Points of THIN_KINDS are pulled in by range_bias * z^3, range_bias a
# property of the depth camera: the calibration's `range_bias` attribute (set from
# config/robot/camera_mount.json by `apply_camera_config`), 0 when absent (simulated depth).
RANGE_BIAS = 0.0013  # 1/m^2 on the robot's D455: fitted on the hall recording (see docs/DEPTH_POINTS.md)
THIN_KINDS = ("ladder",)  # kinds made of thin bars; solid objects read nearly right
PLANE_RAY_WEIGHT = 0.3  # weight of a lying object's points taken from the floor plane, not measured
# Choosing the object's depth peak: a thin ladder seen at range may be 5-15 % of its outline's
# pixels, and a mask that spills past the object makes background reach wider than the object.
OBJECT_SHARE = 0.05  # of the outline's usable pixels a peak must hold (lift's outline range: NEAR_SHARE)
OBJECT_SPAN = 0.5  # share of the widest-reaching peak's rows and columns it must reach (lift: SPAN)
# A mask that spills past the object has image columns that see only background: their nearest
# pixel is the wall, so the per-column band keeps it. Columns are kept only when their nearest
# pixel joins up with the object's: starting from columns whose nearest pixel is in the object's
# peak, neighbouring columns (gaps of up to COLUMN_GAP columns) join while their nearest pixels
# differ by no more than COLUMN_STEP (and COLUMN_STEP_SHARE of the range).
COLUMN_GAP = 3
COLUMN_STEP = 0.15
COLUMN_STEP_SHARE = 0.05


class DepthPoints:
    """3D points of one object in the camera's optical frame (x right, y down, z forward, metres).

    points (N, 3) float32; weights (N,) float32 in (0, 1], the confidence of each point; range:
    the object's robust range in metres (median depth of its points), None when unknown;
    reason: "" when the points are measured and clean, else why they are empty or degraded;
    lying: the object lies flat on the floor (points from the floor plane, see `object_points`).
    rows, columns: the depth pixels the points come from (for footprints and pictures)."""

    __slots__ = ("points", "weights", "range", "reason", "lying", "rows", "columns", "top")

    def __init__(
        self, points=None, weights=None, range=None, reason="", lying=False, rows=None, columns=None
    ):
        self.top = None  # lying: 95th percentile height of the measured pixels over the floor
        self.points = np.zeros((0, 3), np.float32) if points is None else np.asarray(points, np.float32)
        self.weights = (
            np.zeros(len(self.points), np.float32) if weights is None else np.asarray(weights, np.float32)
        )
        self.range, self.reason, self.lying = range, reason, lying
        empty = np.zeros(0, int)
        self.rows = empty if rows is None else rows
        self.columns = empty if columns is None else columns

    def __len__(self):
        return len(self.points)

    def __repr__(self):
        return (
            f"DepthPoints({len(self)} points, range={self.range}, reason={self.reason!r}, lying={self.lying})"
        )


def as_polygon(outline):
    """(polygon in thousandths, is_box): a detection outline [[x, y], ...] or a box [x0, y0, x1, y1]."""
    if outline is None or len(outline) == 0:
        return None, False
    if len(outline) == 4 and np.ndim(outline[0]) == 0:
        x0, y0, x1, y1 = outline
        return [[x0, y0], [x1, y0], [x1, y1], [x0, y1]], True
    return [list(p) for p in outline], False


def depth_noise(z):
    """Depth noise (MAD, metres) at range z on the robot's D455."""
    return NOISE_A * np.asarray(z, dtype=float) ** NOISE_POWER


def _shifted(a, dy, dx, fill):
    """`a` moved by (dy, dx) pixels, `fill` where nothing moved in."""
    out = np.full_like(a, fill)
    h, w = a.shape
    out[max(dy, 0) : h + min(dy, 0), max(dx, 0) : w + min(dx, 0)] = a[
        max(-dy, 0) : h - max(dy, 0), max(-dx, 0) : w - max(dx, 0)
    ]
    return out


NEIGHBOURS = ((-1, -1), (-1, 0), (-1, 1), (0, -1), (0, 1), (1, -1), (1, 0), (1, 1))


def edge_pixels(z):
    """(flying, agreeing) for a depth patch `z` (NaN where unmeasured): flying pixels lie between a
    nearer and a farther neighbour (stereo mixes foreground and background at edges); agreeing
    counts the 8-neighbours within the edge gap. A 1-pixel rail or rung has a farther neighbour on
    both sides but no nearer one, and two agreeing neighbours along it, so it stays."""
    gap = np.maximum(EDGE_GAP, EDGE_SHARE * np.nan_to_num(z, nan=0.0))
    nearer = np.zeros(z.shape, bool)
    farther = np.zeros(z.shape, bool)
    agreeing = np.zeros(z.shape, np.int8)
    with np.errstate(invalid="ignore"):
        for dy, dx in NEIGHBOURS:
            n = _shifted(z, dy, dx, np.nan)
            nearer |= n < z - gap
            farther |= n > z + gap
            agreeing += np.abs(n - z) <= gap
    return nearer & farther, agreeing


def floor_height(depth, calibration, plane, rows, columns):
    """Height over the floor plane (a, b, c) of the depth pixels at rows, columns (metres)."""
    x, y, z = _camera_points(depth, calibration, rows, columns)
    a, b, c = plane
    return a * x + b * z + c - y


def _choose_peak(depths, rows, columns, share=OBJECT_SHARE, span=OBJECT_SPAN):
    """(range, low, high) of the nearest dense depth peak that reaches across the outline: the
    rule of lift's outline range (NEAR_SHARE, SPAN) with the thresholds above. Something in front
    of the object that crosses its whole outline (a nearer ladder's leg) wins: see DEPTH_POINTS.md."""
    peaks = []
    all_rows, all_columns = len(np.unique(rows)), len(np.unique(columns))
    for low, high in _peaks(depths, share):
        here = (depths >= low) & (depths < high)
        reach = min(len(np.unique(rows[here])) / all_rows, len(np.unique(columns[here])) / all_columns)
        peaks.append((low, high, reach, depths[here]))
    widest = max(p[2] for p in peaks)
    low, high, _, here = min((p for p in peaks if p[2] >= span * widest), key=lambda p: p[0])
    return float(np.median(here)), low, high


def _joined_columns(columns, fronts, low, high, distance):
    """Which image columns (sorted, with their nearest depth `fronts`) join up with the object:
    seeded by fronts inside the peak [low, high], grown to neighbours (see COLUMN_GAP, COLUMN_STEP)."""
    joined = (fronts >= low) & (fronts < high)
    if joined.sum() < 3:  # the peak was what is seen through a thin object: start from what is nearer
        joined = fronts < high
    step = max(COLUMN_STEP, COLUMN_STEP_SHARE * distance)
    for order in (range(len(columns)), range(len(columns) - 1, -1, -1)):
        last = None
        for i in order:
            if joined[i]:
                last = i
            elif (
                last is not None
                and abs(columns[i] - columns[last]) <= COLUMN_GAP + 1
                and abs(fronts[i] - fronts[last]) <= step
            ):
                joined[i] = True
                last = i
    return joined


def _weights(z, agreeing):
    """Per point confidence: depth noise at its range, halved for a point no neighbour agrees with."""
    noise = depth_noise(z)
    return (1.0 / (1.0 + (noise / NOISE_REF) ** 2)) * np.where(
        agreeing >= 2, 1.0, np.where(agreeing == 1, 0.75, 0.5)
    )


def object_points(depth, outline, calibration, kind="ladder", floor="auto", range_bias=None):
    """The object's own points from the aligned depth image (see `DepthPoints`).

    depth: HxW metres registered to the colour camera (any resolution; 0, NaN or inf = unmeasured).
    outline: the detection's outline [[x, y], ...] in thousandths of the image, or its box
    [x0, y0, x1, y1] (then reason says "box only": more background gets in). calibration: the
    colour camera (`protocol.lidar.Calibration`). kind: catalog kind (its extent, whether it may lie).
    floor: the floor plane (a, b, c) of this depth image (`floor_plane`), None for none, or "auto"
    to fit it here (a few ms; lift.py fits it once per frame and passes it). range_bias: the depth
    camera's long reading on thin structures (see RANGE_BIAS), default calibration.range_bias for
    THIN_KINDS, else 0.

    Steps: unmeasured, too far (MAX_RANGE) and floor pixels (FLOOR_BAND over the plane) go; flying
    pixels between a nearer and a farther neighbour go; the object's range is the nearest dense
    depth peak reaching across the outline; its points are the pixels no more than the kind's extent
    from that range and, per image column, no more than COLUMN_BAND behind the column's nearest
    pixel (background seen through the gaps of a ladder is further behind). A kind that may lie and
    whose outline holds nothing high over the floor lies flat: its points are where the outline's
    rays meet a plane LYING_RAY over the floor, scaled to the measured depth (see `lying_rays`).
    """
    polygon, is_box = as_polygon(outline)
    if polygon is None:
        return DepthPoints(reason="no outline")
    depth = np.asarray(depth, dtype=np.float32)
    # Work on the outline's bounding box (plus a pixel for the neighbour tests): cheap at any image size.
    found = _mask_patch(depth.shape, polygon)
    if found is None:
        return DepthPoints(reason="outline outside the image")
    pr0, pc0, inside = found
    pr1, pc1 = pr0 + inside.shape[0], pc0 + inside.shape[1]
    patch = depth[pr0:pr1, pc0:pc1]
    with np.errstate(invalid="ignore"):
        measured = np.isfinite(patch) & (patch > MIN_RANGE)
    if (measured & inside).sum() < MIN_POINTS:
        return DepthPoints(reason="no depth")
    plane = floor_plane(depth, calibration) if isinstance(floor, str) else floor
    if plane is not None and KINDS[kind].lying:
        rows, columns = np.nonzero(inside)
        flat = lying_rays(depth, (rows + pr0, columns + pc0), calibration, plane)
        if flat is not None:
            return flat
    z = np.where(measured, patch, np.nan)
    flying, agreeing = edge_pixels(z)
    with np.errstate(invalid="ignore"):
        keep = inside & measured & (z <= MAX_RANGE) & ~flying & (agreeing >= 1)
    if plane is not None:
        rows, columns = np.nonzero(keep)
        keep[rows, columns] = floor_height(depth, calibration, plane, rows + pr0, columns + pc0) > FLOOR_BAND
    rows, columns = np.nonzero(keep)
    if rows.size < MIN_POINTS:
        far = (inside & measured & (patch > MAX_RANGE)).sum() >= MIN_POINTS
        return DepthPoints(reason="too far" if far else "no depth off the floor")
    depths = z[rows, columns]
    distance, low, high = _choose_peak(depths, rows, columns)
    # The object: within its extent of that range ...
    near = np.abs(depths - distance) <= KINDS[kind].extent
    rows, columns, depths = rows[near], columns[near], depths[near]
    # ... and per image column, near the column's nearest pixel (the rest is seen through gaps).
    order = np.lexsort((depths, columns))
    rows, columns, depths = rows[order], columns[order], depths[order]
    unique, starts = np.unique(columns, return_index=True)
    joined = _joined_columns(unique, depths[starts], low, high, distance)
    counts = np.diff(np.append(starts, len(depths)))
    front = np.repeat(depths[starts], counts)
    near = (depths <= front + COLUMN_BAND) & np.repeat(joined, counts)
    rows, columns, depths = rows[near] + pr0, columns[near] + pc0, depths[near]
    if rows.size < MIN_POINTS:
        return DepthPoints(range=distance, reason="too few points")
    x, y, zz = _camera_points(depth, calibration, rows, columns)
    weights = _weights(zz, agreeing[rows - pr0, columns - pc0])
    if range_bias is None:
        range_bias = (getattr(calibration, "range_bias", 0.0) or 0.0) if kind in THIN_KINDS else 0.0
    scale = 1.0 - range_bias * zz**2  # thin structures read long (RANGE_BIAS)
    x, y, zz = x * scale, y * scale, zz * scale
    distance = float(np.median(zz))  # the object's range: the middle of its own points
    reasons = []
    if is_box:
        reasons.append("box only")
    if plane is None:
        reasons.append("no floor plane")
    return DepthPoints(
        np.stack([x, y, zz], axis=1), weights, distance, "; ".join(reasons), False, rows, columns
    )


def lying_rays(depth, mask, calibration, plane):  # mask: HxW bool, or (rows, columns) of its pixels
    """DepthPoints of an object lying flat on the floor, or None when the mask says otherwise.

    The mask must stay below the horizon and (almost) nothing measured in it may stand higher than
    LYING_TOP over the floor. Its points are where the mask's rays meet a plane LYING_RAY over the
    floor (grazing rays past LYING_FAR are dropped), all scaled by one factor so that the rays
    agreeing with the measured depth match it: they are the floor plane's, not measurements, and
    `reason` says so. Pixels measured raised off the floor (RAISED) are the object; without such
    pixels (stereo blurred the rails into the floor) every agreeing pixel counts, and pixels
    without depth fall back to the plane. The range is the median depth of the points. The extra
    attribute `top` is the 95th percentile height over the floor of the measured pixels."""
    a, b, c = plane
    rows, columns = mask if isinstance(mask, tuple) else np.nonzero(mask)
    if rows.size < MIN_POINTS:
        return None
    u = (columns + 0.5) * calibration.width / depth.shape[1]
    v = (rows + 0.5) * calibration.height / depth.shape[0]
    right, below = (u - calibration.cx) / calibration.fx, (v - calibration.cy) / calibration.fy
    descent = below - a * right - b  # > 0: the ray goes down to the floor
    if (descent <= 0).mean() > LYING_HIGH:
        return None  # reaches above the horizon: higher than the camera, so standing
    z = depth[rows, columns]
    with np.errstate(invalid="ignore"):
        measured = np.isfinite(z) & (z > MIN_RANGE)
    if measured.sum() < MIN_POINTS:
        return None
    with np.errstate(divide="ignore", invalid="ignore"):
        above = np.where(measured, (a * right + b - below) * z + c, np.nan)  # height over the floor
        reach = np.where(descent > 0, (c - LYING_RAY) / descent, np.inf)
    if (above[measured] > LYING_TOP).mean() > LYING_HIGH:
        return None
    # Grazing rays make the plane's range sensitive to its tilt (at 6 m, 0.5 degrees of pitch is
    # 0.4 m), so a measured depth that agrees with the plane is used instead; one that disagrees is
    # something else in the mask (a wall past its end, a leg in front). Of the pixels that agree,
    # those raised off the floor are the object: the floor a mask takes in past its far edge lies
    # up to 0.4 m behind it at 4 m.
    with np.errstate(invalid="ignore"):
        agrees = measured & (z >= NEARER * reach) & (z <= reach / NEARER)
        raised = agrees & (above >= RAISED)
    usable = (reach > MIN_RANGE) & (reach <= LYING_FAR)
    hit = usable & ((raised if (usable & raised).sum() >= MIN_POINTS else agrees) | ~measured)
    if hit.sum() < MIN_POINTS:
        return None
    # One scale for the whole mask: per pixel, floor depth is too noisy at range (sd 2.6 cm in
    # height at 4-6 m on the hall floor is about 16 cm in depth).
    if agrees.sum() >= MIN_POINTS:
        reach = reach * float(np.median(z[agrees] / reach[agrees]))
    reach = reach[hit]
    points = np.stack([right[hit] * reach, below[hit] * reach, reach], axis=1)
    weights = np.where(agrees[hit], 2 * PLANE_RAY_WEIGHT, PLANE_RAY_WEIGHT) * (
        1.0 / (1.0 + (depth_noise(reach) / NOISE_REF) ** 2)
    )
    result = DepthPoints(
        points,
        weights,
        float(np.median(reach)),
        "lying: points on the floor plane, not measured",
        True,
        rows[hit],
        columns[hit],
    )
    result.top = max(float(np.percentile(above[measured], 95)), LYING_RAY)
    return result


def camera_to_base(points, mount=None):
    """(N, 3) camera optical points in the robot base frame (x forward, y left, z up). `mount` is
    T_base_cam (`load_camera_mount`); without one the camera sits level at the base origin, which
    is what lift.py assumed before the mount was measured."""
    points = np.asarray(points, dtype=float).reshape(-1, 3)
    if mount is None:
        return np.stack([points[:, 2], -points[:, 0], -points[:, 1]], axis=1)
    mount = np.asarray(mount, dtype=float)
    return points @ mount[:3, :3].T + mount[:3, 3]


def apply_camera_config(calibration, path):
    """Attach the robot's measured camera config (config/robot/camera_mount.json) to a colour
    camera `Calibration`: `mount` (T_base_cam, used by lift) and `range_bias` (used by
    object_points). Returns the calibration. The file is read once per change (real sources call
    this on every frame)."""
    mount, bias = _camera_config(str(path), os.path.getmtime(path))
    calibration.mount = mount.copy()
    calibration.range_bias = bias
    return calibration


@functools.lru_cache(maxsize=8)
def _camera_config(path, mtime):
    import json

    with open(path) as handle:
        config = json.load(handle)
    return np.asarray(config["T_base_cam"], dtype=float).reshape(4, 4), float(
        config.get("depth_range_bias", 0.0)
    )


ROBOT_CAMERA_CONFIG = Path(__file__).resolve().parents[3] / "config" / "robot" / "camera_mount.json"


def robot_camera(calibration):
    """The real robot's camera config applied to a colour camera `Calibration` (see
    `apply_camera_config`): what real sources (recorded B2 bags, the robot's relay) call. The file is
    $ULTRON_CAMERA_CONFIG, else config/robot/camera_mount.json; "none" (or a missing file) leaves the
    calibration as it is. Simulated sources never call this."""
    path = os.environ.get("ULTRON_CAMERA_CONFIG", str(ROBOT_CAMERA_CONFIG))
    if calibration is None or not path or path.lower() == "none" or not Path(path).is_file():
        return calibration
    return apply_camera_config(calibration, path)


def load_camera_mount(path):
    """4x4 T_base_cam from a camera mount file (config/robot/camera_mount.json): maps points in the
    colour camera's optical frame to the robot base (level, on the floor under the lidar, x forward)."""
    import json

    with open(path) as handle:
        return np.asarray(json.load(handle)["T_base_cam"], dtype=float).reshape(4, 4)
