"""The 3D points of one detected object from an aligned depth image.

`object_points(depth, outline, calibration, kind)` turns a detection's outline (or box) and the
depth image registered to the colour camera into a clean point set of that object in the camera's
optical frame (x right, y down, z forward, metres), with a weight per point, the object's robust
range and a reason when the result is empty or degraded. lift.py and the object map build on it.

numpy and OpenCV only: it runs on the robot's CPU next to SLAM and Nav2.
"""
import math

import numpy as np
from PIL import Image, ImageDraw

from .catalog import KINDS
from ..protocol.lidar import MIN_POINTS, MIN_RANGE

# Inside a ladder's outline most pixels may be background seen between rails and rungs (seen 10 m
# away the rails are a pixel or two wide: on the simulated yard a quarter of the outline is ladder).
# The object is a dense peak of the depths: NEAR_SHARE of them within +-WINDOW of one range. Of
# such peaks the nearest is taken that reaches across the outline (the detector drew the outline
# around the object), as background seen through the object does too; something smaller in front,
# caught by a sloppy outline, does not.
NEAR_SHARE = 0.15   # of the outline's pixels
WINDOW = 0.1        # share of the range: depth spread of an object, and coarser depth further away
SPAN = 0.7          # share of the widest-reaching peak's rows and columns a peak must reach
# A mask that takes in floor (the object's shadow, the ground around its feet) gives depths from
# the camera to the object and beyond. The floor is found as a plane in the lower half of each
# depth image and left out.
FLOOR_BAND = 0.08   # metres above the floor plane still taken as floor
FLOOR_FIT = 0.03    # metres from the plane that a floor pixel lies within
FLOOR_TILT = 0.2    # largest slope of the floor seen from the camera (about 11 degrees of pitch or roll)
FLOOR_SHARE = 0.2   # of the lower half's pixels that must lie on it
COLUMN_BAND = 0.25  # metres: per image column, pixels this far behind the nearest one are background seen through gaps
# A ladder lying on the floor is a strip 5-15 cm high. FLOOR_BAND removes most of it, its box height
# is its length foreshortened (the size check rejects it), and per image column its far end lies
# far behind its near end (COLUMN_BAND would keep 25 cm of a ladder pointing away). For kinds that
# may lie (catalog `lying`), a mask below the horizon with (almost) nothing measured higher than
# LYING_TOP above the floor lies flat. Its footprint is where the mask's rays meet a plane LYING_RAY
# above the floor: that needs the floor plane, not depth on thin, shiny rails or blurred by stereo.
LYING_TOP = 0.4     # metres above the floor: a ladder flat on the floor stays far below this ...
LYING_HIGH = 0.1    # ... share of the mask's pixels allowed above it (or above the horizon)
LYING_RAY = 0.05    # metres above the floor the rays are cut at: about half a rail's height
LYING_FAR = 10.0    # metres: rays meeting the floor further away graze it, too coarse to place
# Floor pixels about the fitted plane on the hall recording (71 frames): sd 0.9 cm at 1-2 m, 1.4 cm
# at 2-3 m, 2.6 cm at 4-6 m, mode +0.5 cm out to 8 m.
RAISED = 0.04       # metres over the floor plane: the object, not the floor
NEARER = 0.8        # share of a ray's floor range: a pixel measured nearer is something in front (a wall past its end)



def _camera_points(depth, calibration, rows, columns):
    """(x, y, z) in the colour camera (x right, y down) of depth pixels at `rows`, `columns`."""
    z = depth[rows, columns]
    u = (columns + 0.5) * calibration.width / depth.shape[1]
    v = (rows + 0.5) * calibration.height / depth.shape[0]
    return (u - calibration.cx) / calibration.fx * z, (v - calibration.cy) / calibration.fy * z, z


def floor_plane(depth, calibration, tries=60):
    """(a, b, c): the floor at y = a*x + b*z + c in the camera (y down, c its height), or None."""
    height, width = depth.shape
    rows, columns = (g.ravel() for g in np.mgrid[height // 2:height:4, 0:width:4])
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
        reach = min(len(np.unique(rows[inside])) / len(np.unique(rows)),
                    len(np.unique(columns[inside])) / len(np.unique(columns)))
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


