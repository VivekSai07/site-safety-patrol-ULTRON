"""What the form reader is shown of one ladder: sharp, well-exposed frames, cut into part crops at the
camera's native resolution, plus one overview for context.

Every evidence photo comes with the object's box in it (`Keyframe.box`, thousandths; the survey's
association decides which object a frame belongs to, this module only reads it). For each part
(`parts.py`) the band's image rows follow from the camera geometry at the frame's range, the columns
from the box; the crop is cut from the full-resolution frame, never from a downscaled copy. Crops are
upscaled for the model only (`Crop.view`): the pixels per metre a row is judged on stay those of the
camera (`Crop.detail`), so upscaling never makes a far photo count as a close one.

Frame quality: focus, exposure (mean level and clipped share inside the box), range and viewing angle.
Focus is the fine-scale edge energy inside the box over the same at half resolution: it falls when an
image is smeared and, unlike the plain Laplacian variance, hardly depends on range or on how much
texture the background has (main4 keyframes: 0.52-0.61 sharp at every range, 0.35-0.47 after a 7 px box
blur; the plain variance ranged 84-418 between sharp frames and dropped a sharp 0.46 m close-up). A
frame well below the object's best focus (motion blur) is dropped, as is one too dark or burnt out.
"""

import math
from dataclasses import dataclass, field

import numpy as np

from ..protocol.crops import Crop
from . import parts as P
from .types import SIDE_STEP

BLUR_SHARE = 0.78  # focus below this share of the object's best frame: motion blur, dropped
MIN_FOCUS = 0.3  # ... and below this absolute floor
MIN_SHARPNESS = 2.0  # Laplacian variance below this: a featureless region, nothing to judge
DARK, BRIGHT = 25.0, 235.0  # mean grey inside the box outside this: not usable
CLIPPED = 0.4  # share of saturated (or black) pixels inside the box above this: not usable
MIN_CROP_PX = 48  # a part band shorter than this in a frame is not cut
PER_PART = 2  # crops per part, from different sides where possible
MAX_PHOTOS = 6  # source frames a reading may use (the sheet keeps them as its photos)


@dataclass
class Quality:
    """Image quality of one keyframe crop: sharpness, exposure and whether it is usable as evidence."""

    sharpness: float  # variance of the Laplacian (kept for the record)
    brightness: float
    clipped: float
    usable: bool
    reason: str = ""
    focus: float = 0.0  # fine over half-resolution edge energy: low means smeared


@dataclass
class Plan:
    """Which keyframes and crops a form read uses, and why the others were dropped."""

    photos: list = field(default_factory=list)  # Keyframe per photo index
    frames: list = field(default_factory=list)  # Frame per photo index
    crops: list = field(default_factory=list)
    overview: int = None  # photo index of the context overview
    dropped: dict = field(default_factory=dict)  # keyframe id -> why it was not used
    quality: dict = field(default_factory=dict)  # keyframe id -> Quality


def _grey(image):
    return np.asarray(image.convert("L"), dtype=np.float32)


def _laplacian(grey):
    return grey[1:-1, :-2] + grey[1:-1, 2:] + grey[:-2, 1:-1] + grey[2:, 1:-1] - 4 * grey[1:-1, 1:-1]


def focus(grey):
    """Mean |Laplacian| at full resolution over the same at half resolution (2x2 mean): ~0.5-0.6 for a
    sharp image whatever its range or texture, lower when smeared."""
    h, w = grey.shape
    if h < 8 or w < 8:
        return 0.0
    half = grey[: h // 2 * 2, : w // 2 * 2].reshape(h // 2, 2, w // 2, 2).mean(axis=(1, 3))
    coarse = float(np.abs(_laplacian(half)).mean())
    return float(np.abs(_laplacian(grey)).mean()) / coarse if coarse > 1e-6 else 0.0


def laplacian_variance(grey):
    """Variance of the 4-neighbour Laplacian of a greyscale array (0.0 if too small)."""
    if grey.shape[0] < 3 or grey.shape[1] < 3:
        return 0.0
    lap = grey[1:-1, :-2] + grey[1:-1, 2:] + grey[:-2, 1:-1] + grey[2:, 1:-1] - 4 * grey[1:-1, 1:-1]
    return float(lap.var())


def pixel_box(box, size, pad=0.0):
    """Box in thousandths of the image to integer pixels, padded by `pad` of its size and clipped."""
    width, height = size
    x0, y0, x1, y1 = (
        box[0] * width / 1000,
        box[1] * height / 1000,
        box[2] * width / 1000,
        box[3] * height / 1000,
    )
    dx, dy = (x1 - x0) * pad, (y1 - y0) * pad
    return (
        max(0, int(x0 - dx)),
        max(0, int(y0 - dy)),
        min(width, int(math.ceil(x1 + dx))),
        min(height, int(math.ceil(y1 + dy))),
    )


def frame_quality(image, box):
    """Sharpness and exposure inside the object's box, at full resolution."""
    region = image.crop(pixel_box(box, image.size))
    grey = _grey(region)
    if grey.size == 0:
        return Quality(0.0, 0.0, 1.0, False, "empty box")
    sharp = laplacian_variance(grey)
    sharpness_ratio = focus(grey)
    brightness = float(grey.mean())
    clipped = float(((grey >= 250) | (grey <= 5)).mean())
    reason = ""
    if brightness < DARK:
        reason = "too dark"
    elif brightness > BRIGHT:
        reason = "burnt out"
    elif clipped > CLIPPED:
        reason = "clipped"
    elif sharp < MIN_SHARPNESS:
        reason = "featureless"
    elif sharpness_ratio < MIN_FOCUS:
        reason = "blurred"
    return Quality(
        round(sharp, 1),
        round(brightness, 1),
        round(clipped, 3),
        not reason,
        reason,
        round(sharpness_ratio, 3),
    )


def drop_blurred(qualities):
    """{id: reason} for frames much blurrier than the object's sharpest usable frame; never all of them."""
    usable = {k: q for k, q in qualities.items() if q.usable}
    if not usable:
        return {}
    best = max(q.focus for q in usable.values())
    return {
        k: f"motion blur (focus {q.focus:.2f} of best {best:.2f})"
        for k, q in usable.items()
        if q.focus < BLUR_SHARE * best
    }


def angle_factor(side, faces):
    """1 looking straight at the ladder's broad side, down to 0.3 looking along its rungs."""
    if side is None or not faces:
        return 1.0
    off = min(min((side - f) % 8, (f - side) % 8) for f in faces) * SIDE_STEP
    return max(0.3, math.cos(off))


def part_box(part, camera, distance, box, size):
    """Pixel box of a part band inside the object's box at this range, or None if it is not in view."""
    width, height = size
    scale = height / camera.height_px
    bx0, by0, bx1, by1 = pixel_box(box, size)
    if part.lying:
        top, bottom = by0, by1
    else:
        top = int(camera.row(part.high, distance) * scale)
        bottom = int(math.ceil(camera.row(part.low, distance) * scale))
        pad = int(0.08 * (bottom - top))
        top, bottom = max(by0, top - pad, 0), min(by1, bottom + pad, height)
    if bottom - top < MIN_CROP_PX * scale:
        return None
    pad_x = int(0.06 * (bx1 - bx0))
    return (max(0, bx0 - pad_x), top, min(width, bx1 + pad_x), bottom)


def tiles(pixels, max_tiles=3, overlap=0.15):
    """A long, flat box (a ladder lying on the floor) as up to `max_tiles` overlapping pieces along its length."""
    x0, y0, x1, y1 = pixels
    w, h = x1 - x0, y1 - y0
    n = max(1, min(max_tiles, math.ceil(w / max(1, 2.2 * h))))
    if n == 1:
        return [pixels]
    step = w / (n - overlap * (n - 1))
    return [
        (int(x0 + i * step * (1 - overlap)), y0, int(min(x1, x0 + i * step * (1 - overlap) + step)), y1)
        for i in range(n)
    ]


def thousandths(pixels, size):
    """Pixel box to thousandths of the image size (inverse of `pixel_box` without padding)."""
    width, height = size
    return [
        round(pixels[0] * 1000 / width),
        round(pixels[1] * 1000 / height),
        round(pixels[2] * 1000 / width),
        round(pixels[3] * 1000 / height),
    ]


def plan(site_object, keyframes, load, camera=None, lying=None, max_photos=MAX_PHOTOS, per_part=PER_PART):
    """Choose the photos and part crops for one ladder. `load(keyframe)` returns its Frame (full resolution).

    Order of photos: the overview first, then the sources of the crops. Parts are cut from the frames
    that give them the most detail, weighted by sharpness and viewing angle, from different sides first."""
    camera = camera or P.Camera()
    result = Plan()
    images, qualities = {}, {}
    for keyframe in keyframes:
        frame = load(keyframe)
        if frame is None:
            result.dropped[keyframe.id] = "file missing"
            continue
        images[keyframe.id] = frame
        qualities[keyframe.id] = frame_quality(frame.image, keyframe.box)
    result.quality = qualities
    for key, q in qualities.items():
        if not q.usable:
            result.dropped[key] = q.reason
    result.dropped.update(drop_blurred(qualities))
    usable = [k for k in keyframes if k.id in images and k.id not in result.dropped]
    if not usable:  # nothing passes: keep the best there is rather than nothing, flagged by `dropped`
        usable = sorted((k for k in keyframes if k.id in images), key=lambda k: -qualities[k.id].focus)[:1]
        for k in usable:
            result.dropped.pop(k.id, None)
    if not usable:
        return result
    best_focus = max(qualities[k.id].focus for k in usable) or 1.0
    faces = P.face_sides(site_object, lying)

    def weight(k):
        return min(1.0, qualities[k.id].focus / best_focus) ** 2 * angle_factor(k.side, faces)

    # Overview: the whole ladder in view, the largest box at a range where the box is not cut by the frame.
    def overview_score(k):
        x0, y0, x1, y1 = k.box
        cut = (y0 <= 5) + (y1 >= 995) + (x0 <= 5) + (x1 >= 995)
        return weight(k) * (x1 - x0) * (y1 - y0) / (1 + 2 * cut)

    overview = max(usable, key=overview_score)
    chosen = [overview]
    candidates = []
    for part in P.parts_for(site_object, lying):
        for k in usable:
            if k.distance is None:
                continue
            frame = images[k.id]
            pixels = part_box(part, camera, k.distance, k.box, frame.image.size)
            if pixels is None:
                continue
            detail = (
                camera.detail((part.low + part.high) / 2, k.distance)
                if not part.lying
                else camera.detail(0.05, k.distance)
            )
            pieces = tiles(pixels) if part.lying else [pixels]
            for index, piece in enumerate(pieces):
                name = part.name if len(pieces) == 1 else f"{part.name}-{index + 1}"
                candidates.append((part.name, detail * weight(k), k, piece, detail, name))
    picked = []
    for part in P.parts_for(site_object, lying):
        mine = sorted((c for c in candidates if c[0] == part.name), key=lambda c: -c[1])
        sides, taken = set(), []
        for c in mine:  # best first, a new side preferred while there are sides left
            if c[2].side in sides and any(
                o[2].side not in sides | {c[2].side} for o in mine if o not in taken
            ):
                continue
            taken.append(c)
            sides.add(c[2].side)
            if len({t[2].id for t in taken}) >= per_part and part.name != "lying":
                break
            if part.name == "lying" and len(taken) >= 3 * per_part:
                break
        picked += taken
    for c in picked:
        if c[2] not in chosen and len(chosen) < max_photos:
            chosen.append(c[2])
    result.photos = chosen
    result.frames = [images[k.id] for k in chosen]
    result.overview = 0
    for name, score, k, piece, detail, label in picked:
        if k not in chosen:
            continue
        index = chosen.index(k)
        image = images[k.id].image
        rows = next(p.criteria for p in P.parts_for(site_object, lying) if p.name == name)
        result.crops.append(
            Crop(
                index,
                label,
                thousandths(piece, image.size),
                image.crop(piece),
                round(detail),
                round(k.distance, 2),
                k.side,
                round(score, 1),
                rows=rows,
            )
        )
    return result
