"""Part crops of one object as the form reader sees them: numbered images, each traceable to a photo.

A crop is cut from a photo at the camera's native resolution and upscaled for the model only; the
pixels per metre it is judged on are the camera's. A box the model gives in an image is mapped back
to the photo it came from (`to_photo`), so evidence always points at a stored photo.
"""

from dataclasses import dataclass

from PIL import Image

from .frames import Frame

VIEW_SIDE = 896  # crops are upscaled (Lanczos) until their long side reaches this, never shrunk
OVERVIEW_SIDE = 1024  # the context overview is sent at this long side


@dataclass
class Crop:
    """A part of the ladder cut from one photo. `box` is where, in thousandths of that photo."""

    photo: int  # index into the reading's photos
    part: str
    box: list
    image: Image.Image  # native pixels
    detail: float  # pixels per metre on the part, from the camera (not from upscaling)
    distance: float  # horizontal range to the part, metres
    side: int = None
    score: float = 0.0
    caption: str = ""
    rows: tuple = ()  # form rows this part can answer (empty: any); an OK citing it for another row is refused

    def view(self, side=VIEW_SIDE):
        """The crop as sent to the model: upscaled to `side` (never shrunk)."""
        scale = side / max(self.image.size)
        if scale <= 1:
            return self.image
        return self.image.resize(
            (round(self.image.width * scale), round(self.image.height * scale)), Image.LANCZOS
        )


def job_images(crops, frames, overview=0, parts=None, limit=5):
    """(images, descriptions, sources) for one model call: the crops of `parts` (all if None) first, then
    the overview of the whole ladder, downscaled, last; at most `limit` images in all. Each description
    says which photo it shows, from how far and at what detail. `sources[i]` is (photo, box in the photo
    or None for the overview, the crop or the overview's downscale factor).

    The crops lead because a small model cites the first image by habit: evidence should be the part,
    not a box guessed on a far, downscaled overview (`sections` refuses an OK citing the overview when
    a crop was shown)."""
    images, lines, sources = [], [], []
    for crop in crops:
        if len(images) >= limit - 1:
            break
        if parts is not None and crop.part.split("-")[0] not in parts:
            continue
        index = len(images)
        images.append(
            Frame(
                crop.view(),
                name=f"{frames[crop.photo].name}#{crop.part}",
                stamp=frames[crop.photo].stamp,
                pose=frames[crop.photo].pose,
            )
        )
        sources.append((crop.photo, crop.box, crop))
        lines.append(
            f"Image {index}: close crop of the ladder's {crop.part} band (photo {crop.photo}), taken from "
            f"{crop.distance:.1f} m, about {crop.detail} pixels per metre on the ladder."
        )
    base = frames[overview]
    view = base.image.copy()
    scale = min(1.0, OVERVIEW_SIDE / max(view.size))
    if scale < 1:
        view.thumbnail((OVERVIEW_SIDE, OVERVIEW_SIDE))
    images.append(Frame(view, name=f"{base.name}#overview", stamp=base.stamp, pose=base.pose))
    sources.append((overview, None, scale))
    lines.append(
        f"Image {len(images) - 1}: overview of the whole ladder (photo {overview}), downscaled, for context only"
        + ("; cite the crops, not this image." if len(images) > 1 else ".")
    )
    return images, lines, sources


def to_photo(source, box):
    """A box the model gave in an image (thousandths of that image) as (photo, box in the photo)."""
    photo, region, _ = source
    if region is None or box is None:
        return photo, box
    x0, y0, x1, y1 = region
    w, h = x1 - x0, y1 - y0
    try:
        bx = [int(v) for v in box]
    except (TypeError, ValueError):
        return photo, None
    if len(bx) != 4:
        return photo, None
    return photo, [
        round(x0 + bx[0] * w / 1000),
        round(y0 + bx[1] * h / 1000),
        round(x0 + bx[2] * w / 1000),
        round(y0 + bx[3] * h / 1000),
    ]


def source_detail(source, nominal):
    """Pixels per metre an image gave: a crop's own, the overview's nominal times its downscale."""
    _, region, extra = source
    if region is None:
        return nominal * extra if nominal else None
    return extra.detail
