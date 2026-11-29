"""Stage 2: padded crops from the full-resolution photo, upscaled and contrast-enhanced, plus view ranking."""

import math

import numpy as np
from PIL import Image

PAD = 0.15  # share of the box size added on every side (keeps "Nr. 1" next to a label)
MIN_SIDE = 1200  # crops are upscaled until their long side reaches this
EMBEDDED_SHARE = 0.4  # lower part of a type label searched again for an embedded Prüfplakette


def pixel_box(box, size, pad=PAD):
    """Thousandths box -> padded pixel box (x0, y0, x1, y1), clipped to the image."""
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


def embedded_box(box):
    """Lower part of a type label, where HACA/euroline print the round sticker."""
    x0, y0, x1, y1 = box
    return [x0, int(y1 - (y1 - y0) * EMBEDDED_SHARE), x1, y1]


def enhance(image):
    """Lanczos upscale to MIN_SIDE and CLAHE on lightness. Never shrinks. Without OpenCV (the robot's
    and the test suite's plain Python), an automatic contrast stretch stands in for CLAHE."""
    scale = MIN_SIDE / max(image.size)
    if scale > 1:
        image = image.resize((round(image.width * scale), round(image.height * scale)), Image.LANCZOS)
    try:
        import cv2
    except ImportError:
        from PIL import ImageOps

        return ImageOps.autocontrast(image.convert("RGB"), cutoff=1)
    lab = cv2.cvtColor(np.asarray(image.convert("RGB")), cv2.COLOR_RGB2LAB)
    lab[..., 0] = cv2.createCLAHE(clipLimit=2.0, tileGridSize=(8, 8)).apply(lab[..., 0])
    return Image.fromarray(cv2.cvtColor(lab, cv2.COLOR_LAB2RGB))


def sharpness(image):
    """Variance of the Laplacian on a grey copy: low means blur. Same measure as Frame.sharpness."""
    grey = np.asarray(image.convert("L"))
    try:
        import cv2
    except ImportError:
        g = grey.astype(np.float64)
        if g.shape[0] < 3 or g.shape[1] < 3:
            return 0.0
        return float((g[1:-1, :-2] + g[1:-1, 2:] + g[:-2, 1:-1] + g[2:, 1:-1] - 4 * g[1:-1, 1:-1]).var())
    return float(cv2.Laplacian(grey, cv2.CV_64F).var())


def crops(image, detections):
    """One crop per detection plus an embedded-sticker crop per type label, each with its view score."""
    out = []
    for det in detections:
        boxes = [(det["cls"], det["box"])]
        if det["cls"] == "type_instruction_label":
            boxes.append(("pruefplakette_embedded", embedded_box(det["box"])))
        for cls, box in boxes:
            px = pixel_box(box, image.size)
            if px[2] - px[0] < 8 or px[3] - px[1] < 8:
                continue
            raw = image.crop(px)
            area = (px[2] - px[0]) * (px[3] - px[1])
            sharp = sharpness(raw)
            out.append(
                {
                    "cls": cls,
                    "box": box,
                    "pixels": px,
                    "confidence": det["confidence"],
                    "note": det["note"],
                    "raw": raw,
                    "image": enhance(raw),
                    "sharpness": round(sharp, 1),
                    "score": round(det["confidence"] * math.log(area) * math.log1p(sharp), 2),
                }
            )
    return out
