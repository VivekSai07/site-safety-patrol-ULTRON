"""Stage 3: deterministic barcode reading with zxing-cpp on raw and enhanced crops, four rotations."""

import numpy as np


def read(images):
    """Unique barcodes [{text, format}] found in any of the PIL images at 0/90/180/270 degrees.
    Without zxing-cpp installed there are none: the reading then rests on the vision model alone."""
    try:
        import zxingcpp
    except ImportError:
        return []

    found = {}
    for image in images:
        for angle in (0, 90, 180, 270):
            array = np.asarray(image.rotate(angle, expand=True).convert("RGB"))
            for result in zxingcpp.read_barcodes(array):
                text = result.text.strip()
                if text:
                    found.setdefault(text, {"text": text, "format": str(result.format).split(".")[-1]})
    return list(found.values())
