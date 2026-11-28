"""Stage 3: deterministic barcode reading with zxing-cpp on raw and enhanced crops, four rotations."""
import numpy as np


def read(images):
    """Unique barcodes [{text, format}] found in any of the PIL images at 0/90/180/270 degrees."""
    import zxingcpp

    found = {}
    for image in images:
        for angle in (0, 90, 180, 270):
            array = np.asarray(image.rotate(angle, expand=True).convert("RGB"))
            for result in zxingcpp.read_barcodes(array):
                text = result.text.strip()
                if text:
                    found.setdefault(text, {"text": text, "format": str(result.format).split(".")[-1]})
    return list(found.values())
