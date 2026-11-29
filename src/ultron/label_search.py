"""Barcode search over captured frames with a bounded escalation ladder.

SIMULATION/OFFLINE ONLY: reads saved images, never commands a robot. A decoded
code is a label-reading proposal; it is not an inspection verdict. When nothing
decodes the result is LABEL_UNREADABLE -> MANUAL_REVIEW (unknown is retained).
Needs the optional ``zxing-cpp`` package; without it the search reports
DECODER_UNAVAILABLE instead of claiming the label is absent.
"""

from __future__ import annotations

import argparse
import json
from collections.abc import Callable, Iterable
from pathlib import Path

# Ordered escalation; pose-changing steps are requests for the executive, never executed here.
ESCALATION = (
    ("RAW_FRAMES", "decode every captured frame as saved"),
    ("UPSCALE_ENHANCE", "upscale 2x/3x and boost contrast on each frame"),
    ("CLOSEUP_BURST", "request close-up burst at 0.4-0.9 m facing the label (costmap-gated)"),
    ("SIDE_VIEWS", "request +/-50 deg side views to avoid glare"),
)
POSE_STAGES = ("CLOSEUP_BURST", "SIDE_VIEWS")
MAX_FRAMES = 60


def _decoder():
    try:
        import zxingcpp

        return zxingcpp
    except ImportError:
        return None


def _variants(image, enhance):
    from PIL import Image, ImageOps

    if not enhance:
        yield "raw", image
        return
    gray = ImageOps.autocontrast(image.convert("L"))
    for scale in (2, 3):
        yield f"x{scale}", gray.resize((gray.width * scale, gray.height * scale), Image.LANCZOS)


def decode_image(image, enhance=False):
    """Return decoded codes [{text, format, variant}], or None if no decoder is installed."""
    zx = _decoder()
    if zx is None:
        return None
    import numpy as np

    found = []
    for name, variant in _variants(image, enhance):
        for code in zx.read_barcodes(np.asarray(variant)):
            found.append({"text": code.text, "format": str(code.format), "variant": name})
        if found:
            break
    return found


def search_frames(frames: Iterable[tuple[str, object]], enhance=False):
    """Decode barcodes in (frame_id, image) pairs; returns (codes, frames seen), or (None, seen) without a decoder."""
    codes, seen = [], 0
    for frame_id, image in frames:
        seen += 1
        result = decode_image(image, enhance)
        if result is None:
            return None, seen
        codes.extend({**c, "frame": frame_id} for c in result)
    return codes, seen


class LabelReader:
    """Incremental same-asset pixel decoding with finite work and no motion authority."""

    def __init__(self, asset_id, max_images=60):
        if max_images < 1:
            raise ValueError("Positive decoder budget required")
        self.asset_id, self.max_images = asset_id, max_images
        self.seen = set()
        self.codes = []
        self.status = "UNREADABLE"

    def inspect(self, frame, image):
        if frame["asset_id"] != self.asset_id:
            raise ValueError("Barcode frames must belong to the same asset")
        if self.codes or frame["image_id"] in self.seen or len(self.seen) >= self.max_images:
            return []
        self.seen.add(frame["image_id"])
        for enhance in (False, True):
            result = decode_image(image, enhance=enhance)
            if result is None:
                self.status = "DECODER_UNAVAILABLE"
                return []
            if result:
                self.codes = [
                    {**c, "image_id": frame["image_id"], "source": "PIXEL_BARCODE_DECODER"} for c in result
                ]
                self.status = "FOUND"
                return self.codes
        if len(self.seen) >= self.max_images:
            self.status = "DECODER_BUDGET"
        return []


def search_run(run_dir, request_more: Callable[[str], list] | None = None, retry_budget=1, asset_id=None):
    """Search a run's frames; escalate in order and stop at the first hit.

    request_more(stage) returns extra (id, PIL image) frames for the pose stages;
    those stages are skipped when it is None. At most ``retry_budget`` pose
    requests and MAX_FRAMES frames are used; then LABEL_UNREADABLE -> MANUAL_REVIEW.
    """
    from PIL import Image

    run_dir = Path(run_dir)
    if isinstance(retry_budget, bool) or retry_budget not in (0, 1):
        raise ValueError("At most one recovery pose is permitted")
    capture_manifest = run_dir / "capture-manifest.json"
    provenance = None
    if capture_manifest.exists():
        records = json.loads(capture_manifest.read_text())
        assets = {f["asset_id"] for f in records}
        if asset_id is None and len(assets) != 1:
            raise ValueError("Select exactly one asset")
        asset_id = asset_id or next(iter(assets), None)
        records = [f for f in records if f["asset_id"] == asset_id]
        paths = [(run_dir / f["path"]).resolve() for f in records]
        provenance = all(f.get("synthetic") is True for f in records) if records else None
        if any(not p.is_relative_to(run_dir.resolve()) for p in paths):
            raise ValueError("Evidence outside run")
    else:
        paths = sorted(p for p in (run_dir / "frames").glob("*.jpg") if not p.stem.endswith("-overview"))
    frames = []
    for path in paths[:MAX_FRAMES]:
        with Image.open(path) as image:
            frames.append((path.name, image.convert("RGB")))
    tried, pose_requests = [], 0
    outcome = {"status": "LABEL_UNREADABLE", "next": "MANUAL_REVIEW", "codes": []}
    for stage, _description in ESCALATION:
        if stage in POSE_STAGES:
            if request_more is None or pose_requests >= retry_budget:
                continue
            pose_requests += 1
            # Extra frames have their own finite stage budget; an earlier full pool
            # must not prevent a late close-up from being examined.
            frames = list(request_more(stage))[:MAX_FRAMES]
        codes, seen = search_frames(frames, enhance=stage == "UPSCALE_ENHANCE")
        if codes is None:
            outcome = {"status": "DECODER_UNAVAILABLE", "next": "MANUAL_REVIEW", "codes": []}
            tried.append({"stage": stage, "frames": seen})
            break
        tried.append({"stage": stage, "frames": seen, "found": len(codes)})
        if codes:
            outcome = {"status": "FOUND", "next": "PROPOSAL_NEEDS_HUMAN_REVIEW", "codes": codes}
            break
    return {
        **outcome,
        "stages_tried": tried,
        "synthetic": provenance,
        "asset_id": asset_id,
        "note": "Proposal only; not an inspection verdict or safe-to-use certification.",
    }


def main(argv=None):
    """CLI: run the label search over a run folder and write `label_search.json`."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run_dir", type=Path)
    parser.add_argument("--asset-id")
    args = parser.parse_args(argv)
    report = search_run(args.run_dir, asset_id=args.asset_id)
    (args.run_dir / "label_search.json").write_text(json.dumps(report, indent=2))
    print(json.dumps({k: report[k] for k in ("status", "next", "codes", "stages_tried")}, indent=2))


if __name__ == "__main__":
    main()
