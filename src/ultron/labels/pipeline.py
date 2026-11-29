"""One ladder, several photos: locate -> zoom -> barcode -> read -> fuse, with debug images."""

import json
import os
import time
from pathlib import Path

from PIL import ImageDraw

from ..protocol.frames import Frame
from ..protocol.vlm import OpenAIVlm, VlmError
from . import barcode, fuse, locate, zoom
from .read import Sized, read

COLORS = {
    "type_instruction_label": (0, 160, 255),
    "pruefplakette": (255, 60, 60),
    "pruefplakette_embedded": (255, 150, 0),
    "handwritten_id": (40, 200, 80),
}
MAX_LABEL_CROPS, MAX_STICKER_CROPS, MAX_ID_CROPS = 2, 2, 1


class PromptJsonVlm(OpenAIVlm):
    """For servers whose grammar-constrained decoding breaks (Ollama 0.40 + Qwen2.5-VL raises
    "Unexpected empty grammar stack"): use compact examples, not response_format."""

    def _ask(self, model, prompt, frames, name, schema, detail, effort=""):
        return super()._ask(
            model, prompt + "\nReturn compact JSON only.", frames, name, schema, detail, effort
        )

    def _post(self, body):
        name = body.pop("response_format")["json_schema"]["name"]
        if name == "locate":
            example = {
                "detections": [
                    {
                        "cls": "type_instruction_label",
                        "box": [10, 20, 200, 300],
                        "confidence": 0.9,
                        "note": "",
                    }
                ]
            }
        elif name == "read":
            fields = (
                "hersteller",
                "artikel_typ_nr",
                "aufstiegsart",
                "anzahl_stufen",
                "leiterlaenge_m",
                "inventar_nr",
            )
            example = {
                "fields": {field: {"value": None, "confidence": 0, "image": None} for field in fields},
                "plakette": {
                    "kind": "none_seen",
                    "marked": False,
                    "month": None,
                    "year": None,
                    "legible": False,
                    "damaged": False,
                    "confidence": 0,
                    "literal_text": "",
                    "image": None,
                },
                "endkontrolle_seen": False,
                "notes": "",
            }
        else:
            raise VlmError(f"unsupported compact JSON request: {name}")
        text = body["messages"][0]["content"][-1]
        text["text"] += (
            "\n\nAnswer with one JSON object only, no prose. Use these keys; "
            "the values are examples, not observations:\n" + json.dumps(example, separators=(",", ":"))
        )
        body["temperature"] = 0
        return super()._post(body)


def backend(name, cache_dir):
    """{vlm, model, max_side, max_images, box_pixels} for 'cloud' or 'ollama'."""
    if name == "cloud":
        if not os.environ.get("OPENAI_API_KEY"):
            raise VlmError(
                "cloud backend needs OPENAI_API_KEY (and OPENAI_BASE_URL for Gemini or another provider)"
            )
        vlm = OpenAIVlm(cache_dir=cache_dir, timeout=300)
        return {
            "vlm": vlm,
            "model": f"{vlm.triage_model} / {vlm.model}",
            "max_side": 1568,
            "max_images": 6,
            "box_pixels": False,
        }
    if name == "ollama":
        model = os.environ.get("ULTRON_OLLAMA_MODEL", "qwen2.5vl:3b")
        vlm = PromptJsonVlm(
            model=model,
            triage_model=model,
            api_key="ollama",
            cache_dir=cache_dir,
            timeout=900,
            base_url=os.environ.get("ULTRON_OLLAMA_URL", "http://localhost:11434/v1"),
        )
        # Qwen2.5-VL is trained on absolute pixel boxes of the image it receives.
        return {"vlm": vlm, "model": model, "max_side": 640, "max_images": 3, "box_pixels": True}
    raise ValueError(f"unknown backend {name!r}")


def annotate(image, detections, view_crops):
    """Return a copy of `image` with detections and view crops drawn on it."""
    image = image.copy()
    draw = ImageDraw.Draw(image)
    width = max(3, image.width // 300)
    for crop in view_crops:
        color = COLORS.get(crop["cls"], (255, 255, 0))
        draw.rectangle(crop["pixels"], outline=color, width=width)
        draw.text(
            (crop["pixels"][0] + width, crop["pixels"][1] + width),
            f"{crop['cls']} c={crop['confidence']:.2f} s={crop['score']}",
            fill=color,
            font_size=max(14, image.width // 60),
        )
    return image


def select(all_crops, max_images):
    """Crops for the reading, None marking where the overview goes: the best label, sticker and
    hand-written ID first, then the overview, then the runners-up, at most `max_images` in all."""
    ranked = sorted(all_crops, key=lambda c: c["score"], reverse=True)
    groups = [
        [c for c in ranked if c["cls"] == "type_instruction_label"][:MAX_LABEL_CROPS],
        [c for c in ranked if c["cls"].startswith("pruefplakette")][:MAX_STICKER_CROPS],
        [c for c in ranked if c["cls"] == "handwritten_id"][:MAX_ID_CROPS],
    ]
    selected = [group.pop(0) for group in groups if group]
    selected.append(None)  # overview after the best available crop of each kind
    while any(groups):
        selected.extend(group.pop(0) for group in groups if group)
    return selected[:max_images]


def spread(ranked, side_of):
    """`ranked` (best first) reordered so the best of each side comes first, then the rest in rank order:
    a label is on one face of a ladder, so a few photos from different sides beat several of one side."""
    sides, rest = {}, []
    for item in ranked:
        side = side_of(item)
        (rest if side in sides else sides.setdefault(side, [])).append(item)
    return [group[0] for group in sides.values()] + rest


def read_located(vlm, all_crops, overview, max_side, max_images, today, errors, code_images=()):
    """The stages after locate/zoom, shared by the offline reader (`run_ladder`, `--photos`/`--objectmap`)
    and the one inside the patrol (`inline.read_labels`): select the crops, read barcodes, one reading
    call, fuse. `overview` is {image, photo, ...} for the overview slot (its other keys go into its
    source); `errors` collects model failures (any error marks page 1 for manual review).
    Returns (page1, sources, reading)."""
    label_seen = any(c["cls"] != "handwritten_id" for c in all_crops)
    read_images, sources = [], []
    for crop in select(all_crops, max_images):
        if crop is None:
            read_images.append(overview["image"])
            sources.append(
                {"cls": "overview", "box": None, **{k: v for k, v in overview.items() if k != "image"}}
            )
        else:
            read_images.append(crop["image"])
            sources.append(
                {
                    "photo": crop["photo"],
                    "cls": crop["cls"],
                    "box": crop["box"],
                    **({"crop": crop["file"]} if "file" in crop else {}),
                }
            )
    label_images = [
        img for c in all_crops if c["cls"] == "type_instruction_label" for img in (c["raw"], c["image"])
    ]
    codes = barcode.read(label_images + list(code_images))
    try:
        reading = read(vlm, read_images, max_side)
    except VlmError as error:
        errors.append(f"read: {error}")
        reading = {"fields": {}, "plakette": {"kind": "none_seen"}, "notes": "model call failed"}
    page1 = fuse.fuse(reading, codes, sources, label_seen, today)
    if errors:
        page1["flags"].append("MODEL_ERROR")
        page1["needs_manual_review"] = True
    return page1, sources, reading


def run_ladder(ladder, paths, vlm, max_side, out_dir, today, box_pixels=False, max_images=6):
    """Process one ladder's photos; write crops/annotated images; return the full record."""
    if max_images < 1:
        raise ValueError("max_images must be at least one")
    started = time.time()
    out_dir = Path(out_dir)
    (out_dir / "crops").mkdir(parents=True, exist_ok=True)
    (out_dir / "annotated").mkdir(parents=True, exist_ok=True)
    views, all_crops, errors, images = [], [], [], {}
    for path in paths:
        frame = Frame.from_file(path)
        images[frame.name] = frame.image
        small = Sized(frame.image, name=frame.name)
        small.max_side = max_side
        try:
            detections = locate.locate(vlm, small, max_side, box_pixels)
        except VlmError as error:
            detections, _ = [], errors.append(f"locate {frame.name}: {error}")
        view_crops = zoom.crops(frame.image, detections)
        for index, crop in enumerate(view_crops):
            crop["photo"] = frame.name
            crop["file"] = f"crops/{ladder}__{Path(frame.name).stem}__{index}_{crop['cls']}.jpg"
            crop["image"].save(out_dir / crop["file"], quality=88)
        annotated = f"annotated/{ladder}__{Path(frame.name).stem}.jpg"
        shown = annotate(frame.image, detections, view_crops)
        shown.thumbnail((1400, 1400))
        shown.save(out_dir / annotated, quality=85)
        all_crops += view_crops
        views.append(
            {
                "photo": frame.name,
                "path": str(path),
                "annotated": annotated,
                "sharpness": round(
                    zoom.sharpness(frame.image.resize((frame.image.width // 4, frame.image.height // 4))), 1
                ),
                "best_score": max((c["score"] for c in view_crops), default=0.0),
                "detections": detections,
            }
        )

    best_view = max(views, key=lambda v: (v["best_score"], v["sharpness"]))
    overview = {
        "image": images[best_view["photo"]],
        "photo": best_view["photo"],
        "crop": best_view["annotated"],
    }
    page1, sources, reading = read_located(
        vlm, all_crops, overview, max_side, max_images, today, errors, images.values()
    )
    for crop in all_crops:
        crop.pop("raw"), crop.pop("image")
    return {
        "ladder": ladder,
        "page1": page1,
        "master_data": fuse.to_master_data(page1),
        "views": views,
        "crops": all_crops,
        "read_sources": sources,
        "raw_reading": reading,
        "errors": errors,
        "seconds": round(time.time() - started, 1),
    }
