"""The label reader inside the patrol: the same stages as the offline reader (`pipeline.run_ladder`, used by
`python -m ultron.labels --photos/--objectmap`; the stages after locating are the shared
`pipeline.read_located`, the photo choice the shared `pipeline.spread`), on frames already in memory, with
the patrol's own vision model, writing nothing to disk. And the rule that joins its reading with the
form reader's own guesses (`merge`): the label reader's value stands, the vision model only fills what the
reader could not read, and where both have a value and they differ, the field is flagged with both.
"""

import re
from datetime import date

from ..protocol import form
from ..protocol.vlm import VlmError
from . import fuse, locate, zoom
from .pipeline import read_located, spread
from .read import Sized

MAX_FRAMES = 3  # photos searched for a label (one locate call each), closest first
# The reader read only from photos of unknown or too coarse detail: its values are guesses, not readings.
FLAG_UNTRUSTED = "LABEL_DETAIL_UNKNOWN_OR_TOO_COARSE"

# label reader key -> form reader ("ladder" answer) key
FIELDS = {
    "hersteller": "hersteller",
    "artikel_typ_nr": "artikel_typ_nummer",
    "aufstiegsart": "aufstiegsart",
    "anzahl_stufen": "anzahl_sprossen",
    "leiterlaenge_m": "leiterlaenge",
    "inventar_nr": "inventar_nummer",
}


def candidates(details, count, max_frames=MAX_FRAMES, sides=None):
    """Photo indices worth searching for a label: close enough to show one (form.PRESENCE), closest first,
    and given the photos' `sides`, the closest of each side before a second one of any side (the
    `--objectmap` rule: a label is on one face). Unknown detail counts as close enough (no range sensor:
    the reader's own confidence decides)."""
    order = [i for i in range(count) if details is None or details[i] is None or details[i] >= form.PRESENCE]
    order = sorted(order, key=lambda i: -(details[i] or 0) if details else 0)
    if sides is not None:
        order = spread(order, lambda i: sides[i])
    return order[:max_frames]


def trusted(sources, details):
    """Whether the reader read from a photo known to be fine enough to read text (form.READING px/m).
    Unknown detail is not trusted: a label read from an unknown range may be invented."""
    photos = {s.get("photo") for s in sources or [] if isinstance(s.get("photo"), int)}
    return any(
        details and p < len(details) and details[p] is not None and details[p] >= form.READING for p in photos
    )


def read_labels(
    vlm,
    frames,
    details=None,
    today=None,
    max_frames=MAX_FRAMES,
    max_images=6,
    max_side=1568,
    box_pixels=False,
    sides=None,
):
    """The label reader's page 1 for one ladder, or None when no photo is close enough to look.

    Returns {"page1", "sources", "searched", "errors", "trusted"}; `trusted` False (`trusted`: no source
    photo known to be at READING detail) flags page 1 for manual review, and `merge` lets none of it stand; `sources[i]` is {photo, cls, box} for the reader's
    image i, `photo` an index into `frames`, `box` thousandths of that photo (None for the overview)."""
    today = today or (date.today().year, date.today().month)
    searched = candidates(details, len(frames), max_frames, sides)
    if not searched:
        return None
    all_crops, errors = [], []
    for index in searched:
        frame = Sized(frames[index].image, name=frames[index].name)
        frame.max_side = max_side
        try:
            detections = locate.locate(vlm, frame, max_side, box_pixels)
        except VlmError as error:
            errors.append(f"locate {frames[index].name}: {error}")
            continue
        for crop in zoom.crops(frames[index].image, detections):
            crop["photo"] = index
            all_crops.append(crop)
    if not all_crops:
        # Nothing located: the reader has nothing to read. The form reader's identity call still looks.
        page1 = fuse.fuse({"fields": {}, "plakette": {"kind": "none_seen"}}, [], [], False, today)
        return {"page1": page1, "sources": [], "searched": searched, "errors": errors, "trusted": False}
    best = max(all_crops, key=lambda c: c["score"])["photo"]
    page1, sources, _ = read_located(
        vlm,
        all_crops,
        {"image": frames[best].image, "photo": best},
        max_side,
        max_images,
        today,
        errors,
        [frames[i].image for i in searched],
    )
    ok = trusted(sources, details)
    if not ok:
        page1["flags"].append(FLAG_UNTRUSTED)
        page1["needs_manual_review"] = True
    return {"page1": page1, "sources": sources, "searched": searched, "errors": errors, "trusted": ok}


def _same(a, b):
    if isinstance(a, (int, float)) and isinstance(b, (int, float)):
        return float(a) == float(b)
    numbers = [re.findall(r"\d+(?:[.,]\d+)?", str(v)) for v in (a, b)]
    if all(numbers) and numbers[0] == numbers[1]:
        return True
    return re.sub(r"[^0-9a-z]", "", str(a).lower()) == re.sub(r"[^0-9a-z]", "", str(b).lower())


def _due(text):
    match = re.fullmatch(r"(\d{2})/(\d{4})", text or "")
    return (int(match.group(1)), int(match.group(2))) if match else None


def merge(page1, ladder, plakette, trusted=True):
    """(ladder, plakette, conflicts, provenance): the label reader's page 1 joined with the form reader's
    own "ladder" and "plakette" answers. Pure: no model, no I/O.

    `page1` may be None (no label reader ran). A reader value stands; the form reader fills nulls; two
    different non-null values give a conflict {field, reader, model} and keep the reader's. The sticker:
    a date the reader read stands; a sticker the reader saw but could not read (ILLEGIBLE) or found
    missing stays without a date even if the model claims one (a conflict); only when the reader saw no
    label at all does the model's sticker count.

    `trusted` False: the reader only saw the label from too far or too oblique to read it (no source photo
    at form.READING). Its values then do not stand and fill nothing; where they differ from the model's,
    the conflict is still listed (kept: model), and the sticker is left to the model (and to `assess`,
    which reads dates only off fine enough photos)."""
    ladder = dict(ladder or {})
    plakette = dict(plakette or {"present": False})
    conflicts, provenance = [], {}
    if not page1:
        return (
            ladder,
            plakette,
            conflicts,
            {key: "model" for key, value in ladder.items() if value is not None},
        )
    evidence = page1.get("evidence") or {}
    if not trusted:
        provenance = {key: "model" for key, value in ladder.items() if value is not None}
        for reader_key, key in FIELDS.items():
            mine, theirs = page1.get(reader_key), ladder.get(key)
            if mine is not None and theirs is not None and not _same(mine, theirs):
                conflicts.append({"field": key, "reader": mine, "model": theirs, "kept": "model"})
        return ladder, plakette, conflicts, provenance
    for reader_key, key in FIELDS.items():
        mine, theirs = page1.get(reader_key), ladder.get(key)
        if mine is None:
            if theirs is not None:
                provenance[key] = "model"
            continue
        if key == "anzahl_sprossen":
            try:
                mine = int(mine)
            except (TypeError, ValueError):
                continue
        if theirs is not None and not _same(mine, theirs):
            conflicts.append({"field": key, "reader": mine, "model": theirs})
        ladder[key] = mine
        provenance[key] = "label_reader:" + str((evidence.get(reader_key) or {}).get("method", "vlm"))
    status = page1.get("plakette_status")
    seen = fuse.FLAG_NO_LABEL not in (page1.get("flags") or [])
    source = evidence.get("plakette") or {}
    model_due = (plakette.get("next_month"), plakette.get("next_year")) if plakette.get("next_year") else None
    due = _due(page1.get("naechste_pruefung_mm_yyyy"))
    if due:
        if model_due and tuple(model_due) != due:
            conflicts.append(
                {
                    "field": "plakette",
                    "reader": page1.get("naechste_pruefung_mm_yyyy"),
                    "model": f"{model_due[0] or '?'}/{model_due[1]}",
                }
            )
        plakette = {
            "present": True,
            "next_month": due[0],
            "next_year": due[1],
            "text": source.get("literal_text") or page1.get("naechste_pruefung_mm_yyyy"),
            "image": source.get("photo"),
            "box": source.get("box"),
        }
        provenance["plakette"] = "label_reader"
    elif seen and status in (fuse.ILLEGIBLE, fuse.MISSING):
        if model_due:
            conflicts.append(
                {"field": "plakette", "reader": status, "model": f"{model_due[0] or '?'}/{model_due[1]}"}
            )
        plakette = {
            "present": status == fuse.ILLEGIBLE,
            "next_month": None,
            "next_year": None,
            "text": source.get("literal_text"),
            "image": source.get("photo"),
            "box": source.get("box"),
        }
        provenance["plakette"] = "label_reader:" + status.lower()
    elif plakette.get("present"):
        provenance["plakette"] = "model"
    return ladder, plakette, conflicts, provenance
