"""Stage 5: rules only. Barcode cross-check, Prüfplakette status against today, strict Page 1 JSON."""

import re

VALID, EXPIRED, MISSING, ILLEGIBLE = "VALID", "EXPIRED", "MISSING", "ILLEGIBLE"
MIN_CONFIDENCE = 0.5
FIELDS = ("inventar_nr", "hersteller", "artikel_typ_nr", "aufstiegsart", "anzahl_stufen", "leiterlaenge_m")
BARCODE_FIELDS = ("inventar_nr", "artikel_typ_nr")
# Read as text off the label: kept only with the image and the box the reading call read them from.
TEXT_FIELDS = ("artikel_typ_nr", "leiterlaenge_m", "inventar_nr")

# Flags a reviewer sees; none of them ever makes the ladder "OK".
FLAG_UNMARKED = "PLAKETTE_UNMARKED"  # sticker present, no month/year punched
FLAG_DAMAGED = "TAMPERED_OR_ILLEGIBLE"
FLAG_LOW_CONFIDENCE = "LOW_CONFIDENCE"
FLAG_NO_LABEL = "LABEL_NOT_IN_VIEW"  # take another photo before calling it missing
FLAG_ENDKONTROLLE = "ENDKONTROLLE_IGNORED"  # factory QA sticker seen and not used as a date
FLAG_BARCODE_CORRECTED = "BARCODE_CORRECTED"
FLAG_BAD_DATE = "IMPLAUSIBLE_DATE"
FLAG_NO_BOX = "NOT_LOCATED"  # a value the model could not point at: dropped


def _alnum(text):
    return re.sub(r"[^0-9a-z]", "", str(text).lower())


def _distance(a, b):
    """Levenshtein distance, small strings only."""
    row = list(range(len(b) + 1))
    for i, ca in enumerate(a, 1):
        prev, row[0] = row[0], i
        for j, cb in enumerate(b, 1):
            prev, row[j] = row[j], min(row[j] + 1, row[j - 1] + 1, prev + (ca != cb))
    return row[-1]


def year4(year):
    """Expand a two-digit year to 20xx; pass four-digit ints through, None for non-ints."""
    if not isinstance(year, int) or isinstance(year, bool):
        return None
    return 2000 + year if 0 <= year < 100 else year


def plakette_status(plakette, label_seen, today):
    """(status, mm/yyyy or None, flags). `today` is (year, month); valid through the marked month."""
    flags = []
    kind = (plakette or {}).get("kind", "none_seen")
    if kind == "none_seen":
        return (MISSING if label_seen else ILLEGIBLE), None, flags if label_seen else [FLAG_NO_LABEL]
    if plakette.get("damaged") or not plakette.get("legible", False):
        return ILLEGIBLE, None, [FLAG_DAMAGED]
    if not plakette.get("marked"):
        # An empty "next inspection" grid means nobody recorded an inspection; an intact round
        # sticker without a punch gives no date at all.
        return (MISSING, None, flags) if kind == "handwritten_grid" else (ILLEGIBLE, None, [FLAG_UNMARKED])
    confidence = plakette.get("confidence")
    if not isinstance(confidence, (int, float)) or confidence < MIN_CONFIDENCE:
        return ILLEGIBLE, None, [FLAG_LOW_CONFIDENCE]
    month, year = plakette.get("month"), year4(plakette.get("year"))
    if (
        not isinstance(month, int)
        or not 1 <= month <= 12
        or year is None
        or not 2000 <= year <= today[0] + 12
    ):
        return ILLEGIBLE, None, [FLAG_BAD_DATE]
    status = EXPIRED if (year, month) < tuple(today) else VALID
    return status, f"{month:02d}/{year}", flags


def cited(item, sources):
    """Whether a reading cites one of the images it was given and a box with an area in it."""
    image, box = item.get("image"), item.get("box")
    if not isinstance(image, int) or isinstance(image, bool) or not 0 <= image < len(sources):
        return False
    try:
        x0, y0, x1, y1 = (float(v) for v in box)
    except (TypeError, ValueError):
        return False
    return 0 <= x0 < x1 <= 1000 and 0 <= y0 < y1 <= 1000 and x1 - x0 >= 2 and y1 - y0 >= 2


def cross_check(value, barcodes):
    """(value, method, flag): barcode text confirms or corrects a near-identical model reading."""
    if value is None:
        return value, "vlm", None
    target = _alnum(value)
    for code in barcodes:
        text = _alnum(code["text"])
        if text == target:
            return code["text"], "barcode+vlm", None
        if len(target) >= 6 and len(text) == len(target) and _distance(text, target) <= 2:
            return code["text"], "barcode", FLAG_BARCODE_CORRECTED
    return value, "vlm", None


def fuse(reading, barcodes, sources, label_seen, today, backend="", model=""):
    """Page 1 JSON. `sources[i]` describes model image i: {photo, cls, box}."""

    def source(index):
        return sources[index] if isinstance(index, int) and 0 <= index < len(sources) else None

    out, evidence, flags = {}, {}, []
    fields = reading.get("fields") if isinstance(reading.get("fields"), dict) else {}
    for name in FIELDS:
        item = fields.get(name)
        item = item if isinstance(item, dict) else {"value": item}  # no confidence given: dropped below
        value, confidence = item.get("value"), item.get("confidence")
        if isinstance(value, str):
            value = value.strip() or None
        if value is not None and (not isinstance(confidence, (int, float)) or confidence < MIN_CONFIDENCE):
            evidence[name] = {"dropped": value, "reason": "low confidence", "confidence": confidence}
            value = None
        if value is not None and name in TEXT_FIELDS and not cited(item, sources):
            evidence[name] = {"dropped": value, "reason": "no image and box", "confidence": confidence}
            flags.append(f"{FLAG_NO_BOX}:{name}")
            value = None
        method = "vlm"
        if name in BARCODE_FIELDS:
            value, method, flag = cross_check(value, barcodes)
            if flag:
                flags.append(f"{flag}:{name}")
        out[name] = value
        if value is not None:
            evidence[name] = {
                "method": method,
                "confidence": confidence,
                **(source(item.get("image")) or {}),
                **({"text_box": item["box"]} if item.get("box") else {}),
            }

    plakette = reading.get("plakette") if isinstance(reading.get("plakette"), dict) else {}
    status, due, plakette_flags = plakette_status(plakette, label_seen, today)
    if due and not cited(plakette, sources):
        status, due, plakette_flags = ILLEGIBLE, None, plakette_flags + [f"{FLAG_NO_BOX}:plakette"]
    flags += plakette_flags
    if reading.get("endkontrolle_seen"):
        flags.append(FLAG_ENDKONTROLLE)
    out["naechste_pruefung_mm_yyyy"] = due
    out["plakette_status"] = status
    evidence["plakette"] = {
        "kind": plakette.get("kind"),
        "literal_text": plakette.get("literal_text"),
        "confidence": plakette.get("confidence"),
        **(source(plakette.get("image")) or {}),
    }
    return {
        **out,
        "evidence": evidence,
        "barcodes": barcodes,
        "flags": flags,
        "needs_manual_review": True,
        "notes": reading.get("notes", ""),
        "backend": backend,
        "model": model,
        "disclaimer": "Visual evidence for a qualified person; not a safe-to-use certificate.",
    }


MASTER_KEYS = {
    "inventar_nr": "inventar_nummer",
    "hersteller": "hersteller",
    "artikel_typ_nr": "artikel_typ_nummer",
    "aufstiegsart": "aufstiegsart",
    "anzahl_stufen": "anzahl_sprossen",
    "leiterlaenge_m": "leiterlaenge",
    "naechste_pruefung_mm_yyyy": "naechste_pruefung",
}


def to_master_data(page1):
    """Same values under the `form.MASTER_DATA` keys used by the dashboard and PDF."""
    return {master: page1.get(key) for key, master in MASTER_KEYS.items()}
