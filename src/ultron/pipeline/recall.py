"""Ask the site's memory a question: "is the site safe against fire?" answered with evidence.

STaR-style retrieval over what the patrols stored, then an answer written only from what was
retrieved. Two fixed steps, no agent loop:

1. Question -> query. Which kinds of object the question is about (a keyword and catalog mapping:
   fire -> extinguisher, hose cabinet, alarm; injuries -> first-aid kit, ladders), and whether it
   asks what changed. The vision model is asked only when no keyword matches.
2. Query -> facts -> answer. For each kind: every object of the map with where it is, which patrol
   first and last saw it, what the latest patrol made of it (seen, new, moved, not seen), its
   checklist, and its best keyframe photos; for a kind with no object, which patrols looked and
   how much ground they covered. The model writes the answer from these facts and photos, citing
   object ids; ids it was not given are dropped. Without a model the same facts are written out
   from a template, so the answer never depends on the network.

Memory is the pipeline's plain files: every folder holding an `objects.json` (the object map, its
`keyframes.json` and `history.jsonl`, see history.py) under the given roots. Nothing here writes.

The answer never calls the site safe: it says what was found, where and when, what is still open,
and that a qualified person decides.
"""

import json
import math
import re
from dataclasses import dataclass, field
from datetime import datetime
from pathlib import Path

from . import history
from .catalog import KINDS

MAX_DEPTH = 4  # folder levels searched below each root for object maps
PHOTOS_PER_OBJECT = 2
MIN_SIGHTINGS = 3  # objects seen less often (and not verified) were never announced
MAX_RELATED = 3  # related objects (ladders under an injury question) listed by name
MAX_PHOTOS = 6  # photos sent to the model with one question

LABELS = {
    "en": {
        "ladder": "ladder",
        "fire_extinguisher": "fire extinguisher",
        "fire_hydrant": "fire hose cabinet / hydrant",
        "fire_alarm": "fire alarm call point",
        "first_aid_kit": "first-aid kit",
    },
    "de": {
        "ladder": "Leiter",
        "fire_extinguisher": "Feuerlöscher",
        "fire_hydrant": "Wandhydrant / Löschschlauchschrank",
        "fire_alarm": "Brandmelder",
        "first_aid_kit": "Erste-Hilfe-Kasten",
    },
}

# Topics a site manager asks about -> the kinds that answer them. `context` kinds are mentioned as
# related (a ladder is where injuries happen) but do not decide whether the topic is covered.
TOPICS = {
    "fire": {
        "kinds": ("fire_extinguisher", "fire_hydrant", "fire_alarm"),
        "context": (),
        "words": (
            "fire",
            "feuer",
            "brand",
            "lösch",
            "losch",
            "extinguish",
            "hydrant",
            "flame",
            "burn",
            "smoke",
            "rauch",
            "alarm",
            "melder",
            "hose",
            "schlauch",
        ),
    },
    "injury": {
        "kinds": ("first_aid_kit",),
        "context": ("ladder",),
        "words": (
            "injur",
            "first aid",
            "first-aid",
            "erste hilfe",
            "erste-hilfe",
            "verletz",
            "wound",
            "accident",
            "unfall",
            "medic",
            "sanit",
            "verband",
            "hurt",
            "bleed",
            "blut",
            "rescue",
            "rettung",
            "worker safety",
            "arbeitsschutz",
        ),
    },
    "ladder": {
        "kinds": ("ladder",),
        "context": (),
        "words": ("ladder", "leiter", "fall", "sturz", "absturz", "height", "höhe", "climb", "steig"),
    },
}
CHANGE_WORDS = (
    "change",
    "changed",
    "moved",
    "new",
    "since",
    "differ",
    "last patrol",
    "previous",
    "before",
    "ändert",
    "änder",
    "verschoben",
    "bewegt",
    "neu",
    "seit",
    "letzte",
    "vorher",
    "unterschied",
)
GERMAN = re.compile(
    r"[äöüß]|\b(ist|sind|gibt|es|die|der|das|und|gegen|für|wo|wie|welche|baustelle|sicher)\b", re.I
)


def language(question):
    """ "de" if the question looks German, else "en"."""
    return "de" if GERMAN.search(question) else "en"


def stamp(text):
    """Parse an ISO timestamp, or None if it is missing or malformed."""
    try:
        return datetime.fromisoformat(text)
    except (TypeError, ValueError):
        return None


@dataclass
class Query:
    """What a question asks for: deciding kinds, context kinds, topics and whether it asks what changed."""

    kinds: list  # kinds that decide the answer
    context: list = field(default_factory=list)  # related kinds, shown but not deciding
    topics: list = field(default_factory=list)
    changes: bool = False  # the question asks what changed


def plan(question, vlm=None):
    """Which kinds (and whether changes) the question is about. Keywords first; the model only
    when none match; every kind as the last resort."""
    text = question.lower()
    topics = [name for name, topic in TOPICS.items() if any(word in text for word in topic["words"])]
    kinds = [k for name in topics for k in TOPICS[name]["kinds"]]
    for kind in KINDS:  # a kind named directly ("where are the extinguishers")
        names = (kind.replace("_", " "), LABELS["de"][kind].lower(), LABELS["en"][kind].split(" /")[0])
        if kind not in kinds and any(n in text for n in names):
            kinds.append(kind)
    context = [k for name in topics for k in TOPICS[name]["context"] if k not in kinds]
    changes = any(word in text for word in CHANGE_WORDS)
    if not kinds and vlm is not None and not changes:
        try:
            answer = vlm.ask(
                PLAN_PROMPT.format(question=question, kinds=", ".join(KINDS)),
                [],
                "plan",
                PLAN_SCHEMA,
                quick=True,
            )
            kinds = [k for k in answer.get("kinds", []) if k in KINDS]
            changes = changes or bool(answer.get("changes"))
        except Exception:
            pass
    if not kinds:
        kinds = list(KINDS)
    return Query(
        kinds=list(dict.fromkeys(kinds)), context=list(dict.fromkeys(context)), topics=topics, changes=changes
    )


PLAN_PROMPT = (
    'A site manager asks a robot that patrols a construction site: "{question}"\n'
    "Which kinds of object the robot maps answer it? Kinds: {kinds}. Also say whether the question asks "
    "what changed between patrols. JSON only."
)
PLAN_SCHEMA = {
    "type": "object",
    "additionalProperties": False,
    "required": ["kinds", "changes"],
    "properties": {
        "kinds": {"type": "array", "items": {"type": "string", "enum": list(KINDS)}},
        "changes": {"type": "boolean"},
    },
}


class MapMemory:
    """One object map folder: objects now, their keyframes, and the patrols that built it."""

    def __init__(self, folder, index):
        self.folder, self.index = Path(folder), index
        self.objects = json.loads((self.folder / "objects.json").read_text())
        path = self.folder / "keyframes.json"
        self.keyframes = json.loads(path.read_text()) if path.is_file() else []
        self.patrols = history.read(self.folder, live=True)
        self.site = (
            next((p.get("site") for p in reversed(self.patrols) if p.get("site")), None)
            or self._site_from_path()
        )

    def _site_from_path(self):
        # runs/sites/<site>/<map id>/objects.json
        parts = self.folder.parts
        return parts[-2] if len(parts) >= 3 and parts[-3] == "sites" else None

    def keyframes_of(self, object_id, prefer=()):
        """Best photos of an object, those named in `prefer` (from the latest patrol) first."""
        frames = [
            k for k in self.keyframes if k["object_id"] == object_id and (self.folder / k["file"]).is_file()
        ]

        def quality(k):
            x0, y0, x1, y1 = k["box"]
            area = (x1 - x0) * (y1 - y0) / 1e6
            sharp = k.get("sharpness") or 0.0
            return (k["id"] in prefer, k.get("score", 1.0) * min(1.0, area / 0.25) * sharp / (sharp + 100.0))

        return sorted(frames, key=quality, reverse=True)

    def checklist(self, site_object, entry=None):
        """The object's latest checklist sheet (rows with their answers), if one can be found."""
        if entry is None:  # the latest patrol that read it knows where its sheet was written
            entry = next(
                (
                    e
                    for p in reversed(self.patrols)
                    for e in p["objects"]
                    if e["id"] == site_object["id"] and e.get("checklist")
                ),
                None,
            )
        result = (entry or {}).get("checklist") or site_object.get("result") or {}
        sheet = result.get("sheet")
        if not sheet:
            return None
        for base in filter(None, (result.get("data"), self.folder)):
            path = Path(base) / sheet
            if path.is_file():
                try:
                    data = json.loads(path.read_text())
                except ValueError:
                    return None
                data["_folder"] = str(path.parent)
                return data
        return {"status": result.get("status"), "open": result.get("open", []), "rows": {}}


class Memory:
    """Every object map under `roots`."""

    def __init__(self, roots):
        self.roots = [Path(r) for r in roots]
        self.maps = []
        for root in self.roots:
            for path in sorted(self._find(root)):
                try:
                    self.maps.append(MapMemory(path.parent, len(self.maps)))
                except (OSError, ValueError):
                    continue

    @staticmethod
    def _find(root, depth=0):
        if not root.is_dir():
            return
        if (root / "objects.json").is_file():
            yield root / "objects.json"
        if depth < MAX_DEPTH:
            for child in root.iterdir():
                if child.is_dir() and child.name not in (
                    "keyframes",
                    "objects",
                    "ladders",
                    "vlm-cache",
                    "media",
                ):
                    yield from Memory._find(child, depth + 1)

    def sites(self):
        return sorted({m.site for m in self.maps if m.site})

    def for_site(self, site=None):
        """The maps of `site` (all maps when none matches: a single deployment is one site)."""
        chosen = [m for m in self.maps if site and m.site == site]
        return chosen or self.maps

    def latest(self, site=None):
        """The map most recently written to: the one the latest patrol used."""
        maps = self.for_site(site)
        if not maps:
            return None
        return max(maps, key=lambda m: (m.folder / "objects.json").stat().st_mtime)


def _round(position):
    return [round(v, 2) for v in position] if position else None


def facts(memory_map, query, lang="en"):
    """What the map says about the query's kinds: the facts the answer is written from."""
    patrols = memory_map.patrols
    latest = patrols[-1] if patrols else None
    by_object = {}
    for patrol in patrols:
        for entry in patrol["objects"]:
            by_object.setdefault(entry["id"], []).append((patrol, entry))
    wanted = list(query.kinds) + list(query.context)
    objects, candidates = [], []
    for site_object in memory_map.objects:
        if site_object["kind"] not in wanted:
            continue
        if site_object.get("status") == "REJECTED" or (
            not site_object.get("verified") and site_object.get("sightings", 0) < MIN_SIGHTINGS
        ):
            # never announced: said as a candidate, so "none seen" is not said where the robot saw something
            candidates.append(
                {
                    "id": site_object["id"],
                    "kind": site_object["kind"],
                    "position": _round(site_object.get("position")),
                    "sightings": site_object.get("sightings", 0),
                    "rejected": site_object.get("status") == "REJECTED",
                }
            )
            continue
        timeline = by_object.get(site_object["id"], [])
        seen_in = [p for p, e in timeline if e["seen"] or e["state"] in ("new", "seen", "back")]
        last_entry = timeline[-1][1] if timeline and timeline[-1][0] is latest else None
        prefer = set(last_entry["keyframes"]) if last_entry else set()
        photos = memory_map.keyframes_of(site_object["id"], prefer)[:PHOTOS_PER_OBJECT]
        sheet = memory_map.checklist(
            site_object, next((e for _, e in reversed(timeline) if e.get("checklist")), None)
        )
        rows = []
        for code, row in sorted((sheet or {}).get("rows", {}).items()):
            rows.append(
                {
                    "code": code,
                    "text": row.get("text"),
                    "answer": row.get("answer"),
                    "remark": row.get("remark"),
                    "evidence": row.get("evidence"),
                }
            )
        moved = [
            {"patrol": p["patrol"], "seq": p["seq"], "to": e.get("moved_to")}
            for p, e in timeline
            if e["state"] == "moved"
        ]
        objects.append(
            {
                "id": site_object["id"],
                "kind": site_object["kind"],
                "label": LABELS[lang][site_object["kind"]],
                "deciding": site_object["kind"] in query.kinds,
                "position": _round(site_object.get("position")),
                "status": site_object.get("status"),
                "verified": site_object.get("verified"),
                "first_patrol": _patrol_ref(seen_in[0]) if seen_in else None,
                "last_patrol": _patrol_ref(seen_in[-1]) if seen_in else None,
                "latest_patrol_state": last_entry["state"] if last_entry else None,
                "patrols_seen": len(seen_in),
                "moved": moved,
                "checklist": {
                    "status": sheet.get("status"),
                    "open": sheet.get("open", []),
                    "remarks": sheet.get("remarks"),
                    "rows": rows,
                    "folder": sheet.get("_folder"),
                }
                if sheet
                else None,
                "photos": [
                    {
                        "id": k["id"],
                        "file": k["file"],
                        "box": k["box"],
                        "patrol_of_photo": _photo_patrol(k["id"], timeline),
                    }
                    for k in photos
                ],
            }
        )
    for o in objects:  # gone from its place: on the map, but not found
        o["present"] = o["status"] != "MOVED"
    missing = [kind for kind in query.kinds if not any(o["kind"] == kind and o["present"] for o in objects)]
    covered = {
        "patrols": len(patrols),
        "frames": sum(p.get("frames", 0) for p in patrols),
        "path_m": round(sum(_length(p.get("path", [])) for p in patrols), 1),
    }
    changes = []
    if latest:
        shown = {o["id"] for o in objects}
        for entry in latest["objects"]:
            if entry["id"] in shown and entry["state"] in ("new", "moved", "back", "not_seen"):
                changes.append(
                    {
                        "id": entry["id"],
                        "kind": entry["kind"],
                        "state": entry["state"],
                        "position": _round(entry.get("position")),
                        "moved_to": entry.get("moved_to"),
                    }
                )
    return {
        "site": memory_map.site,
        "patrols": [
            _patrol_ref(p) | {"frames": p.get("frames", 0), "path_m": round(_length(p.get("path", [])), 1)}
            for p in patrols
        ],
        "latest_patrol": _patrol_ref(latest) if latest else None,
        "kinds": {kind: LABELS[lang][kind] for kind in wanted},
        "objects": objects,
        "not_found": missing,
        "coverage": covered,
        "candidates": [c for c in candidates if c["kind"] in query.kinds],
        "changes_in_latest_patrol": changes,
    }


def _patrol_ref(patrol):
    return {"seq": patrol.get("seq"), "patrol": patrol.get("patrol"), "started": patrol.get("started")}


def _photo_patrol(keyframe_id, timeline):
    for patrol, entry in timeline:
        if keyframe_id in entry.get("keyframes", []):
            return patrol.get("patrol")
    return None


def _length(path):
    return sum(math.dist(a, b) for a, b in zip(path, path[1:]))


ANSWER_PROMPT = """A site manager asks about a construction site: "{question}"

What the patrolling robot's memory says (checked facts, one per line):
{facts}

The photos are the robot's own, labelled: {photos}.

Write the answer in {language}: 2 to 4 short sentences a site worker understands. Use only the facts \
above (you may add what a photo plainly shows). Name objects by their id. Say what is still open. \
Something not seen was not seen in the patrols: do not say it is absent. Never say the site is safe or \
certified: a qualified person decides.{changes}"""
CHANGES_RULE = (
    " The question is about changes: report only the changes listed above, with the words used there "
    "(new is new, not moved); anything not listed did not change."
)
ANSWER_SCHEMA = {
    "type": "object",
    "additionalProperties": False,
    "required": ["answer"],
    "properties": {"answer": {"type": "string"}},
}
OBJECT_ID = re.compile(r"\b[A-Z]{3}-\d{3}\b")
FINE = re.compile(
    r"in order|in ordnung|functional|funktion|working|confirmed|bestätigt|no (issue|problem)|kein(e)? (mangel|problem)|\bok\b",
    re.I,
)
DOUBT = re.compile(
    r"\bopen\b|offen|\bnot\b|nicht|missing|fehlt|unreadable|unlesbar|unclear|unklar|\bno\b|\bkein", re.I
)
SWEEPING = re.compile(r"\ball\b|\balle\b|everything|alles|the rest|der rest|other equipment|übrigen", re.I)
CERTIFIES = re.compile(
    r"\b(is|are) (completely |fully )?safe\b|\bist (vollständig |komplett )?sicher\b|"
    r"\bsind (vollständig |komplett )?sicher\b|certif|zertifiz",
    re.I,
)


class Photo:
    """A keyframe file as the vision-model client takes frames (name + jpeg())."""

    def __init__(self, path, name):
        self.path, self.name = Path(path), name

    def jpeg(self):
        return self.path.read_bytes()


def coverage(found):
    """covered: every kind the question is about was found, with nothing open; open: all found,
    but a checklist row is open, or an object is gone from its place or was not seen in the latest patrol; partly: some kinds not found;
    not_covered: none found. (Unverified is no reason: without a vision check nothing is.)"""
    deciding = [o for o in found["objects"] if o["deciding"]]
    kinds = {o["kind"] for o in deciding if o["present"]}
    if not found["patrols"] and not kinds:
        return "unknown"
    if not kinds:
        return "not_covered"
    if found["not_found"]:
        return "partly"
    doubtful = any(
        not o["present"]
        or o["latest_patrol_state"] == "not_seen"
        or (o["checklist"] and o["checklist"]["open"])
        for o in deciding
    )
    return "open" if doubtful else "covered"


def ask(memory, question, site=None, vlm=None, lang=None):
    """The answer to `question` with its evidence: {answer, coverage, points, evidence, query, by}."""
    lang = lang or language(question)
    memory_map = memory.latest(site)
    query = plan(question, vlm)
    if memory_map is None:
        text = {
            "en": "No patrol has stored anything yet: the robot has not mapped this site.",
            "de": "Noch keine Patrouille hat etwas gespeichert: der Roboter hat diese Baustelle noch nicht erfasst.",
        }[lang]
        return {
            "answer": text,
            "coverage": "unknown",
            "points": [],
            "evidence": [],
            "query": query.__dict__,
            "by": "memory",
            "site": site,
            "patrols": [],
        }
    found = facts(memory_map, query, lang)
    result, by = template(found, lang, query), "template"
    # The model writes the summary; the evidence points stay the checked facts. A change question's
    # facts are a short exact list: there the 8B model only added things (hall recording), so not asked.
    if vlm is not None and not query.changes:
        try:
            summary, why = _model_answer(vlm, memory_map, question, found, lang, result, query.changes)
            if why is None:
                result["answer"], by = summary, getattr(vlm, "model", "model")
            else:
                found["model_error"] = f"summary not used ({why}): {summary}"
        except Exception as error:  # an unreachable or confused model: the template answers
            found["model_error"] = str(error)[:200]
    known = {o["id"] for o in found["objects"]}
    for point in result["points"]:
        point["objects"] = [i for i in point.get("objects", []) if i in known]
    result["coverage"] = None if query.changes else coverage(found)  # counted, not the model's word
    cited = {i for p in result["points"] for i in p["objects"]}
    evidence = sorted(
        (o for o in found["objects"] if o["id"] in cited or (o["deciding"] and not query.changes)),
        key=lambda o: not o["deciding"],
    )
    return {
        **result,
        "evidence": evidence,
        "not_found": found["not_found"],
        "query": query.__dict__,
        "by": by,
        "site": found["site"],
        "map": memory_map.index,
        "patrols": found["patrols"],
        "coverage_detail": found["coverage"],
        "changes": found["changes_in_latest_patrol"],
        "path": memory_map.patrols[-1].get("path", []) if memory_map.patrols else [],
        "model_error": found.get("model_error"),
    }


def _model_answer(vlm, memory_map, question, found, lang, written, changes=False):
    """The model's summary of the template's facts and why it is not used (None: used): it names
    an object it was not given, calls the site safe, or calls an object with an open item in order."""
    photos, labelled = [], []
    for site_object in sorted(found["objects"], key=lambda o: not o["deciding"]):
        for photo in site_object["photos"][:1]:
            if len(photos) < MAX_PHOTOS:
                photos.append(Photo(memory_map.folder / photo["file"], photo["id"]))
                labelled.append(f"photo {len(photos)} shows {site_object['id']} ({site_object['label']})")
    lines = [written["answer"]] + [point["text"] for point in written["points"]]
    prompt = ANSWER_PROMPT.format(
        question=question,
        facts="\n".join(f"- {line}" for line in lines),
        photos="; ".join(labelled) or "none",
        language={"de": "German", "en": "English"}[lang],
        changes=CHANGES_RULE if changes else "",
    )
    answer = vlm.ask(prompt, photos, "recall", ANSWER_SCHEMA, quick=False)
    text = (answer or {}).get("answer", "").strip() if isinstance(answer, dict) else ""
    if not text:
        raise ValueError("empty answer")
    unknown = set(OBJECT_ID.findall(text)) - {o["id"] for o in found["objects"]}
    if unknown:
        return text, f"names {', '.join(sorted(unknown))}"
    if CERTIFIES.search(text):
        return text, "calls the site safe"
    if praises_open(text, found):
        return text, "calls an object with an open item in order"
    return text, None


def praises_open(text, found):
    """A sentence calling an object with an open row (or one gone or not seen) in order."""
    doubtful = {
        o["id"]
        for o in found["objects"]
        if (o["checklist"] and o["checklist"]["open"])
        or not o["present"]
        or o["latest_patrol_state"] == "not_seen"
    }
    for sentence in re.split(r"(?<=[.!?;])\s+", text):
        if not FINE.search(sentence) or DOUBT.search(sentence):
            continue
        named = set(OBJECT_ID.findall(sentence))
        if doubtful & named or (doubtful and not named and SWEEPING.search(sentence)):
            return True
    return False


def _when(ref, lang):
    """A patrol as its id and local start time: "HALL-2 (14:05)"."""
    started = stamp(ref.get("started"))
    if started is None:
        return ref["patrol"]
    local = started.astimezone()
    return (
        f"{ref['patrol']} ({local:%d.%m. %H:%M})"
        if lang == "de"
        else f"{ref['patrol']} ({local:%d %b %H:%M})"
    )


def _open_row(code, row, de):
    """An open checklist row. Its text is the requirement as a statement ("the inspection is not
    overdue"): said alone it reads as met, so without a remark it is quoted as not confirmed."""
    if not row:
        return code
    if row.get("remark"):
        return f"{code}: {row['remark'].rstrip('.')}"
    text = (row.get("text") or "").rstrip(".")
    return f"{code} nicht bestätigt: „{text}“" if de else f'{code} not confirmed: "{text}"'


def _where(position):
    return f"({position[0]:.1f}, {position[1]:.1f}) m" if position else "?"


def template(found, lang, query):
    """The answer written from the facts without a model."""
    de = lang == "de"
    points = []
    shown = [o for o in found["objects"] if o["deciding"]]
    related = [o for o in found["objects"] if not o["deciding"]]
    for o in shown + related[:MAX_RELATED]:
        first, last = o["first_patrol"], o["last_patrol"]
        if de:
            text = f"{o['label']} {o['id']} bei {_where(o['position'])}"
            if first:
                text += f", zuerst gesehen in {_when(first, lang)}" + (
                    f", zuletzt in {_when(last, lang)}" if last and last != first else ""
                )
        else:
            text = f"{o['label'].capitalize()} {o['id']} at {_where(o['position'])}"
            if first:
                text += f", first seen in {_when(first, lang)}" + (
                    f", last seen in {_when(last, lang)}" if last and last != first else ""
                )
        state = o["latest_patrol_state"]
        if state:
            text += {
                "en": {
                    "new": " (new in the latest patrol)",
                    "moved": " (gone from its place in the latest patrol)",
                    "back": " (back in its place)",
                    "not_seen": " (not seen in the latest patrol)",
                    "seen": "",
                },
                "de": {
                    "new": " (neu in der letzten Patrouille)",
                    "moved": " (in der letzten Patrouille nicht mehr an seinem Platz)",
                    "back": " (wieder an seinem Platz)",
                    "not_seen": " (in der letzten Patrouille nicht gesehen)",
                    "seen": "",
                },
            }[lang][state]
        if not o["present"]:
            text += (" Nicht mehr an seinem Platz" if de else " Gone from its place") + (
                (
                    f", gesehen bei {_where(o['moved'][-1]['to'])}"
                    if de
                    else f", seen at {_where(o['moved'][-1]['to'])}"
                )
                if o["moved"] and o["moved"][-1].get("to")
                else ""
            )
        sheet = o["checklist"]
        if sheet and sheet["open"]:
            rows = {r["code"]: r for r in sheet["rows"]}
            details = "; ".join(_open_row(code, rows.get(code), de) for code in sheet["open"])
            text += f". Offen: {details}" if de else f". Open: {details}"
        elif sheet and sheet["status"]:
            text += f". Prüfliste: {sheet['status']}" if de else f". Checklist: {sheet['status']}"
        if not o["deciding"]:
            text += (
                " (Bezug: Absturzgefahr)"
                if de and o["kind"] == "ladder"
                else " (Bezug)"
                if de
                else " (related: fall risk)"
                if o["kind"] == "ladder"
                else " (related)"
            )
        points.append({"text": text + ".", "objects": [o["id"]]})
    if len(related) > MAX_RELATED:
        rest, label = len(related) - MAX_RELATED, related[0]["label"]
        points.append(
            {
                "text": (f"… und {rest} weitere ({label})." if de else f"… and {rest} more ({label})."),
                "objects": [],
            }
        )
    for c in found.get("candidates", []):
        label = found["kinds"][c["kind"]]
        if de:
            text = (
                f"Ein {label}-Kandidat bei {_where(c['position'])} wurde von der Bildprüfung abgelehnt."
                if c["rejected"]
                else f"Unbestätigter {label}-Kandidat bei {_where(c['position'])} ({c['sightings']}x gesehen)."
            )
        else:
            text = (
                f"A {label} candidate at {_where(c['position'])} was rejected by the vision check."
                if c["rejected"]
                else f"Unconfirmed {label} candidate at {_where(c['position'])} (seen {c['sightings']}x)."
            )
        points.append({"text": text, "objects": []})
    cover = found["coverage"]
    for kind in found["not_found"]:
        label = found["kinds"][kind]
        if not cover["patrols"]:  # a map from before patrols were recorded
            points.append(
                {
                    "text": f"Kein {label} in der Objektkarte." if de else f"No {label} in the object map.",
                    "objects": [],
                }
            )
            continue
        text = (
            f"Kein {label} in {cover['patrols']} Patrouille(n) gesehen ({cover['frames']} Bilder, {cover['path_m']} m Weg)."
            if de
            else f"No {label} seen in {cover['patrols']} patrol(s) ({cover['frames']} frames, {cover['path_m']} m walked)."
        )
        points.append({"text": text, "objects": []})
    deciding = [o for o in found["objects"] if o["deciding"]]
    if query.changes:
        return _changes(found, lang, points)
    labels = ", ".join(sorted({o["label"] for o in deciding if o["present"]}))
    gone = [o for o in deciding if not o["present"]]
    deciding = [o for o in deciding if o["present"]]
    missing = ", ".join(found["kinds"][k] for k in found["not_found"])
    if de:
        answer = f"Gefunden: {labels}." if deciding else "Der Roboter hat dazu nichts gefunden."
        if gone:
            answer += f" Nicht mehr an seinem Platz: {', '.join(o['id'] for o in gone)}."
        if missing:
            answer += f" Nicht gesehen: {missing}."
        if any(o["checklist"] and o["checklist"]["open"] for o in deciding):
            answer += " Einige Prüfpunkte sind offen."
        answer += " Ob das ausreicht, entscheidet eine befähigte Person."
    else:
        answer = f"Found: {labels}." if deciding else "The robot found nothing for this."
        if gone:
            answer += f" Gone from its place: {', '.join(o['id'] for o in gone)}."
        if missing:
            answer += f" Not seen: {missing}."
        if any(o["checklist"] and o["checklist"]["open"] for o in deciding):
            answer += " Some checklist items are still open."
        answer += " Whether that is enough is for a qualified person to decide."
    return {"answer": answer, "coverage": "unknown", "points": points}


CHANGE_WORDS_OUT = {
    "en": {"new": "new", "moved": "gone from its place", "back": "back in its place", "not_seen": "not seen"},
    "de": {
        "new": "neu",
        "moved": "nicht mehr an seinem Platz",
        "back": "wieder an seinem Platz",
        "not_seen": "nicht gesehen",
    },
}


def _changes(found, lang, points):
    """Template answer to "what changed": the latest patrol against the ones before."""
    de, latest = lang == "de", found["latest_patrol"]
    changes = found["changes_in_latest_patrol"]
    if not latest:
        return {
            "answer": "Noch keine Patrouille." if de else "No patrol yet.",
            "coverage": "unknown",
            "points": [],
        }
    if len(found["patrols"]) < 2:
        text = (
            f"{latest['patrol']} ist die erste Patrouille: alles ist neu."
            if de
            else f"{latest['patrol']} is the first patrol: everything in it is new."
        )
        return {"answer": text, "coverage": "unknown", "points": points}
    labels = {o["id"]: o["label"] for o in found["objects"]}
    change_points = []
    for change in changes:
        label = labels.get(change["id"], LABELS[lang][change["kind"]])
        text = f"{label[:1].upper()}{label[1:]} {change['id']} at {_where(change['position'])}: {CHANGE_WORDS_OUT[lang][change['state']]}"
        if de:
            text = f"{label} {change['id']} bei {_where(change['position'])}: {CHANGE_WORDS_OUT[lang][change['state']]}"
        if change.get("moved_to"):
            text += (
                f", jetzt bei {_where(change['moved_to'])}"
                if de
                else f", now at {_where(change['moved_to'])}"
            )
        change_points.append({"text": text + ".", "objects": [change["id"]]})
    if de:
        answer = (
            f"In {latest['patrol']} hat sich {len(changes)} Mal etwas geändert gegenüber den Runden davor."
            if changes
            else f"In {latest['patrol']} war alles wie in den Runden davor."
        )
    else:
        answer = (
            f"{latest['patrol']} found {len(changes)} change(s) against the patrols before."
            if changes
            else f"In {latest['patrol']} everything was as in the patrols before."
        )
    return {"answer": answer, "coverage": "unknown", "points": change_points}
