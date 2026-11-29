"""What each patrol saw: the time axis of the object map.

`objects.json` holds the site as it is now (where each object is, when it was first and last seen).
What it cannot say is *when* things changed: which patrol first found the hydrant, in which one the
first-aid kit was missing, where the robot walked when it found nothing. `PatrolHistory` adds that:
one JSON line per patrol, appended to `history.jsonl` next to `objects.json` when the patrol ends.

Each line holds the patrol's id and wall-clock times, the robot's path (one point every
PATH_STEP metres, in the map frame: what the patrol covered, so "not seen" can be told from "not
looked"), and every object of the map with what this patrol made of it:

  new       first found by this patrol
  seen      known before and seen again
  moved     known before, judged gone from its place (and, if found elsewhere, `moved_to`)
  back      had been judged gone, seen in its place again
  not_seen  known before, not seen this time (the robot may not have looked)

with the keyframes this patrol added and the checklist it read, if any. Patrols are ordered by
`seq` (the line number), not by frame stamps: replays of one recording carry the same stamps.

Wall-clock times are what a person asks about ("since yesterday"); frame stamps stay in the
keyframes. Read by `recall.py`.
"""

import json
import math
import time
from datetime import datetime, timezone
from pathlib import Path

PATH_STEP = 0.5  # metres between kept path points
LIVE_EVERY = 5.0  # seconds between rewrites of the running patrol's record (history-live.json)
TRACKED = {
    "object_moved",
    "object_back",
    "object_rejected",
    "object_relabelled",
    "object_merged",
    "object_verified",
    "checklist",
    "protocol",
    "localisation_suspect",
    "localisation_anchored",
}


def now():
    """Current UTC time as an ISO-8601 string to the second."""
    return datetime.now(timezone.utc).isoformat(timespec="seconds")


def valid(row):
    """A patrol record as written here (a hand-edited or foreign line is skipped, never fatal)."""
    return (
        isinstance(row, dict)
        and isinstance(row.get("objects"), list)
        and all(isinstance(o, dict) and {"id", "kind", "state"} <= o.keys() for o in row["objects"])
    )


def read(folder, live=False):
    """The patrols recorded in `folder`, oldest first; with `live`, also the one still running
    (history-live.json, marked "live": true) as the latest."""
    path = Path(folder) / "history.jsonl"
    rows = []
    for line in path.read_text().splitlines() if path.is_file() else []:
        try:
            row = json.loads(line)
        except ValueError:
            continue  # a line cut short by a crash
        if valid(row):
            rows.append(row)
    running = Path(folder) / "history-live.json"
    if live and running.is_file():
        try:
            record = json.loads(running.read_text())
        except ValueError:
            return rows
        if not valid(record):
            return rows
        if rows and rows[-1].get("patrol") == record.get("patrol"):
            record = merge(rows.pop(), record)  # a restarted process of a patrol already recorded
        else:
            record["seq"] = len(rows) + 1
        rows.append({**record, "live": True})
    return rows


class PatrolHistory:
    """Collects one patrol from the store's events; `close()` appends it to the object map's folder."""

    def __init__(self, store, objects, keyframes, mission, site=None, map_id=None, survey=None):
        self.store, self.objects, self.keyframes, self.survey = store, objects, keyframes, survey
        self.mission, self.site, self.map_id = mission, site, map_id
        self.folder = objects.path.parent
        self.started = now()
        self.known = {o.id for o in objects.all()}  # objects from earlier patrols
        self.had_keyframes = {k.id for k in self._keyframes()}
        self.path, self.frames, self.events = [], 0, []
        self.closed = False
        self._written = 0.0
        try:
            recover(self.folder)
        except Exception:
            pass  # an unreadable leftover must not keep the patrol from starting
        store.subscribe(self.on_event)

    def _keyframes(self):
        with self.keyframes._lock:
            return list(self.keyframes._frames)

    def on_event(self, event):
        try:
            self._on_event(event)
        except Exception:
            pass  # the record is for questions afterwards: it must never stop the patrol

    def _on_event(self, event):
        kind = event.get("kind")
        if kind == "look":
            self.frames += 1
            pose = event.get("pose")
            if pose and (not self.path or math.dist(pose[:2], self.path[-1][:2]) >= PATH_STEP):
                self.path.append([round(pose[0], 2), round(pose[1], 2)])
        elif kind in TRACKED:
            self.events.append({k: v for k, v in event.items() if k not in ("announced",)})
        if kind in TRACKED or kind == "object_found" or time.monotonic() - self._written >= LIVE_EVERY:
            self.write_live()

    def write_live(self):
        """The running patrol as history-live.json, so questions asked during it see it."""
        if self.closed:
            return
        self._written = time.monotonic()
        try:
            temporary = self.folder / "history-live.tmp"
            temporary.write_text(json.dumps(self.record(), ensure_ascii=False))
            temporary.replace(self.folder / "history-live.json")
        except Exception:
            pass  # a record for questions must never stop the patrol

    def record(self):
        """This patrol as a dict (also usable before the end, for a live view)."""
        seen_now = getattr(self.survey, "seen_now", {}) if self.survey else {}
        moved = {e["object"]: e for e in self.events if e["kind"] == "object_moved"}
        back = {e["object"] for e in self.events if e["kind"] == "object_back"}
        added = {}
        for keyframe in self._keyframes():
            if keyframe.id not in self.had_keyframes:
                added.setdefault(keyframe.object_id, []).append(keyframe.id)
        objects = []
        for site_object in self.objects.all():
            seen = seen_now.get(site_object.id, 0)
            if site_object.id not in self.known:
                state = "new"
            elif site_object.id in moved:
                state = "moved"
            elif site_object.id in back:
                state = "back"
            elif seen:
                state = "seen"
            else:
                state = "not_seen"
            entry = {
                "id": site_object.id,
                "kind": site_object.kind,
                "position": site_object.position,
                "state": state,
                "seen": seen,
                "status": site_object.status,
                "verified": site_object.verified,
                "keyframes": added.get(site_object.id, []),
            }
            if site_object.id in moved and moved[site_object.id].get("seen_at"):
                entry["moved_to"] = moved[site_object.id]["seen_at"]  # where it was seen instead
            result = site_object.result or {}
            if self.mission and result.get("mission") == self.mission:
                entry["checklist"] = {
                    k: result[k] for k in ("form", "status", "open", "sheet") if k in result
                }
                entry["checklist"]["data"] = str(Path(self.store.root).resolve())
            objects.append(entry)
        return {
            "patrol": self.mission,
            "site": self.site,
            "map": self.map_id,
            "started": self.started,
            "ended": now(),
            "frames": self.frames,
            "path": self.path,
            "objects": objects,
            "events": self.events,
        }

    def close(self):
        """Append this patrol to history.jsonl; never raises (the patrol's own end comes after it)."""
        try:
            return self._close()
        except Exception as error:
            try:
                self.store.emit("error", stage="history", message=str(error)[:300])
            except Exception:
                pass
            return None

    def _close(self):
        """Append this patrol to `history.jsonl` (once). A patrol run as two processes (survey, then
        inspect with the same mission) stays one line: the second adds to the first."""
        if self.closed:
            return None
        self.closed = True
        self.store.unsubscribe(self.on_event)
        record, rows = self.record(), read(self.folder)
        if rows and self.mission and rows[-1].get("patrol") == self.mission:
            record = merge(rows.pop(), record)
        else:
            record["seq"] = len(rows) + 1
        rows.append(record)
        temporary = self.folder / "history.tmp"
        temporary.write_text("".join(json.dumps(row, ensure_ascii=False) + "\n" for row in rows))
        temporary.replace(self.folder / "history.jsonl")
        (self.folder / "history-live.json").unlink(missing_ok=True)
        return record


def recover(folder):
    """A patrol whose process ended without close() (TERM, a kill, out of memory) left its live
    record: it becomes its history line, so the next patrol does not take its objects for old."""
    running = Path(folder) / "history-live.json"
    if not running.is_file():
        return None
    try:
        record = json.loads(running.read_text())
    except ValueError:
        record = None
    if not valid(record):
        running.unlink(missing_ok=True)
        return None
    rows = read(folder)
    if rows and rows[-1].get("patrol") == record.get("patrol"):
        record = merge(rows.pop(), record)
    else:
        record["seq"] = len(rows) + 1
    record["recovered"] = True
    rows.append(record)
    temporary = Path(folder) / "history.tmp"
    temporary.write_text("".join(json.dumps(row, ensure_ascii=False) + "\n" for row in rows))
    temporary.replace(Path(folder) / "history.jsonl")
    running.unlink(missing_ok=True)
    return record


def merge(first, second):
    """One patrol recorded twice (two processes, or a restart): the second's objects, keeping what
    the first made of each (an object the first process found is new to the patrol)."""
    before = {o["id"]: o for o in first["objects"]}
    for entry in second["objects"]:
        old = before.get(entry["id"])
        if old and (old["state"] == "new" or entry["state"] == "not_seen"):
            entry["state"] = old["state"]
            entry["seen"] = old.get("seen", 0) + entry.get("seen", 0)
        if old:
            had = old.get("keyframes", [])
            entry["keyframes"] = had + [k for k in entry.get("keyframes", []) if k not in had]
            if "checklist" in old and "checklist" not in entry:
                entry["checklist"] = old["checklist"]
            if "moved_to" in old and "moved_to" not in entry:
                entry["moved_to"] = old["moved_to"]
    return {
        **second,
        "seq": first.get("seq", second.get("seq")),
        "started": first.get("started", second.get("started")),
        "frames": first.get("frames", 0) + second.get("frames", 0),
        "path": first.get("path", []) + second.get("path", []),
        "events": first.get("events", []) + second.get("events", []),
    }
