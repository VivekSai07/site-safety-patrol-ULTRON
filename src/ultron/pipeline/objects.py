"""The object map: every ladder, extinguisher, hydrant and first-aid kit found so far.

Saved to `objects.json` after every change, so the survey can stop at any moment and a
later run (or the inspection stage) picks up exactly where it was.
"""

import json
import math
import threading
from pathlib import Path

import numpy as np

from . import voxels as v3
from .catalog import KINDS
from .lift import CELL
from .types import SiteObject

TRACK_JUMP = 3.0  # radii: a tracked object that moves this far in the map is a tracker mix-up
MERGE_REACH = 2.0  # radii: a weak object this close to a strong one of its kind is the same thing
RELATIVELY_WEAK = 0.25  # an object with under this share of a neighbour's sightings is its fragment
AMBIGUOUS = object()
SAME_SIGHTING_GAP = 6.0  # seconds: without positions, detections this close in time are one object
# Footprints. On the hall recording the footprints of one wall box seen on the robot's two passes
# lie up to 0.32 m apart (pose and extrinsics error), while the two ladders, 3 m apart, are 1.6 m
# apart edge to edge: a margin of 0.4 m joins the first and keeps the second apart.
REPEATED = 2  # sightings a cell needs before it belongs to an object's footprint ...
# ... and this share of all the object's sightings: otherwise rare stray cells pile up over many
# patrols (on the recording the A-frame grew from 1.2 x 2.1 m to 2.2 x 3.8 m over six replays; with
# the share it stays 1.2-1.3 x 2.0-2.1 m)
REPEATED_SHARE = 0.05
MARGIN = 4  # cells around a footprint that still count as touching it
MIN_SHARE = 0.2  # of a sighting's cells that must touch a footprint for the sighting to be that object
# Two objects known to be different, standing closer than MARGIN (identical ladders 0.3 m apart),
# both touch a sighting of either. Seen together from further away, each also picks up a few cells
# of the other. The sighting then belongs to the one that holds the cells under it strongly.
CLEARLY_MORE = 2.0  # times the other's support
MIN_SUPPORT = 0.2  # of the object's strongest cell, on average under the sighting
ON_TOP = 0.8  # of a fragment's cells inside a neighbour's footprint: a part of it, even if seen apart
# 3D (voxels.py). A sighting with depth points is matched by where they lie in space; floor cells
# and radii decide only for objects without voxels (stored before, or seen without depth).
# On the demo-room replays almost every sighting given to the wrong ladder came by the detector's
# track id (52 of 57 and 364 of 366 on two recordings): the tracker keeps an id across neighbours
# 0.3-1.4 m apart, inside TRACK_JUMP. With voxels the track id is a hint the geometry must confirm.
MATCH = 0.3  # share of a sighting's voxel weight within a voxel of an object's core voxels
CLOSE = 0.2  # share within a coarse voxel (0.3-0.6 m): may be a new face of that object (see SIZE)
TRACK_AGREES = 0.5  # the tracked object holds at least this share of the best object's support
RIVAL = 0.7  # a second object (seen apart from the best) with this share of its support: unclear
REACH = 8  # voxels: objects further than this from a sighting are not scored
# Seconds unseen before an object is matched after alignment (pose drift on a revisit). On the hall
# recording the robot's second pass meets the wall boxes 9 s after the first, 0.3 m off.
REVISIT_AGE = 5.0
ALIGNED = 0.5  # support after alignment ...
ALIGN_GAIN = 0.2  # ... and this much more than without
MERGE_3D = 0.6  # of the smaller object's voxels next to the other's, after alignment: one object
REVISIT_KEEP = 10.0  # seconds a revisit's alignment is applied to that object's next sightings
MERGE_CLOSE = 0.6  # of the smaller object's voxels within a coarse voxel of the other's ...
MERGE_HOLD = 0.12  # ... and support strength (either way) at least this: pieces of one object
# A face of an object seen for the first time (an A-frame from its end after its side) lies up to
# a metre from the faces seen before, touching them only at a corner. It joins the one object it is
# close to (CLOSE) if the two together are still the size of one: their core's horizontal extent at
# most SIZE x the kind's extent (two A-frames 0.3 m apart together are 3 m across; one is 1.4 m).
SIZE = 1.5
LYING_LENGTH = 4.0  # metres: the extent of a kind that may lie, for a sighting flat on the floor
LOW = 0.4  # metres: a sighting whose voxels all stay below this is flat on the floor
SAME_HEIGHT = 0.5  # height bands (5-95 % of voxels) of two faces of one object overlap this much


def _cell(key):
    i, j = key.split(",")
    return int(i), int(j)


def footprint(site_object):
    """The floor cells an object was seen covering more than once (all while it has one sighting)."""
    need = max(REPEATED, REPEATED_SHARE * site_object.sightings) if site_object.sightings >= REPEATED else 1
    return np.array([_cell(k) for k, n in site_object.cells.items() if n >= need], dtype=int).reshape(-1, 2)


def touching(cells, area, margin=MARGIN):
    """Share of `cells` lying within `margin` cells of `area` (both arrays of [i, j])."""
    cells = np.asarray(cells, dtype=int).reshape(-1, 2)
    if not len(cells) or not len(area):
        return 0.0
    gap = np.abs(cells[:, None, :] - area[None, :, :]).max(axis=2).min(axis=1)
    return float((gap <= margin).mean())


def support(cells, site_object):
    """How strongly `site_object`'s footprint holds `cells`: for each, the count of its strongest
    cell at most one cell away, as a share of the object's strongest cell; averaged."""
    counts = site_object.cells
    if not counts or not len(cells):
        return 0.0
    top = max(counts.values())
    near = [
        max(counts.get(f"{i + di},{j + dj}", 0) for di in (-1, 0, 1) for dj in (-1, 0, 1)) for i, j in cells
    ]
    return float(np.mean(near)) / top


def offset(cells, area):
    """Mean shift in metres from each of `cells` to the nearest cell of `area`: how far a view of
    an object lies from where its stored footprint says, whichever face of it the view shows."""
    cells = np.asarray(cells, dtype=int).reshape(-1, 2)
    gaps = cells[:, None, :] - area[None, :, :]
    nearest = gaps[np.arange(len(cells)), (gaps**2).sum(axis=2).argmin(axis=1)]
    return nearest.mean(axis=0) * CELL


TWO_VOXELS = v3._deltas(2)


def same_height(keys, more):
    """Do two voxel sets span much the same heights (5-95 % bands)? A ladder lying across a standing
    one's feet does not; reflections standing in a glass wall above a ladder lying below it do not."""
    low = [np.percentile(v3.unpack(k)[:, 2], (5, 95)) for k in (keys, more)]
    shared = min(low[0][1], low[1][1]) - max(low[0][0], low[1][0]) + 1
    spanned = max(low[0][1], low[1][1]) - min(low[0][0], low[1][0]) + 1
    return shared >= SAME_HEIGHT * spanned


def one_size(kind, keys, more):
    """Could two voxel sets be faces of one object of `kind`? Spanning the same heights, and together
    no larger than one (horizontal extent, 3-97 % of the voxels; a kind that may lie is allowed a
    lying ladder's length when the added voxels are flat)."""
    if not same_height(keys, more):
        return False
    ijk = np.concatenate([v3.unpack(keys), v3.unpack(more)])
    low, high = np.percentile(ijk[:, :2], (3, 97), axis=0)
    span = (high - low + 1) * v3.VOXEL
    extent = KINDS[kind].extent
    if KINDS[kind].lying and (v3.unpack(more)[:, 2].max() + 1) * v3.VOXEL <= LOW:
        extent = max(extent, LYING_LENGTH)
    return float(np.hypot(*span)) <= SIZE * extent


def _centre(site_object):
    cells = footprint(site_object)
    return (
        [round(float(v), 3) for v in (cells.mean(axis=0) + 0.5) * CELL]
        if len(cells)
        else site_object.position
    )


def _join(target, other, voxel_map=None):
    """Add `other`'s sightings, footprint and voxels to `target`."""
    if voxel_map is not None:
        voxel_map.join(target.id, other.id)
    target.sightings += other.sightings
    target.views += other.views
    target.detected += other.detected
    for side, (views, detected) in other.sides.items():
        mine = target.sides.setdefault(side, [0, 0])
        mine[0], mine[1] = mine[0] + views, mine[1] + detected
    for key, count in other.cells.items():
        target.cells[key] = target.cells.get(key, 0) + count
    if target.cells:
        target.position = _centre(target)


class ObjectMap:
    """The persistent object map (`objects.json` plus a voxel sidecar); thread-safe."""

    def __init__(self, root):
        self.path = Path(root) / "objects.json"
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self._lock = threading.RLock()
        saved = json.loads(self.path.read_text()) if self.path.is_file() else []
        self._objects = {item["id"]: SiteObject(**item) for item in saved}
        self.voxels = v3.VoxelMap(self.path.with_name("voxels.npz"))  # 3D sidecar, saved now and then
        for stale in set(self.voxels.objects) - set(self._objects):
            self.voxels.drop(stale)
        self._revisit = {}  # id -> (4x4 map transform, stamp): this revisit's drift, applied to the next sightings
        self.matched_solid = (
            None  # the sighting as stored with the last match (moved by a revisit's alignment)
        )
        self.last_match = (
            None  # how the last sighting was matched: ("3d" | "tracker" | "aligned" | "new" | ..., detail)
        )

    def _save(self):
        temporary = self.path.with_suffix(".tmp")
        temporary.write_text(
            json.dumps([o.to_json() for o in self._objects.values()], ensure_ascii=False, indent=1)
        )
        temporary.replace(self.path)

    def all(self):
        return list(self._objects.values())

    def get(self, object_id):
        return self._objects.get(object_id)

    def pending(self, min_sightings=3, again=()):
        """Objects found but not yet inspected, in the order they were found, and those in `again`
        that an earlier patrol inspected (or could not reach).

        A single sighting is not trusted: detectors produce one-off false hits. An object the vision
        model confirmed is, however few its sightings (the sweep adds objects from two).
        """
        return [
            o
            for o in self._objects.values()
            if (o.sightings >= min_sightings or o.verified)
            and (o.status == "FOUND" or o.status in ("INSPECTED", "UNREACHABLE") and o.id in again)
        ]

    def _new_id(self, kind):
        number = sum(o.kind == kind for o in self._objects.values()) + 1
        while f"{KINDS[kind].prefix}-{number:03}" in self._objects:
            number += 1  # after a merge the count no longer gives a free number
        return f"{KINDS[kind].prefix}-{number:03}"

    def _match_footprint(self, kind, sighting, exclude):
        """The object whose footprint the sighting's cells touch most; objects without a
        footprint yet are matched by the old radius rule."""
        radius = KINDS[kind].same_object_radius
        scored = []
        for o in self._objects.values():
            if o.kind != kind or o.id in exclude:
                continue
            area = footprint(o)
            if len(area):
                share = touching(sighting.cells, area)
            else:
                share = 1.0 if o.position and math.dist(o.position, sighting.position) <= radius else 0.0
            if share >= MIN_SHARE:
                scored.append((share, o))
        scored.sort(key=lambda item: -item[0])
        if len(scored) > 1 and scored[1][1].id in scored[0][1].apart and scored[1][0] * 2 > scored[0][0]:
            # Touches two objects known to be different about equally: the one it lies on, if clear.
            cells = np.asarray(sighting.cells, dtype=int).reshape(-1, 2)
            held = sorted(((support(cells, o), o) for _, o in scored[:2]), key=lambda item: -item[0])
            if held[0][0] >= MIN_SUPPORT and held[0][0] >= CLEARLY_MORE * held[1][0]:
                return held[0][1]
            return AMBIGUOUS
        return scored[0][1] if scored else None

    def _candidates3d(self, kind, sight, exclude):
        """[(support, close, object, voxels or None)] of objects of `kind` near the sighting. Objects
        without voxels are scored by floor cells (or radius) as before."""
        found = []
        cells = sight.cells()
        radius = KINDS[kind].same_object_radius
        middle = v3.centres(sight.keys)[:, :2].mean(axis=0)
        for o in self._objects.values():
            if o.kind != kind or o.id in exclude:
                continue
            voxels = self.voxels.get(o.id)
            if voxels is not None and voxels.counts:
                if not v3.reach(sight, voxels, REACH + 6):
                    continue
                hit, close = v3.support(sight, voxels, o.sightings)
                drift = self.drift(o.id, sight.stamp)
                if drift is not None:
                    shifted = v3.moved(sight, drift)
                    hit2, close2 = v3.support(shifted, voxels, o.sightings)
                    if hit2 > hit:  # seen as on its revisit just before: the same drift
                        found.append((hit2, close2, o, voxels, shifted, drift))
                        continue
                if not v3.reach(sight, voxels, REACH):
                    continue
                found.append((hit, close, o, voxels))
                continue
            area = footprint(o)
            if len(area):
                share = touching(cells, area)
            else:
                share = 1.0 if o.position and math.dist(o.position, middle) <= radius else 0.0
            if share >= MIN_SHARE:
                found.append((share, share, o, None))
        return sorted(found, key=lambda c: -c[0])

    def _one_size(self, kind, sight, voxels, sightings):
        """Would the sighting and the object together still be the size of one object of `kind`?"""
        return one_size(kind, voxels.core(sightings)[0], sight.keys)

    def _match3d(self, kind, sight, exclude, known, stamp):
        """The object a sighting with voxels belongs to, None (new) or AMBIGUOUS."""
        scored = self._candidates3d(kind, sight, exclude)
        self.scored = [(c[2].id, round(c[0], 2), round(c[1], 2)) for c in scored[:3]]  # for diagnostics
        self.matched_solid = None
        found = self._decide3d(kind, sight, scored, exclude, known, stamp)
        if found is not None and found is not AMBIGUOUS and self.matched_solid is None:
            chosen = next((c for c in scored if c[2] is found), None)
            if chosen is not None and len(chosen) > 4:  # matched with this revisit's drift applied
                self.matched_solid = chosen[4]
                self._revisit[found.id] = (chosen[5], stamp)
        return found

    def drift(self, object_id, stamp):
        """The map transform lining this revisit's view of the object up with what is stored (pose drift
        since it was last seen), while the revisit lasts; None otherwise. Photos of it are checked with
        the camera moved by it."""
        found = self._revisit.get(object_id)
        if found is None or not 0 <= stamp - found[1] <= REVISIT_KEEP:
            return None
        return found[0]

    def _decide3d(self, kind, sight, scored, exclude, known, stamp):
        best = scored[0] if scored else None
        tracked = next((c for c in scored if c[2].id == known), None) if known not in exclude else None
        if tracked is not None:
            if tracked[0] >= MATCH and tracked[0] >= TRACK_AGREES * best[0]:
                self.last_match = ("tracker", round(tracked[0], 2))
                return tracked[2]
            if (
                tracked[1] >= CLOSE
                and (best[0] < MATCH or best is tracked)
                and (tracked[3] is None or self._one_size(kind, sight, tracked[3], tracked[2].sightings))
            ):
                self.last_match = ("tracker-near", round(tracked[1], 2))  # a new face of it, nobody else's
                return tracked[2]
        if best is not None and best[0] >= MATCH:
            rival = next((c for c in scored[1:] if c[0] >= MATCH and c[2].id in best[2].apart), None)
            if rival is not None and rival[0] > RIVAL * best[0]:
                self.last_match = ("ambiguous", round(best[0], 2), round(rival[0], 2))
                return AMBIGUOUS
            self.last_match = ("3d", round(best[0], 2))
            return best[2]
        # A revisit after a while: line the sighting up with each old object nearby (pose drift).
        aligned = []
        for hit, close, o, voxels, *_ in scored:
            if voxels is None or stamp - o.last_seen < REVISIT_AGE:
                continue
            score, dx, dy, turn = v3.align(sight, voxels, o.sightings)
            if score >= ALIGNED and score - hit >= ALIGN_GAIN:
                aligned.append((score, o, (dx, dy, turn)))
        aligned.sort(key=lambda a: -a[0])
        if aligned and (len(aligned) == 1 or aligned[0][0] >= 1.5 * aligned[1][0]):
            score, o, (dx, dy, turn) = aligned[0]
            self.last_match = ("aligned", round(score, 2), [round(dx, 2), round(dy, 2), round(turn, 3)])
            # Stored where it lines up, and the next sightings of it in this revisit get the same drift.
            transform = v3.drift(dx, dy, turn, v3.pivot_of(sight))
            self.matched_solid = v3.moved(sight, transform)
            self._revisit[o.id] = (transform, stamp)
            return o
        if len(aligned) > 1:
            self.last_match = ("ambiguous-aligned",)
            return AMBIGUOUS
        # A new face of the one object it is close to, if together they are the size of one.
        close = [c for c in scored if c[1] >= CLOSE]
        if len(close) == 1 and (
            close[0][3] is None or self._one_size(kind, sight, close[0][3], close[0][2].sightings)
        ):
            self.last_match = ("near", round(close[0][1], 2))
            return close[0][2]
        self.last_match = ("new", round(best[0], 2) if best else 0.0)
        return None

    def _match(self, kind, position, stamp, exclude):
        same_kind = [o for o in self._objects.values() if o.kind == kind and o.id not in exclude]
        if position is None:
            recent = [
                o for o in same_kind if o.position is None and 0 <= stamp - o.last_seen <= SAME_SIGHTING_GAP
            ]
            return max(recent, key=lambda o: o.last_seen, default=None)
        near = sorted(
            (
                o
                for o in same_kind
                if o.position and math.dist(o.position, position) <= KINDS[kind].same_object_radius
            ),
            key=lambda o: math.dist(o.position, position),
        )
        if len(near) > 1 and near[1].id in near[0].apart:
            return AMBIGUOUS  # two different objects stand within reach: position cannot decide
        return near[0] if near else None

    def find(self, sighting, exclude=()):
        """The known object of its kind this sighting belongs to, None, or AMBIGUOUS. Changes nothing."""
        with self._lock:
            solid = getattr(sighting, "solid", None)
            if solid is not None and len(solid.keys):
                return self._match3d(sighting.detection.kind, solid, exclude, None, solid.stamp)
            if sighting.cells:
                return self._match_footprint(sighting.detection.kind, sighting, exclude)
            return self._match(sighting.detection.kind, sighting.position, 0.0, exclude)

    def observe(self, sighting, stamp, exclude=(), known=None, create=True, frozen=()):
        """The object this sighting belongs to: a known one nearby, else a new one (unless not
        `create`). None if it lies between two known objects and nothing says which of them it is.
        Objects in `frozen` count the sighting but keep their footprint and position.

        `exclude` holds ids already matched in the same frame: two boxes in one image
        are two objects, however close together they stand. `known` is the object the
        detector's tracker says this is; it is believed unless the position contradicts it.
        """
        kind, position = sighting.detection.kind, sighting.position
        solid = getattr(sighting, "solid", None)
        if solid is not None and not len(solid.keys):
            solid = None
        with self._lock:
            if solid is not None:
                # Placed in 3D: the voxels decide, the tracker's id is a hint they must confirm.
                found = self._match3d(kind, solid, exclude, known, stamp)
                if found is not None and found is not AMBIGUOUS and self.matched_solid is not None:
                    solid = sighting.solid = self.matched_solid  # lined up with it (revisit drift)
                sighting.cells = solid.cells().tolist()  # the footprint follows the 3D placement
            else:
                found = self._objects.get(known) if known not in exclude else None
                if (
                    found
                    and position
                    and found.position
                    and (math.dist(found.position, position) > TRACK_JUMP * KINDS[kind].same_object_radius)
                ):
                    found = None  # the tracker swapped identities
                if not found:
                    found = (
                        self._match_footprint(kind, sighting, exclude)
                        if sighting.cells
                        else self._match(kind, position, stamp, exclude)
                    )
            if found is AMBIGUOUS:
                return None
            if found is None:
                if not create:
                    return None
                found = SiteObject(self._new_id(kind), kind, first_seen=stamp)
                self._objects[found.id] = found
            found.sightings += 1
            if sighting.zband and found.id not in frozen:
                n = found.sightings - 1  # running mean over the sightings that measured it
                found.zband = (
                    list(sighting.zband)
                    if not found.zband
                    else [round((found.zband[i] * n + sighting.zband[i]) / (n + 1), 3) for i in range(2)]
                )
            if found.id in frozen:
                pass
            elif sighting.cells:
                if solid is not None:
                    self.voxels.add(found.id, solid)
                for i, j in sighting.cells:
                    key = f"{i},{j}"
                    found.cells[key] = found.cells.get(key, 0) + 1
                found.position = _centre(found)
            # An assumed range is a guess: it may seed a position but never drags a measured one.
            # Once an object has a footprint, its position is the footprint's middle.
            elif (
                position is not None
                and not found.cells
                and not (sighting.approximate and found.sightings > 1)
            ):
                n = found.sightings - 1
                found.position = (
                    list(position)
                    if found.position is None
                    else [round((found.position[i] * n + position[i]) / (n + 1), 3) for i in range(2)]
                )
            found.last_seen = stamp
            self._save()
            return found

    def seen_together(self, ids):
        """Objects of one frame are certainly different from each other: remember that."""
        with self._lock:
            for object_id in ids:
                found = self._objects[object_id]
                found.apart = sorted(set(found.apart) | (set(ids) - {object_id}))
            self._save()

    def beside(self, site_object):
        """Objects of the same kind that `site_object` may be a fragment of: their voxels touch (both
        have voxels), else their footprints touch (or, without footprints, they stand within reach).
        Of objects seen in the same frame only one lying right on top of the other counts: a second
        box on a part of the same thing."""
        if not site_object.position:
            return []
        radius, cells = KINDS[site_object.kind].same_object_radius, footprint(site_object)
        mine = self.voxels.get(site_object.id)

        def touches(o):
            theirs = self.voxels.get(o.id)
            if mine is not None and theirs is not None and mine.counts and theirs.counts:
                if o.id in site_object.apart:
                    return self.on_top(site_object, o) >= ON_TOP
                return self._same_in_3d(site_object, o)
            area = footprint(o)
            if len(cells) and len(area):  # footprints decide where both objects have one
                return (
                    touching(cells, area, 1) >= ON_TOP
                    if o.id in site_object.apart
                    else touching(cells, area) >= MIN_SHARE
                )
            return math.dist(o.position, site_object.position) <= (
                radius if o.id in site_object.apart else MERGE_REACH * radius
            )

        return [
            o
            for o in self._objects.values()
            if o.kind == site_object.kind
            and o.id != site_object.id
            and o.position
            and o.status not in ("REJECTED", "MOVED")
            and touches(o)
        ]

    def _as_solid(self, site_object):
        """An object's core voxels as a sighting-like Solid, for object-to-object overlap."""
        voxels = self.voxels.get(site_object.id)
        keys, counts = voxels.core(site_object.sightings)
        return v3.Solid(keys, counts.astype(np.float32), (0.0, 0.0, 0.0), site_object.last_seen)

    def overlap(self, a, b, aligned=False):
        """(within a voxel, within a coarse voxel) shares of `a`'s core voxel weight next to `b`'s
        core voxels; with `aligned`, the first after the bounded x/y/yaw search."""
        sight, voxels = self._as_solid(a), self.voxels.get(b.id)
        if not len(sight.keys) or voxels is None or not v3.reach(sight, voxels, REACH):
            return 0.0, 0.0
        hit, close = v3.support(sight, voxels, b.sightings)
        if aligned:
            hit = max(hit, v3.align(sight, voxels, b.sightings)[0])
        return hit, close

    def on_top(self, a, b):
        """Share of `a`'s core voxels within two voxels of `b`'s core voxels (plain, not by counts): a
        second box on a part of the same thing lies on it. (Hall recording: the second box on the
        A-frame 0.95; demo room: the A-frames 0.3 m apart 0.27.)"""
        keys = self.voxels.get(a.id).core(a.sightings)[0]
        theirs = self.voxels.get(b.id).core(b.sightings)[0]
        return float(v3.near(keys, theirs, TWO_VOXELS).mean()) if len(keys) and len(theirs) else 0.0

    def _same_in_3d(self, a, b):
        """Two objects of one kind (not seen in one frame) whose voxels are one thing: the smaller's
        core lies on the other's, directly or (seen at different times) after alignment."""
        if (
            a.kind != b.kind
            or b.id in a.apart
            or a.status in ("REJECTED", "MOVED")
            or b.status in ("REJECTED", "MOVED")
        ):
            return False
        if not (
            self.voxels.get(a.id)
            and self.voxels.get(b.id)
            and self.voxels.get(a.id).counts
            and self.voxels.get(b.id).counts
        ):
            return False
        small, large = sorted((a, b), key=lambda o: len(self.voxels.get(o.id).counts))
        if not same_height(
            self.voxels.get(small.id).core(small.sightings)[0],
            self.voxels.get(large.id).core(large.sightings)[0],
        ):
            return False
        strength, close = self.overlap(small, large)
        back = self.overlap(large, small)[0]
        # Pieces of one thing: the smaller lies within a coarse voxel of the other and they hold each
        # other's voxels at least a little. (Demo room: two halves of one A-frame 0.62-0.95 close,
        # strength 0.15-0.36; two A-frames 0.3 m apart 0.29 close, strength 0.02-0.05.)
        if close >= MERGE_CLOSE and max(strength, back) >= MERGE_HOLD:
            return True
        apart_in_time = (
            small.first_seen > large.last_seen + REVISIT_AGE
            or large.first_seen > small.last_seen + REVISIT_AGE
        )
        return apart_in_time and self.overlap(small, large, aligned=True)[0] >= MERGE_3D

    def fragment_of(self, weak, min_sightings=3):
        """The well-seen neighbour (see `beside`) that `weak` is a fragment of, or None: a detector
        that loses and regains an object, or boxes only part of it, leaves objects with far fewer
        sightings than the one they stand beside."""
        near = [
            o
            for o in self.beside(weak)
            if o.sightings >= max(min_sightings, weak.sightings)
            and weak.sightings < max(min_sightings, RELATIVELY_WEAK * o.sightings)
        ]
        return min(near, key=lambda o: math.dist(o.position, weak.position), default=None)

    def consolidate(self, min_sightings=3, keep=(), only_3d=False):
        """Fold fragments into the objects they belong to. Returns {removed id: id it was merged into}.
        `only_3d`: only objects that are one in 3D (the periodic pass during a survey).

        Ids in `keep` (already announced to someone) survive a merge: if a kept fragment folds
        into an object nobody has heard of, the merged object takes the kept id.
        """
        merged = {}
        with self._lock:
            for weak in sorted(self._objects.values(), key=lambda o: o.sightings):
                if weak.id not in self._objects:
                    continue
                target = None if only_3d else self.fragment_of(weak, min_sightings)
                if target is None:  # a duplicate in 3D (a revisit after drift): the better-seen one keeps it
                    target = next(
                        (
                            o
                            for o in sorted(self._objects.values(), key=lambda o: -o.sightings)
                            if o.id != weak.id and o.sightings >= weak.sightings and self._same_in_3d(weak, o)
                        ),
                        None,
                    )
                if target is None:
                    continue
                _join(target, weak, self.voxels)
                target.first_seen = min(target.first_seen, weak.first_seen)
                target.verified = target.verified or weak.verified
                del self._objects[weak.id]
                removed = weak.id
                if weak.id in keep and target.id not in keep:
                    removed = target.id
                    del self._objects[target.id]
                    self.voxels.rename(target.id, weak.id)
                    target.id = weak.id
                    self._objects[target.id] = target
                    for found in self._objects.values():
                        found.apart = sorted(
                            {target.id if i == removed else i for i in found.apart} - {found.id}
                        )
                merged = {old: (target.id if new == removed else new) for old, new in merged.items()}
                merged[removed] = target.id
            for found in self._objects.values():
                found.apart = [i for i in found.apart if i in self._objects]
            self._save()
            self.voxels.save()
        return merged

    def relabel(self, object_id, kind):
        """The object turned out to be of another kind. Returns the id it now has: that of a
        known object of the right kind at the same place, else a fresh id of the right kind."""
        with self._lock:
            wrong = self._objects.pop(object_id)
            cells = footprint(wrong)
            near = [
                o
                for o in self._objects.values()
                if o.kind == kind
                and o.position
                and wrong.position
                and (
                    touching(cells, footprint(o)) >= MIN_SHARE
                    if len(cells) and o.cells
                    else math.dist(o.position, wrong.position) <= KINDS[kind].same_object_radius
                )
            ]
            if near:
                target = min(near, key=lambda o: math.dist(o.position, wrong.position))
                _join(target, wrong, self.voxels)
            else:
                target = SiteObject(
                    self._new_id(kind),
                    kind,
                    wrong.position,
                    wrong.sightings,
                    wrong.first_seen,
                    wrong.last_seen,
                    verified=True,
                    cells=dict(wrong.cells),
                    views=wrong.views,
                    detected=wrong.detected,
                    sides={k: list(v) for k, v in wrong.sides.items()},
                )
                self._objects[target.id] = target
                self.voxels.rename(object_id, target.id)
            for found in self._objects.values():
                found.apart = [i for i in found.apart if i != object_id]
            self._save()
            return target.id

    def remove(self, object_id):
        with self._lock:
            self._objects.pop(object_id, None)
            self.voxels.drop(object_id)
            for found in self._objects.values():
                found.apart = [i for i in found.apart if i != object_id]
            self._save()

    def correct_poses(self, lookup):
        """Re-place objects after localisation corrected past poses ("loop closure" in the object
        layer). `lookup(stamp, chunk)` gives the corrected planar pose of a sighting chunk, or None to
        leave it (a voxels.PoseTable from SLAM's corrected trajectory works). Voxels, footprint and
        position of every changed object are rebuilt. Returns the changed ids."""
        with self._lock:
            changed = self.voxels.correct(lookup)
            for object_id in changed:
                found = self._objects.get(object_id)
                if found is None:
                    continue
                cells = {}
                for chunk in self.voxels.get(object_id).chunks:
                    under = np.unique(
                        np.floor(v3.placed(chunk.local, chunk.pose)[:, :2] / CELL).astype(int), axis=0
                    )
                    for i, j in under.tolist():
                        cells[f"{i},{j}"] = cells.get(f"{i},{j}", 0) + 1
                found.cells = cells
                found.position = _centre(found)
            if changed:
                self._save()
            return changed

    def flush(self):
        """Write what is only saved now and then (the voxel sidecar)."""
        with self._lock:
            self.voxels.save()

    def count_views(self, counts):
        """Add clear views of objects' places and detections in them: {id: (side, views, detected)}."""
        with self._lock:
            for object_id, (side, views, detected) in counts.items():
                found = self._objects[object_id]
                found.views += views
                found.detected += detected
                by_side = found.sides.setdefault(str(side), [0, 0])
                by_side[0], by_side[1] = by_side[0] + views, by_side[1] + detected
            if counts:
                self._save()

    def update(self, object_id, **changes):
        with self._lock:
            found = self._objects[object_id]
            for key, value in changes.items():
                setattr(found, key, value)
            self._save()
            return found
