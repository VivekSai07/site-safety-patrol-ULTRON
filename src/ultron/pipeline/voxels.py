"""Objects in 3D: a sparse, coarse voxel set per object, kept beside the 2D floor footprint.

Which object a sighting belongs to is decided by where its depth points lie in space, not by the
floor cells alone: a ladder lying on the floor and an A-frame standing over it, or a ladder leaning
on a shelf, share floor cells but no voxels. The pattern follows ConceptGraphs / FUS3DMaps / DISC
(asymmetric voxel overlap with a small dilation), kept tiny: pure numpy, 10 cm voxels in hash keys,
a capped number of voxels and sighting chunks per object.

Every sighting is kept as a chunk relative to the planar robot pose it was seen from (with its
stamp), so the voxels can be re-placed when localisation corrects past poses (`VoxelMap.correct`).
An object seen long ago is matched after a small bounded x/y/yaw search (`align`), so pose drift
of up to about half a metre does not make a duplicate.

A photo shows an object only if the object's voxels project into it and the depth image agrees
with their range there (`visible`): not hidden behind something nearer, not empty space.
Heights are metres above the floor (map z).
"""

import math
import time
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

VOXEL = 0.1  # metres; equal to the floor cell (lift.CELL), so voxel columns are footprint cells
COARSE = 3  # voxels per coarse voxel: "near" tests work at 0.3 m without a 7x7x7 neighbourhood
MAX_CHUNK = 400  # voxels kept per sighting (strongest first)
MAX_CHUNKS = 240  # sighting chunks kept per object; beyond, the two oldest are folded into one
MAX_VOXELS = 3000  # voxels kept per object; beyond, the weakest go (they come back on a rebuild)
SAVE_EVERY = 5.0  # seconds between sidecar writes (forced on merges and at the end of a survey)
_OFF = 1 << 20
_MASK = (1 << 21) - 1


# --- keys ----------------------------------------------------------------------------------------
def pack(ijk):
    """Integer voxel indices (N x 3) to int64 keys."""
    ijk = np.asarray(ijk, dtype=np.int64).reshape(-1, 3) + _OFF
    return (ijk[:, 0] << 42) | (ijk[:, 1] << 21) | ijk[:, 2]


def unpack(keys):
    """int64 voxel keys back to integer indices (N x 3)."""
    keys = np.asarray(keys, dtype=np.int64)
    return np.stack([(keys >> 42) & _MASK, (keys >> 21) & _MASK, keys & _MASK], axis=1) - _OFF


def _deltas(reach):
    r = np.arange(-reach, reach + 1, dtype=np.int64)
    g = np.stack(np.meshgrid(r, r, r, indexing="ij"), axis=-1).reshape(-1, 3)
    return (g[:, 0] << 42) + (g[:, 1] << 21) + g[:, 2]  # linear in the packed key


NEIGHBOURS = _deltas(1)


def keys_of(points):
    """Voxel keys of map points (Nx3, metres)."""
    return pack(np.floor(np.asarray(points, dtype=np.float64) / VOXEL).astype(np.int64))


def centres(keys):
    """Map-frame centres in metres of the voxels with these keys."""
    return (unpack(keys) + 0.5) * VOXEL


def coarse(keys):
    """Keys of the coarse voxels (COARSE voxels per side) containing these voxels."""
    return pack(np.floor_divide(unpack(keys), COARSE))


def _member(keys, table):
    """Bool per key: in the sorted array `table`."""
    if not len(table):
        return np.zeros(len(keys), dtype=bool)
    at = np.minimum(np.searchsorted(table, keys), len(table) - 1)
    return table[at] == keys


def near(keys, table, deltas=NEIGHBOURS):
    """Bool per key: some key of the sorted `table` lies within the `deltas` neighbourhood."""
    if not len(keys) or not len(table):
        return np.zeros(len(keys), dtype=bool)
    return _member((keys[:, None] + deltas[None, :]).ravel(), table).reshape(len(keys), -1).any(axis=1)


# --- camera geometry -----------------------------------------------------------------------------
LINK_TO_OPTICAL = np.array([[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]])  # optical axes in link axes
DEFAULT_HEIGHT = 0.8  # metres: camera height above the floor before any floor plane was seen


def planar(pose):
    """4x4 transform of a planar pose (x, y, yaw), z = 0."""
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, 0, x], [s, c, 0, y], [0, 0, 1, 0], [0, 0, 0, 1.0]])


def camera_matrix(frame, plane=None, mount=None, height=DEFAULT_HEIGHT):
    """4x4 T_map_optical of the colour camera (optical axes: x right, y down, z forward).

    A source that knows the full camera pose (the simulator) hands it as `frame.camera_matrix`.
    With the robot's measured camera mount (`mount`: T_base_cam of config/robot/camera_mount.json,
    optical points to the level base on the floor; real sources attach it to their calibration):
    T_map_base(frame.pose) @ T_base_cam, as lift.py places points. Otherwise the pose is the
    camera's own (x, y, yaw), with tilt and height from the frame's floor plane (y = a x + b z + c in
    the optical frame, depth_points.floor_plane) when one is seen, else level at `height`."""
    given = getattr(frame, "camera_matrix", None)
    if given is not None:
        return np.asarray(given, dtype=np.float64)
    if mount is not None:
        return planar(frame.pose) @ np.asarray(mount, dtype=np.float64)
    link = planar(frame.pose)
    out = np.eye(4)
    out[:3, 3] = link[:3, 3]
    if plane is not None:
        a, b, c = plane
        norm = math.sqrt(a * a + 1 + b * b)
        up = np.array([a, -1.0, b]) / norm
        forward = np.array([0.0, 0.0, 1.0]) - up[2] * up
        forward /= np.linalg.norm(forward)
        left = np.cross(up, forward)
        heading = frame.pose[2]
        ch, sh = math.cos(heading), math.sin(heading)
        out[:3, :3] = np.array([[ch, -sh, 0], [sh, ch, 0], [0, 0, 1]]) @ np.stack([forward, left, up])
        out[2, 3] = c / norm
    else:
        out[:3, :3] = link[:3, :3] @ LINK_TO_OPTICAL
        out[2, 3] = height
    return out


def to_map(points, matrix):
    """Apply a 4x4 homogeneous transform to N x 3 points."""
    points = np.asarray(points, dtype=np.float64).reshape(-1, 3)
    return points @ matrix[:3, :3].T + matrix[:3, 3]


# --- sightings -----------------------------------------------------------------------------------
@dataclass
class Solid:
    """A sighting in 3D: its voxels in the map and the same relative to the planar pose it was seen
    from, so that a corrected pose re-places it."""

    keys: np.ndarray  # int64 voxel keys in the map, unique
    weights: np.ndarray  # float32 per key (depth points in it), for scoring
    pose: tuple  # planar pose (x, y, yaw) the frame carried
    stamp: float
    odom: tuple = None  # the same moment's pose in the odometry frame, when the source sends it
    reason: str = ""

    def local(self):
        """Voxel centres relative to `pose` (x forward, y left, z up), int16 centimetres."""
        return relative(centres(self.keys), self.pose)

    def cells(self):
        """Floor cells [[i, j], ...] under the voxels (lift.CELL == VOXEL)."""
        return np.unique(unpack(self.keys)[:, :2], axis=0)


def relative(points, pose):
    """Points relative to a planar pose (x forward, y left, z up) as int16 centimetres."""
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    d = points[:, :2] - (x, y)
    out = np.stack([d[:, 0] * c + d[:, 1] * s, -d[:, 0] * s + d[:, 1] * c, points[:, 2]], axis=1)
    return np.round(out * 100).astype(np.int16)


def placed(local, pose):
    """Map points of chunk-local int16 centimetres seen from `pose`."""
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    p = local.astype(np.float64) / 100
    return np.stack([x + p[:, 0] * c - p[:, 1] * s, y + p[:, 0] * s + p[:, 1] * c, p[:, 2]], axis=1)


def solid(points, weights, matrix, pose, stamp, odom=None, reason=""):
    """A Solid from camera-frame points (DepthPoints.points), or None without enough of them."""
    points = np.asarray(points, dtype=np.float64).reshape(-1, 3)
    if len(points) < 5:
        return None
    keys, inverse = np.unique(keys_of(to_map(points, matrix)), return_inverse=True)
    w = np.bincount(
        inverse.ravel(),
        weights=np.asarray(weights, dtype=np.float64).ravel()
        if weights is not None and len(weights) == len(points)
        else None,
        minlength=len(keys),
    )
    if len(keys) > MAX_CHUNK:
        keep = np.sort(np.argsort(-w, kind="stable")[:MAX_CHUNK])
        keys, w = keys[keep], w[keep]
    return Solid(
        keys,
        w.astype(np.float32),
        tuple(float(v) for v in pose),
        float(stamp),
        tuple(float(v) for v in odom) if odom is not None else None,
        reason,
    )


# --- the per-object store ------------------------------------------------------------------------
@dataclass
class Chunk:
    """Points of one or more folded sightings stored relative to the pose they were seen from."""

    stamp: float
    pose: tuple
    local: np.ndarray  # int16 centimetres, Nx3, relative to `pose`
    counts: np.ndarray  # int16: sightings of this chunk covering each point (folded chunks > 1)
    odom: tuple = None


@dataclass
class Voxels:
    """One object's voxels: {key: sightings covering it}, plus the chunks they were built from."""

    counts: dict = field(default_factory=dict)
    chunks: list = field(default_factory=list)
    _cache: tuple = None

    def add(self, chunk):
        self.chunks.append(chunk)
        for key, n in zip(keys_of(placed(chunk.local, chunk.pose)).tolist(), chunk.counts.tolist()):
            self.counts[key] = self.counts.get(key, 0) + n
        if len(self.chunks) > MAX_CHUNKS:
            self._fold()
        if len(self.counts) > MAX_VOXELS * 5 // 4:
            self._prune()
        self._cache = None

    def _fold(self):
        """Fold the two oldest chunks into one, expressed in the first's pose."""
        first, second = self.chunks[0], self.chunks[1]
        points = np.concatenate([placed(first.local, first.pose), placed(second.local, second.pose)])
        counts = np.concatenate([first.counts, second.counts]).astype(np.int64)
        keys, inverse = np.unique(keys_of(points), return_inverse=True)
        summed = np.bincount(inverse.ravel(), weights=counts, minlength=len(keys))
        self.chunks[:2] = [
            Chunk(
                first.stamp,
                first.pose,
                relative(centres(keys), first.pose),
                np.minimum(summed, 32767).astype(np.int16),
                first.odom,
            )
        ]

    def _prune(self):
        ranked = sorted(self.counts.items(), key=lambda item: -item[1])[:MAX_VOXELS]
        self.counts = dict(ranked)

    def rebuild(self):
        self.counts = {}
        for chunk in self.chunks:
            for key, n in zip(keys_of(placed(chunk.local, chunk.pose)).tolist(), chunk.counts.tolist()):
                self.counts[key] = self.counts.get(key, 0) + n
        if len(self.counts) > MAX_VOXELS:
            self._prune()
        self._cache = None

    def join(self, other):
        for chunk in other.chunks:
            self.chunks.append(chunk)
        self.chunks.sort(key=lambda c: c.stamp)
        while len(self.chunks) > MAX_CHUNKS:
            self._fold()
        for key, n in other.counts.items():
            self.counts[key] = self.counts.get(key, 0) + n
        if len(self.counts) > MAX_VOXELS * 5 // 4:
            self._prune()
        self._cache = None

    def arrays(self):
        """(sorted keys, counts, coarse keys, bounds lo/hi in voxels), cached until changed."""
        if self._cache is None:
            if self.counts:
                keys = np.fromiter(self.counts.keys(), dtype=np.int64, count=len(self.counts))
                counts = np.fromiter(self.counts.values(), dtype=np.float64, count=len(self.counts))
                order = np.argsort(keys)
                keys, counts = keys[order], counts[order]
                ijk = unpack(keys)
                self._cache = (keys, counts, np.unique(coarse(keys)), ijk.min(axis=0), ijk.max(axis=0))
            else:
                self._cache = (np.zeros(0, np.int64), np.zeros(0), np.zeros(0, np.int64), None, None)
        return self._cache

    def core(self, sightings):
        """Keys covered by enough sightings to count, as lift's footprint rule does for cells: at
        least twice and 5 % of the object's sightings, once it has two."""
        keys, counts = self.arrays()[:2]
        need = max(2.0, 0.05 * sightings) if sightings >= 2 else 1.0
        strong = counts >= need
        if strong.sum() < 5:  # a few sightings from varying sides: nothing repeated yet
            return keys, counts
        return keys[strong], counts[strong]


def support(sight, voxels, sightings):
    """Asymmetric overlap of a sighting with an object: (strength, close).

    strength: the sighting's weight next to (within one voxel of) the object's core voxels, each
    hit counted by how often the object was seen there, relative to its well-seen voxels (90th
    percentile of counts, capped at 1). Voxels an object picked up now and then (the A-frame behind
    it, seen through its gaps at the same depth) hold a sighting of that other ladder only weakly.
    close: the plain share within a coarse voxel (about 0.3-0.6 m)."""
    keys, counts = voxels.core(sightings)
    if not len(keys) or not len(sight.keys):
        return 0.0, 0.0
    w = sight.weights.astype(np.float64)
    total = w.sum() or 1.0
    around = sight.keys[:, None] + NEIGHBOURS[None, :]
    at = np.minimum(np.searchsorted(keys, around), len(keys) - 1)
    held = np.where(keys[at] == around, counts[at], 0.0).max(axis=1)
    strength = np.minimum(1.0, held / max(1.0, float(np.percentile(counts, 90))))
    close = near(coarse(sight.keys), np.unique(coarse(keys)))
    return float((w * strength).sum() / total), float(w[close].sum() / total)


def reach(sight, voxels, margin):
    """Do the sighting's and the object's boxes come within `margin` voxels of each other?"""
    lo, hi = voxels.arrays()[3:]
    if lo is None:
        return False
    ijk = unpack(sight.keys)
    return bool(np.all(ijk.min(axis=0) <= hi + margin) and np.all(ijk.max(axis=0) >= lo - margin))


SHIFTS = np.round(
    np.arange(-0.6, 0.6001, 0.1), 2
)  # metres, each of x and y (hall: 0.55-0.65 m between passes)
TURNS = np.radians([-6.0, -3.0, 0.0, 3.0, 6.0])  # about the sighting's own middle
SAMPLE = 200  # sighting voxels used in the search


def pivot_of(sight):
    """The point `align` turns a sighting about: the middle of its voxels."""
    return tuple(centres(sight.keys)[:, :2].mean(axis=0))


def align(sight, voxels, sightings):
    """Best (support, dx, dy, dyaw) of the sighting moved by a bounded x/y/yaw search (turn about
    `pivot_of`, then shift) onto the object's core voxels: what a revisit after pose drift of up to
    SHIFTS looks like. 845 poses, vectorised; the sighting is subsampled to SAMPLE voxels."""
    keys, _ = voxels.core(sightings)
    if not len(keys) or not len(sight.keys):
        return 0.0, 0.0, 0.0, 0.0
    points, w = centres(sight.keys), sight.weights.astype(np.float64)
    if len(points) > SAMPLE:
        pick = np.argsort(-w, kind="stable")[:SAMPLE]
        points, w = points[pick], w[pick]
    middle = np.asarray(pivot_of(sight))
    rel = points[:, :2] - middle
    dx, dy, turn = np.meshgrid(SHIFTS, SHIFTS, TURNS, indexing="ij")
    dx, dy, turn = dx.ravel(), dy.ravel(), turn.ravel()
    c, s = np.cos(turn)[:, None], np.sin(turn)[:, None]
    x = middle[0] + rel[None, :, 0] * c - rel[None, :, 1] * s + dx[:, None]
    y = middle[1] + rel[None, :, 0] * s + rel[None, :, 1] * c + dy[:, None]
    z = np.broadcast_to(points[None, :, 2], x.shape)
    moved = keys_of(np.stack([x, y, z], axis=-1).reshape(-1, 3))
    # within one voxel: test against the core dilated once (small: the object's core x 27)
    dilated = np.unique((keys[:, None] + NEIGHBOURS[None, :]).ravel())
    hit = _member(moved, dilated).reshape(len(dx), -1)
    scores = (hit * w[None, :]).sum(axis=1) / (w.sum() or 1.0)
    best = int(np.argmax(scores - 1e-3 * (np.abs(dx) + np.abs(dy))))  # ties: the smallest move
    return float(scores[best]), float(dx[best]), float(dy[best]), float(turn[best])


def drift(dx, dy, turn, pivot):
    """4x4 rigid map transform of a revisit's alignment: turn about `pivot`, then shift."""
    c, s_ = math.cos(turn), math.sin(turn)
    px, py = pivot
    return np.array(
        [
            [c, -s_, 0, px - c * px + s_ * py + dx],
            [s_, c, 0, py - s_ * px - c * py + dy],
            [0, 0, 1, 0],
            [0, 0, 0, 1.0],
        ]
    )


def moved(sight, transform):
    """The sighting moved by a rigid map `transform` (`drift`): its voxels and the pose it was seen from."""
    points = to_map(centres(sight.keys), transform)
    keys, inverse = np.unique(keys_of(points), return_inverse=True)
    weights = np.bincount(inverse.ravel(), weights=sight.weights.astype(np.float64), minlength=len(keys))
    x, y, yaw = sight.pose
    p = transform @ np.array([x, y, 0.0, 1.0])
    return Solid(
        keys,
        weights.astype(np.float32),
        (float(p[0]), float(p[1]), yaw + math.atan2(transform[1, 0], transform[0, 0])),
        sight.stamp,
        sight.odom,
        sight.reason,
    )


# --- evidence: does a photo show the object? ------------------------------------------------------
VISIBLE_TOL = (0.15, 0.03)  # metres + share of range: depth this close to a voxel's range sees it
MIN_VISIBLE = 5  # voxels seen
VISIBLE_SHARE = 0.25  # of the in-view voxel weight seen (ladders are mostly gaps)
HIDDEN_SHARE = 0.6  # of the in-view voxel weight behind something nearer: hidden


@dataclass
class View:
    """Whether and how well a photo shows an object's voxels (seen, hidden, in view)."""

    member: bool
    box: list = None  # [x0, y0, x1, y1] thousandths: the seen voxels' extent in the photo
    seen: int = 0
    share: float = 0.0  # seen / in view (weights)
    hidden: float = 0.0  # behind something nearer / in view
    in_view: int = 0
    reason: str = ""


def visible(keys, counts, matrix, calibration, depth):
    """Which of the object's voxels this photo shows: project them with T_map_optical `matrix`,
    compare their range with the nearest depth in the voxel's small window (`depth` may be a
    smaller copy of the registered depth image)."""
    if not len(keys):
        return View(False, reason="no voxels")
    depth = np.asarray(depth, dtype=np.float32)
    h, w = depth.shape
    p = (centres(keys) - matrix[:3, 3]) @ matrix[:3, :3]
    ahead = p[:, 2] > 0.3
    u = calibration.fx * p[:, 0] / np.where(ahead, p[:, 2], 1) + calibration.cx
    v = calibration.fy * p[:, 1] / np.where(ahead, p[:, 2], 1) + calibration.cy
    inside = ahead & (u >= 0) & (u < calibration.width) & (v >= 0) & (v < calibration.height)
    weight = np.asarray(counts, dtype=np.float64)
    if inside.sum() < MIN_VISIBLE:
        return View(False, in_view=int(inside.sum()), reason="out of view")
    u, v, r, weight = u[inside], v[inside], p[inside, 2], weight[inside]
    sx, sy = w / calibration.width, h / calibration.height
    half = np.maximum(1.0, 0.5 * VOXEL * calibration.fx * sx / r)  # half a voxel, in depth pixels
    nearest = np.full(len(u), np.inf, dtype=np.float32)
    for ox in (-1, 0, 1):
        for oy in (-1, 0, 1):
            cu = np.clip((u * sx + ox * half).astype(int), 0, w - 1)
            cv = np.clip((v * sy + oy * half).astype(int), 0, h - 1)
            d = depth[cv, cu]
            nearest = np.minimum(nearest, np.where(np.isfinite(d) & (d > 0.1), d, np.inf))
    tol = VISIBLE_TOL[0] + VISIBLE_TOL[1] * r
    seen = np.abs(nearest - r) <= tol
    hidden = nearest < r - tol
    measured = np.isfinite(nearest)
    total = weight[measured].sum()
    if not total:
        return View(False, in_view=len(u), reason="no depth")
    share, behind = float(weight[seen].sum() / total), float(weight[hidden].sum() / total)
    member = int(seen.sum()) >= MIN_VISIBLE and share >= VISIBLE_SHARE and behind < HIDDEN_SHARE
    box = None
    if seen.any():
        pad = half[seen] / sx
        box = [
            max(0, int(1000 * (u[seen] - pad).min() / calibration.width)),
            max(0, int(1000 * (v[seen] - pad).min() / calibration.height)),
            min(1000, int(math.ceil(1000 * (u[seen] + pad).max() / calibration.width))),
            min(1000, int(math.ceil(1000 * (v[seen] + pad).max() / calibration.height))),
        ]
    reason = "" if member else ("hidden" if behind >= HIDDEN_SHARE else "not seen")
    return View(member, box, int(seen.sum()), share, behind, len(u), reason)


def thumbnail(depth, width=320):
    """A small float16 copy of a depth image, kept with a keyframe for later membership checks."""
    depth = np.asarray(depth, dtype=np.float32)
    step = max(1, int(round(depth.shape[1] / width)))
    small = depth[step // 2 :: step, step // 2 :: step]
    return np.where(np.isfinite(small), small, 0).astype(np.float16)


# --- the map of all objects' voxels (sidecar to objects.json) ---------------------------------------
class VoxelMap:
    """{object id: Voxels}, saved to `voxels.npz` beside objects.json now and then (it is rebuilt
    from its chunks on load; losing the last seconds costs only those sightings' voxels)."""

    def __init__(self, path):
        self.path = Path(path)
        self.objects = {}
        self._saved_at = 0.0
        self._dirty = False
        if self.path.is_file():
            self._load()

    def get(self, object_id):
        return self.objects.get(object_id)

    def add(self, object_id, sight):
        voxels = self.objects.setdefault(object_id, Voxels())
        voxels.add(
            Chunk(sight.stamp, sight.pose, sight.local(), np.ones(len(sight.keys), np.int16), sight.odom)
        )
        self._touch()
        return voxels

    def join(self, target, other):
        if other in self.objects:
            self.objects.setdefault(target, Voxels()).join(self.objects.pop(other))
            self._touch(force=True)

    def rename(self, old, new):
        if old in self.objects:
            self.objects[new] = self.objects.pop(old)
            self._touch(force=True)

    def drop(self, object_id):
        if self.objects.pop(object_id, None) is not None:
            self._touch(force=True)

    def correct(self, lookup):
        """Re-place every chunk whose pose `lookup(stamp, chunk)` corrects (returns a planar pose,
        or None to leave it). Returns the ids of objects that changed."""
        changed = []
        for object_id, voxels in self.objects.items():
            moved = False
            for chunk in voxels.chunks:
                pose = lookup(chunk.stamp, chunk)
                if pose is None:
                    continue
                pose = tuple(float(v) for v in pose)
                if (
                    math.dist(pose[:2], chunk.pose[:2]) > 1e-3
                    or abs(math.remainder(pose[2] - chunk.pose[2], math.tau)) > 1e-4
                ):
                    chunk.pose, moved = pose, True
            if moved:
                voxels.rebuild()
                changed.append(object_id)
        if changed:
            self._touch(force=True)
        return changed

    def _touch(self, force=False):
        self._dirty = True
        if force or time.monotonic() - self._saved_at >= SAVE_EVERY:
            self.save()

    def save(self):
        if not self._dirty:
            return
        ids, table, local, counts = [], [], [], []
        for index, (object_id, voxels) in enumerate(self.objects.items()):
            ids.append(object_id)
            for chunk in voxels.chunks:
                odom = chunk.odom if chunk.odom is not None else (np.nan, np.nan, np.nan)
                table.append([index, chunk.stamp, *chunk.pose, *odom, len(chunk.local)])
                local.append(chunk.local)
                counts.append(chunk.counts)
        temporary = self.path.with_name(self.path.stem + ".tmp.npz")
        np.savez(
            temporary,
            ids=np.array(ids, dtype=str),
            table=np.array(table, dtype=np.float64).reshape(-1, 9),
            local=np.concatenate(local) if local else np.zeros((0, 3), np.int16),
            counts=np.concatenate(counts) if counts else np.zeros(0, np.int16),
        )
        temporary.replace(self.path)
        self._saved_at, self._dirty = time.monotonic(), False

    def _load(self):
        with np.load(self.path) as data:
            ids, table, local, counts = list(data["ids"]), data["table"], data["local"], data["counts"]
        start = 0
        for row in table:
            n = int(row[8])
            odom = None if np.isnan(row[5]) else tuple(float(v) for v in row[5:8])
            chunk = Chunk(
                float(row[1]),
                tuple(float(v) for v in row[2:5]),
                local[start : start + n],
                counts[start : start + n],
                odom,
            )
            start += n
            self.objects.setdefault(str(ids[int(row[0])]), Voxels()).chunks.append(chunk)
        for voxels in self.objects.values():
            voxels.rebuild()


class PoseTable:
    """Corrected poses by stamp, from any source (SLAM graph nodes, a replayed map->odom history):
    `lookup(stamp)` interpolates between the two nearest entries, None outside the table or across a
    gap longer than `gap` seconds."""

    def __init__(self, rows, gap=2.0):
        rows = sorted((float(t), tuple(map(float, pose))) for t, pose in rows)
        self.stamps = np.array([t for t, _ in rows])
        self.poses = np.array([p for _, p in rows]).reshape(-1, 3)
        self.gap = gap

    def lookup(self, stamp, chunk=None):
        if not len(self.stamps) or stamp < self.stamps[0] - 1e-6 or stamp > self.stamps[-1] + 1e-6:
            return None
        i = int(np.searchsorted(self.stamps, stamp))
        if i < len(self.stamps) and abs(self.stamps[i] - stamp) < 1e-6:
            return tuple(self.poses[i])
        i = max(1, min(i, len(self.stamps) - 1))
        t0, t1 = self.stamps[i - 1], self.stamps[i]
        if t1 - t0 > self.gap:
            return None
        s = (stamp - t0) / (t1 - t0) if t1 > t0 else 0.0
        p0, p1 = self.poses[i - 1], self.poses[i]
        yaw = p0[2] + s * math.remainder(p1[2] - p0[2], math.tau)
        return (p0[0] + s * (p1[0] - p0[0]), p0[1] + s * (p1[1] - p0[1]), yaw)

    __call__ = lookup


def compose(a, b):
    """Planar pose a (+) b."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2])


def inverse(a):
    """Inverse of a planar pose (x, y, yaw), so that compose(a, inverse(a)) is the identity."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-c * a[0] - s * a[1], s * a[0] - c * a[1], -a[2])
