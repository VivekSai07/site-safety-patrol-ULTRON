"""Drive the inspection over pre-rendered Isaac views of a ladderworld room and keep its Kontrollblatt sheets.

Simulation evidence only. The robot "drives" by snapping each view request to the nearest rendered camera pose
(same 45 degree side, nearest range from the ladder's near face; a request with no rendered pose within 0.35 m
fails like an unreachable goal). Each photo comes with the ladder's box in it from Isaac's instance segmentation
(the role 3D projection plays in the pipeline) and its range from the rendered depth. The object's map position
and footprint are the ground truth's (a well-localised object): what is measured is the inspection, not the map.

Runs whichever `ultron` is on PYTHONPATH, so the same script drives the code before and after a change:
    PYTHONPATH=src python3 scripts/inspect_eval/run_eval.py --data /home/.../inspect_eval --world defect \
        --out OUT --model qwen3-vl:8b-instruct --base-url http://localhost:11434/v1
"""

import argparse
import json
import math
import sys
import time
from pathlib import Path

import numpy as np
from PIL import Image

from ultron.pipeline.inspection import Inspection
from ultron.pipeline.keyframes import KeyframeStore
from ultron.pipeline.types import Detection, Sighting, SiteObject
from ultron.protocol.frames import Frame
from ultron.protocol.lidar import Calibration
from ultron.protocol.store import Store
from ultron.protocol.vlm import OpenAIVlm

sys.path.insert(0, str(Path(__file__).resolve().parent))
from grid import CAM_H, FORWARD, footprint_extent, free_fn  # noqa: E402

CALIBRATION = Calibration([643.64, 643.64, 639.5, 359.5], [1280, 720])
SNAP = 0.35  # metres: a request with no rendered pose this near (in face range) fails
MIN_PIXELS = 400  # ladder pixels in a view for the detector-stand-in to "see" it


def inside(poly, x, y):
    """Point in polygon (even-odd rule)."""
    hit = False
    for (x0, y0), (x1, y1) in zip(poly, np.roll(poly, -1, axis=0)):
        if (y0 > y) != (y1 > y) and x < x0 + (y - y0) * (x1 - x0) / (y1 - y0):
            hit = not hit
    return hit


class Objects:
    def __init__(self, items):
        self.items = {o.id: o for o in items}

    def get(self, object_id):
        return self.items.get(object_id)

    def all(self):
        return list(self.items.values())

    def pending(self, *args, **kwargs):
        return [o for o in self.items.values() if o.status == "FOUND"]

    def update(self, object_id, **changes):
        o = self.items[object_id]
        for key, value in changes.items():
            setattr(o, key, value)
        return o


class CountingVlm(OpenAIVlm):
    """Counts every request (`requests`), answered from the cache or not; `calls` counts only cache misses."""

    requests = 0

    def _ask(self, *args, **kwargs):
        self.requests += 1
        return super()._ask(*args, **kwargs)


class World:
    def __init__(self, data, world):
        self.renders = data / f"{world}_render"
        self.meta = json.loads((data / f"{world}_views.meta.json").read_text())
        self.gt = json.loads((data / f"{world}_gt.json").read_text())
        self.world_dir = Path(json.loads((data / "worlds.json").read_text())[world])
        self.items = {
            it["id"]: it
            for it in json.loads((self.world_dir / "world.json").read_text())["items"]
            if it["category"] == "ladder"
        }
        self.free = free_fn(self.world_dir)
        self.by_side = {}
        for name, m in self.meta.items():
            self.by_side.setdefault((m["ladder"], m["side"]), []).append((m["face"], name))

    def boxes(self, name):
        return json.loads((self.renders / f"{name}.boxes.json").read_text())

    def top(self, ladder):
        it = self.items[ladder]
        lo, hi = (np.asarray(v, float) for v in it["bounds_model"])
        corners = np.array(
            [[x, y, z, 1.0] for x in (lo[0], hi[0]) for y in (lo[1], hi[1]) for z in (lo[2], hi[2])]
        )
        m = np.asarray(it["transform"], float)
        z = max((corners @ m.T)[:, 2].max(), (corners @ m)[:, 2].max()) if m.shape == (4, 4) else hi[2]
        return float(min(z, 3.0))

    def site_object(self, ladder):
        it = self.items[ladder]
        poly = np.asarray(it["footprint"], float)
        centre = poly.mean(axis=0)
        lying = bool(it["pose"].get("lying"))
        height = 0.12 if lying else self.top(ladder)
        cells = {}
        for i in range(int(poly[:, 0].min() / 0.1) - 1, int(poly[:, 0].max() / 0.1) + 2):
            for j in range(int(poly[:, 1].min() / 0.1) - 1, int(poly[:, 1].max() / 0.1) + 2):
                if inside(poly, (i + 0.5) * 0.1, (j + 0.5) * 0.1):
                    cells[f"{i},{j}"] = 5
        return SiteObject(
            ladder,
            "ladder",
            [float(centre[0]), float(centre[1])],
            sightings=10,
            verified=True,
            zband=[-CAM_H, height - CAM_H],
            cells=cells,
        )

    def snap(self, ladder, x, y, yaw):
        """Rendered view nearest to a base pose request, or None."""
        cx, cy = x + FORWARD * math.cos(yaw), y + FORWARD * math.sin(yaw)
        centre = np.asarray(self.items[ladder]["footprint"], float).mean(axis=0)
        bearing = math.atan2(cy - centre[1], cx - centre[0])
        side = int(round(bearing / (math.pi / 4))) % 8
        face = math.hypot(cx - centre[0], cy - centre[1]) - footprint_extent(
            self.items[ladder]["footprint"], centre, side * math.pi / 4
        )
        options = self.by_side.get((ladder, side), [])
        if not options:
            return None
        best = min(options, key=lambda o: abs(o[0] - face))
        return best[1] if abs(best[0] - face) <= SNAP else None


class Navigator:
    moves = True

    def __init__(self, world, ladder):
        self.world, self.ladder, self.view, self.goals, self.outcome = world, ladder, None, [], None

    def go_to(self, request):
        name = self.world.snap(self.ladder, request.x, request.y, request.yaw)
        self.goals.append(
            {
                "view": request.view,
                "side": request.side,
                "goal": [request.x, request.y, request.yaw],
                "reason": request.reason,
                "snapped": name,
            }
        )
        if name is None:
            return False
        self.view = name
        return True


class Survey:
    """Feeds a rendered view to the keyframe store as the pipeline's survey would: the ladder's box from
    segmentation, its range from depth, offered to the store's (range x side) cells."""

    def __init__(self, world, ladder, objects, keyframes):
        self.world, self.ladder, self.objects, self.keyframes = world, ladder, objects, keyframes
        self.calibration, self.announced, self.kf_views, self.seen = CALIBRATION, set(), {}, []

    def tidy(self, *args):
        pass

    def feed(self, frame, force=False):
        name = frame.name
        self.seen.append(name)
        box = self.world.boxes(name).get(self.ladder)
        if not box or box["pixels"] < MIN_PIXELS:
            return []
        depth = np.asarray(Image.open(self.world.renders / f"{name}_depth.png"), dtype=np.float32) / 1000.0
        h, w = depth.shape
        x0, y0, x1, y1 = box["box"]
        region = depth[
            int(y0 * h / 1000) : max(int(y0 * h / 1000) + 1, int(y1 * h / 1000)),
            int(x0 * w / 1000) : max(int(x0 * w / 1000) + 1, int(x1 * w / 1000)),
        ]
        valid = region[region > 0.05]
        if not valid.size:
            return []
        distance = float(
            np.percentile(valid, 1)
        )  # the nearest surface in the box: the ladder (sim depth has no noise)
        site_object = self.objects.get(self.ladder)
        sighting = Sighting(
            Detection("ladder", box["box"], 0.9), position=tuple(site_object.position), distance=distance
        )
        kept = self.keyframes.offer(frame, site_object, sighting, frame.sharpness(), any_range=True)
        if kept:
            self.kf_views[kept.id] = name
        return [sighting]


def camera_for(world, navigator):
    def camera():
        name = navigator.view
        bx, by, yaw = world.meta[name]["base"]
        pose = (bx + FORWARD * math.cos(yaw), by + FORWARD * math.sin(yaw), yaw)  # the camera's position
        return Frame.from_file(world.renders / f"{name}.jpg", name=name, stamp=time.time(), pose=pose)

    return camera


def discovery_view(world, ladder, start=(1.6, 1.2)):
    """The first sighting: from about 2.3 m on the side facing the robot's start, else the nearest side."""
    centre = np.asarray(world.items[ladder]["footprint"], float).mean(axis=0)
    want = int(round(math.atan2(start[1] - centre[1], start[0] - centre[0]) / (math.pi / 4))) % 8
    order = sorted(range(8), key=lambda s: min((s - want) % 8, (want - s) % 8))
    for side in order:
        options = [
            o
            for o in world.by_side.get((ladder, side), [])
            if 1.5 <= o[0] <= 3.0 and world.boxes(o[1]).get(ladder, {}).get("pixels", 0) >= MIN_PIXELS
        ]
        if options:
            return min(options, key=lambda o: abs(o[0] - 2.3))[1]
    return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--data", type=Path, required=True)
    ap.add_argument("--world", default="defect")
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--ladders", default="")
    ap.add_argument("--model", default="qwen3-vl:8b-instruct")
    ap.add_argument("--base-url", default="http://localhost:11434/v1")
    ap.add_argument(
        "--legacy", action="store_true", help="the code before part views (constructor defaults then)"
    )
    ap.add_argument(
        "--no-part-views", action="store_true", help="new reader, old drive: no part views, no replan"
    )
    args = ap.parse_args()
    world = World(args.data, args.world)
    args.out.mkdir(parents=True, exist_ok=False)
    vlm = CountingVlm(
        model=args.model,
        triage_model=args.model,
        base_url=args.base_url,
        api_key="ollama",
        cache_dir=args.data / "vlm-cache",
        timeout=900,
    )
    store = Store(args.out)
    summary = {}
    ladders = args.ladders.split(",") if args.ladders else sorted(world.items)
    for ladder in ladders:
        start = time.time()
        site_object = world.site_object(ladder)
        objects = Objects([site_object])
        keyframes = KeyframeStore(args.out / "objects" / ladder)
        survey = Survey(world, ladder, objects, keyframes)
        navigator = Navigator(world, ladder)
        navigator.view = discovery_view(world, ladder)
        if navigator.view is None:
            summary[ladder] = {"error": "no discovery view"}
            continue
        camera = camera_for(world, navigator)
        survey.feed(camera(), force=True)
        kwargs = dict(is_free=world.free, min_sightings=1, mission="EVAL", by_section=True)
        if args.legacy or args.no_part_views:
            kwargs.update(max_extra_views=4, max_attempts=8)
        if args.no_part_views:
            kwargs.update(part_views=False, max_replan_views=0)
        inspection = Inspection(objects, keyframes, vlm, store, survey, navigator, camera, **kwargs)
        calls0, requests0 = vlm.calls, vlm.requests
        inspection.inspect(site_object)
        summary[ladder] = {
            "goals": navigator.goals,
            "views_seen": survey.seen,
            "kf_views": survey.kf_views,
            "keyframes": len(keyframes.for_object(ladder)),
            "status": site_object.status,
            "result": site_object.result,
            "vlm_calls": vlm.calls - calls0,
            "vlm_requests": vlm.requests - requests0,
            "seconds": round(time.time() - start, 1),
        }
        print(
            f"{ladder}: {site_object.status} {site_object.result.get('status')} goals {len(navigator.goals)} "
            f"keyframes {summary[ladder]['keyframes']} calls {vlm.calls - calls0} {summary[ladder]['seconds']} s",
            flush=True,
        )
        (args.out / "summary.json").write_text(json.dumps(summary, indent=1, default=str))


if __name__ == "__main__":
    main()
