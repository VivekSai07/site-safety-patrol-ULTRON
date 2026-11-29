"""Camera poses around every ladder of a ladderworld room, for the inspection evaluation (simulation only).

For each ladder: 8 viewing directions (45 degree steps, the bearing from the ladder to the camera, as the
pipeline counts sides) x ranges from the ladder's near face. The camera stands where the B2's head camera
would (0.885 m up, pitched 0.8 deg down, 0.34 m ahead of a base the GT occupancy map says is free).
    python3 scripts/inspect_eval/grid.py WORLD_DIR OUT.json
Writes [[name, eye, target], ...] for room_stills-style rendering plus OUT.meta.json (per view: ladder,
side, face range, camera range to the footprint centre, base pose)."""

import json
import math
import sys
from pathlib import Path

import numpy as np

CAM_H, PITCH, FORWARD, RADIUS = 0.885, math.radians(0.8), 0.34, 0.35
FACE = (
    0.38,
    0.45,
    0.6,
    0.75,
    0.95,
    1.2,
    1.5,
    1.8,
    2.3,
    3.0,
)  # 0.38: close enough to read a label (1500 px/m)


def footprint_extent(poly, centre, bearing):
    d = np.array([math.cos(bearing), math.sin(bearing)])
    return float(max((np.asarray(p) - centre) @ d for p in poly))


def free_fn(world_dir):
    meta = dict(
        line.split(": ", 1) for line in (world_dir / "map.yaml").read_text().splitlines() if ": " in line
    )
    res = float(meta["resolution"])
    ox, oy = json.loads(meta["origin"])[:2]
    occ = np.load(world_dir / "map_occ.npy")
    field = json.loads((world_dir / "world.json").read_text())["field"]
    r = int(math.ceil(RADIUS / res))

    def free(x, y):
        if not (RADIUS <= x <= field[0] - RADIUS and RADIUS <= y <= field[1] - RADIUS):
            return False
        i, j = int((y - oy) / res), int((x - ox) / res)
        return not occ[max(0, i - r) : i + r + 1, max(0, j - r) : j + r + 1].any()

    return free


def main():
    world_dir, out = Path(sys.argv[1]), Path(sys.argv[2])
    world = json.loads((world_dir / "world.json").read_text())
    free = free_fn(world_dir)
    views, meta = [], {}
    for it in world["items"]:
        if it["category"] != "ladder":
            continue
        poly = it["footprint"]
        centre = np.mean(np.asarray(poly, float), axis=0)
        for side in range(8):
            b = side * math.pi / 4
            ext = footprint_extent(poly, centre, b)
            for face in FACE:
                r = ext + face
                cx, cy = centre[0] + r * math.cos(b), centre[1] + r * math.sin(b)
                bx, by = cx + FORWARD * math.cos(b), cy + FORWARD * math.sin(b)  # base behind the camera
                if not free(bx, by):
                    continue
                yaw = b + math.pi
                eye = [round(cx, 3), round(cy, 3), CAM_H]
                target = [
                    round(cx + math.cos(yaw), 3),
                    round(cy + math.sin(yaw), 3),
                    round(CAM_H - math.tan(PITCH), 4),
                ]
                name = f"{it['id']}_s{side}_f{face:.2f}"
                views.append([name, eye, target])
                meta[name] = {
                    "ladder": it["id"],
                    "side": side,
                    "face": face,
                    "range": round(r, 3),
                    "extent": round(ext, 3),
                    "base": [round(bx, 3), round(by, 3), round(yaw, 4)],
                    "centre": [round(float(centre[0]), 3), round(float(centre[1]), 3)],
                }
    out.write_text(json.dumps(views))
    out.with_suffix(".meta.json").write_text(json.dumps(meta, indent=1))
    print(len(views), "views")


if __name__ == "__main__":
    main()
