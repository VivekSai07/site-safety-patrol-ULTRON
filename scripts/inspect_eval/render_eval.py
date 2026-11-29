"""Render the inspection-evaluation views in Isaac Sim (run inside the sitegen Isaac container):
colour (1280x720, fy 643.6 like the B2 rig's D457), depth (16-bit mm) and each ladder's visible box from
instance segmentation (what the 3D-projection association gives the pipeline: the object's box in that
photo, occlusion included). Simulation only.
    /isaac-sim/python.sh render_eval.py WORLD_DIR VIEWS.json OUT_DIR [--spp 16]"""

import argparse
import json
import re
from pathlib import Path

from isaacsim import SimulationApp

ap = argparse.ArgumentParser()
ap.add_argument("world")
ap.add_argument("views")
ap.add_argument("out")
ap.add_argument("--width", type=int, default=1280)
ap.add_argument("--height", type=int, default=720)
ap.add_argument("--spp", type=int, default=16)
ap.add_argument("--focal", type=float, default=18.102, help="mm on a 36 mm aperture: fx 643.6 px at 1280")
args = ap.parse_args()
app = SimulationApp(
    {"headless": True, "extra_args": ["--/crashreporter/enabled=false", "--/telemetry/enabled=false"]}
)

import carb  # noqa: E402
import numpy as np  # noqa: E402
import omni.replicator.core as rep  # noqa: E402
import omni.usd  # noqa: E402
from PIL import Image  # noqa: E402
from pxr import Gf, UsdGeom  # noqa: E402

LADDER = re.compile(r"/(L\d\d)(/|$)")


def look_at(cam, eye, target):
    eye, target = np.array(eye, float), np.array(target, float)
    f = target - eye
    f /= np.linalg.norm(f)
    r = np.cross(f, [0.0, 0.0, 1.0])
    r /= np.linalg.norm(r)
    u = np.cross(r, f)
    m = np.eye(4)
    m[:3, 0], m[:3, 1], m[:3, 2], m[:3, 3] = r, u, -f, eye
    xf = UsdGeom.Xformable(cam)
    xf.ClearXformOpOrder()
    xf.AddTransformOp().Set(Gf.Matrix4d(*m.T.ravel().tolist()))


def main():
    wdir, out = Path(args.world).resolve(), Path(args.out).resolve()
    out.mkdir(parents=True, exist_ok=True)
    ctx = omni.usd.get_context()
    ctx.open_stage(str(wdir / "world.usda"))
    for _ in range(20):
        app.update()
    stage = ctx.get_stage()
    s = carb.settings.get_settings()
    s.set("/rtx/post/tonemap/op", 4)
    s.set("/rtx/post/histogram/enabled", True)
    s.set("/rtx-transient/resourcemanager/enableTextureStreaming", False)
    s.set("/omni/replicator/captureOnPlay", False)
    cam = UsdGeom.Camera.Define(stage, "/World/EvalCam")
    cam.CreateFocalLengthAttr(args.focal)
    cam.CreateHorizontalApertureAttr(36.0)
    cam.CreateVerticalApertureAttr(36.0 * args.height / args.width)
    cam.CreateClippingRangeAttr(Gf.Vec2f(0.05, 500.0))
    rp = rep.create.render_product("/World/EvalCam", (args.width, args.height))
    rgb = rep.AnnotatorRegistry.get_annotator("rgb")
    rgb.attach([rp])
    dep = rep.AnnotatorRegistry.get_annotator("distance_to_image_plane")
    dep.attach([rp])
    seg = rep.AnnotatorRegistry.get_annotator(
        "instance_id_segmentation_fast", init_params={"colorize": False}
    )
    seg.attach([rp])
    boxes = {}  # noqa: F841
    views = json.loads(Path(args.views).read_text())
    done = {p.stem for p in out.glob("*.jpg")}
    for k, (name, eye, target) in enumerate(views):
        if name in done and (out / f"{name}.boxes.json").exists():
            continue
        look_at(cam.GetPrim(), eye, target)
        rep.orchestrator.step(rt_subframes=args.spp)
        Image.fromarray(np.asarray(rgb.get_data())[..., :3]).save(out / f"{name}.jpg", quality=92)
        z = np.asarray(dep.get_data(), float)
        z = np.where(np.isfinite(z) & (z < 65.0), z, 0)
        Image.fromarray((z * 1000).astype(np.uint16)).save(out / f"{name}_depth.png")
        d = seg.get_data()
        ids, info = np.asarray(d["data"]), d["info"]["idToLabels"]
        found = {}
        for key, path in info.items():
            m = LADDER.search(str(path))
            if m:
                found.setdefault(m.group(1), []).append(int(key))
        h, w = ids.shape[:2]
        view_boxes = {}
        for lad, keys in found.items():
            mask = np.isin(ids, keys)
            n = int(mask.sum())
            if n < 50:
                continue
            ys, xs = np.nonzero(mask)
            view_boxes[lad] = {
                "box": [
                    int(xs.min() * 1000 / w),
                    int(ys.min() * 1000 / h),
                    int(np.ceil((xs.max() + 1) * 1000 / w)),
                    int(np.ceil((ys.max() + 1) * 1000 / h)),
                ],
                "pixels": n,
            }
        (out / f"{name}.boxes.json").write_text(json.dumps(view_boxes))
        if k % 20 == 0:
            print(f"[lw] {k}/{len(views)} {name} {sorted(view_boxes)}", flush=True)
    print("[lw] done", flush=True)


try:
    main()
finally:
    app.close()
