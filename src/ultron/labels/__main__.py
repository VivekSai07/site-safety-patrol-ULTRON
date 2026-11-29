"""python -m ultron.labels --photos DIR | --objectmap DIR [--backend cloud|ollama|both] [--out outputs/labels]

--objectmap reads the ladders of a pipeline object map (runs/sites/<site>/<map-id>: objects.json and
keyframes.json) and sends each one only its best few keyframes (--max-photos), one per side first.
It defaults to Ollama; cloud processing requires explicitly choosing cloud or both. Dataset expectations
apply only to --photos, not to unrelated object-map IDs.
Results are separate JSON/report files for a human reviewer; they are not imported into ObjectMap
inspection evidence and never constitute a safe-to-use verdict."""

import argparse
import json
import sys
from datetime import date
from pathlib import Path

from ..protocol.vlm import VlmError
from . import pipeline, report, score

DATASET = Path(__file__).with_name("nesseler.json")
PHOTO_SUFFIXES = (".jpg", ".jpeg", ".png")


def ladders(photos, groups):
    """{ladder: [paths]}: listed groups first, then every other top-level photo as its own ladder."""
    out, used = {}, set()
    for name, files in groups.items():
        paths = [photos / f for f in files if (photos / f).is_file()]
        if paths:
            out[name] = paths
            used.update(p.resolve() for p in paths)
    for path in sorted(photos.iterdir()):
        if path.suffix.lower() in PHOTO_SUFFIXES and path.resolve() not in used:
            out[path.stem] = [path]
    return out


def objectmap_ladders(root, max_photos=3, only=None):
    """{object id: [keyframe paths]} for each ladder still on the map, best per side first.

    Each photo costs one vision-model call to locate the label, so few, varied, sharp views are sent:
    the best keyframe of each side (pipeline keyframe quality: score, size, sharpness), then the next best."""
    from ..pipeline.keyframes import quality
    from ..pipeline.types import Keyframe

    if max_photos < 1:
        raise ValueError("--max-photos must be at least one")
    root = Path(root).resolve()
    objects = json.loads((root / "objects.json").read_text())
    keyframes = [Keyframe(**item) for item in json.loads((root / "keyframes.json").read_text())]
    out = {}
    for item in objects:
        if (
            item.get("kind") != "ladder"
            or item.get("status") in ("REJECTED", "MOVED")
            or (only and item["id"] not in only)
        ):
            continue
        name = item["id"]
        if not isinstance(name, str) or not name or Path(name).name != name or name in (".", ".."):
            raise ValueError(f"invalid object id: {name!r}")
        available = []
        for keyframe in keyframes:
            if keyframe.object_id != name:
                continue
            path = (root / keyframe.file).resolve()
            if not path.is_relative_to(root):
                raise ValueError(f"keyframe outside object map: {keyframe.file}")
            if path.is_file():
                available.append(keyframe)
        chosen = pipeline.spread(sorted(available, key=quality, reverse=True), lambda k: k.side)
        if chosen:
            paths = [root / k.file for k in chosen[:max_photos]]
            if len({path.name for path in paths}) != len(paths):
                raise ValueError(f"duplicate photo names for {name}; cannot preserve evidence provenance")
            out[name] = paths
        else:
            print(f"[objectmap] {name}: no available keyframes; skipped", file=sys.stderr)
    return out


def main(argv=None):
    """Entry point for `python -m ultron.labels`."""
    parser = argparse.ArgumentParser(prog="python -m ultron.labels", description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--photos", type=Path, help="nesseler-data/photos")
    source.add_argument("--objectmap", type=Path, help="pipeline object map folder (runs/sites/SITE/MAP-ID)")
    parser.add_argument(
        "--max-photos", type=int, default=3, help="--objectmap: keyframes per ladder (one model call each)"
    )
    parser.add_argument("--dataset", type=Path, default=DATASET, help="groups + expected values JSON")
    parser.add_argument(
        "--backend",
        choices=("cloud", "ollama", "both"),
        help="default: ollama for --objectmap, both for --photos",
    )
    parser.add_argument("--out", type=Path, default=Path("outputs/labels"))
    parser.add_argument("--only", nargs="*", help="ladder names to run (default: all)")
    parser.add_argument("--today", default=None, help="YYYY-MM (default: this month)")
    args = parser.parse_args(argv)

    today = (
        tuple(int(x) for x in args.today.split("-"))
        if args.today
        else (date.today().year, date.today().month)
    )
    try:
        dataset = json.loads(args.dataset.read_text()) if not args.objectmap else {}
        expected = dataset.get("expected", {})
        plan = (
            objectmap_ladders(args.objectmap, args.max_photos, args.only)
            if args.objectmap
            else ladders(args.photos, dataset.get("groups", {}))
        )
    except (OSError, ValueError, TypeError, KeyError) as error:
        print(f"labels input error: {error}", file=sys.stderr)
        return 1
    if args.only:
        plan = {k: v for k, v in plan.items() if k in args.only}
    if not plan:
        print("labels input error: no ladders with available photos", file=sys.stderr)
        return 1

    results = {}
    selected_backend = args.backend or ("ollama" if args.objectmap else "both")
    for name in ("cloud", "ollama") if selected_backend == "both" else (selected_backend,):
        try:
            config = pipeline.backend(name, args.out / "cache" / name)
        except VlmError as error:
            print(f"[{name}] skipped: {error}", file=sys.stderr)
            continue
        model = config["model"]
        records = []
        for ladder, paths in plan.items():
            record = pipeline.run_ladder(
                ladder,
                paths,
                config["vlm"],
                config["max_side"],
                args.out / name,
                today,
                config["box_pixels"],
                config["max_images"],
            )
            record["page1"].update(backend=name, model=model)
            (args.out / name / f"{ladder}.json").write_text(
                json.dumps(record, ensure_ascii=False, indent=1, default=str)
            )
            checks = score.score(record["page1"], expected.get(ladder, {}))
            hit = sum(ok for *_, ok in checks.values())
            print(
                f"[{name}] {ladder:22s} {record['page1']['plakette_status']:9s} "
                f"{hit}/{len(checks)} checked  {record['seconds']:6.1f}s  {'; '.join(record['errors'])[:120]}",
                flush=True,
            )
            records.append(record)
        results[name] = {"model": model, "ladders": records}
    if not results:
        return 1
    path = report.build(results, expected, args.out, today)
    print(f"report: {path.resolve()}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
