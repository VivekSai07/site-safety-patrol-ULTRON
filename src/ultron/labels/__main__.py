"""python -m ultron.labels --photos DIR [--backend cloud|ollama|both] [--out outputs/labels]"""
import argparse
from datetime import date
import json
from pathlib import Path
import sys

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


def main(argv=None):
    parser = argparse.ArgumentParser(prog="python -m ultron.labels", description=__doc__)
    parser.add_argument("--photos", type=Path, required=True, help="nesseler-data/photos")
    parser.add_argument("--dataset", type=Path, default=DATASET, help="groups + expected values JSON")
    parser.add_argument("--backend", choices=("cloud", "ollama", "both"), default="both")
    parser.add_argument("--out", type=Path, default=Path("outputs/labels"))
    parser.add_argument("--only", nargs="*", help="ladder names to run (default: all)")
    parser.add_argument("--today", default=None, help="YYYY-MM (default: this month)")
    args = parser.parse_args(argv)

    today = tuple(int(x) for x in args.today.split("-")) if args.today else (date.today().year, date.today().month)
    dataset = json.loads(args.dataset.read_text())
    expected = dataset.get("expected", {})
    plan = ladders(args.photos, dataset.get("groups", {}))
    if args.only:
        plan = {k: v for k, v in plan.items() if k in args.only}

    results = {}
    for name in (("cloud", "ollama") if args.backend == "both" else (args.backend,)):
        try:
            config = pipeline.backend(name, args.out / "cache" / name)
        except VlmError as error:
            print(f"[{name}] skipped: {error}", file=sys.stderr)
            continue
        model = config["model"]
        records = []
        for ladder, paths in plan.items():
            record = pipeline.run_ladder(ladder, paths, config["vlm"], config["max_side"], args.out / name, today,
                                         config["box_pixels"], config["max_images"])
            record["page1"].update(backend=name, model=model)
            (args.out / name / f"{ladder}.json").write_text(json.dumps(record, ensure_ascii=False, indent=1, default=str))
            checks = score.score(record["page1"], expected.get(ladder, {}))
            hit = sum(ok for *_, ok in checks.values())
            print(f"[{name}] {ladder:22s} {record['page1']['plakette_status']:9s} "
                  f"{hit}/{len(checks)} checked  {record['seconds']:6.1f}s  {'; '.join(record['errors'])[:120]}", flush=True)
            records.append(record)
        results[name] = {"model": model, "ladders": records}
    if not results:
        return 1
    path = report.build(results, expected, args.out, today)
    print(f"report: {path.resolve()}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
