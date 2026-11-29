"""Read the forms of a recorded run's objects again from the very keyframes that run kept (no new views):
isolates what the reader does with the same photos (crops, frame choice, prompts, label reader) from the drive.
Simulation evidence only. Runs whichever `ultron` is on PYTHONPATH (before / after a change).
    PYTHONPATH=src python3 scripts/inspect_eval/same_frames.py --run /home/.../simdemo_room/main4/data \
        --map LAD-003=L01,LAD-002=L04 --out OUT
Writes OUT/ladders/<GT id>/sheet.json and OUT/summary.json in run_eval.py's layout (score with score_eval.py,
--world room: the run's room is the original demo room)."""

import argparse
import json
import sys
import time
from pathlib import Path

from ultron.pipeline.inspection import Inspection
from ultron.pipeline.keyframes import KeyframeStore
from ultron.pipeline.types import SiteObject
from ultron.protocol.store import Store

sys.path.insert(0, str(Path(__file__).resolve().parent))
from run_eval import CALIBRATION, CountingVlm, Objects  # noqa: E402


class Survey:
    calibration = CALIBRATION
    announced = set()

    def tidy(self, *args):
        pass


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument(
        "--run", type=Path, required=True, help="a pipeline workspace: objects.json, keyframes.json"
    )
    ap.add_argument("--map", required=True, help="OBJECT=GT,... which ground-truth ladder each object is")
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--model", default="qwen3-vl:8b-instruct")
    ap.add_argument("--base-url", default="http://localhost:11434/v1")
    ap.add_argument("--cache", type=Path, default=None)
    args = ap.parse_args()
    mapping = dict(pair.split("=") for pair in args.map.split(","))
    args.out.mkdir(parents=True, exist_ok=False)
    saved = {o["id"]: o for o in json.loads((args.run / "objects.json").read_text())}
    keyframes = KeyframeStore(args.run)
    vlm = CountingVlm(
        model=args.model,
        triage_model=args.model,
        base_url=args.base_url,
        api_key="ollama",
        cache_dir=args.cache,
        timeout=900,
    )
    store = Store(args.out)
    summary = {}
    for object_id, ladder in mapping.items():
        fields = {k: v for k, v in saved[object_id].items() if k in SiteObject.__dataclass_fields__}
        fields.update(id=object_id, status="FOUND", result={})
        site_object = SiteObject(**fields)
        objects = Objects([site_object])
        inspection = Inspection(
            objects, keyframes, vlm, store, Survey(), min_sightings=1, mission="SAME", by_section=True
        )
        start, calls0, requests0 = time.time(), vlm.calls, vlm.requests
        job = inspection.prepare(site_object)
        answer = inspection.ask(job)
        inspection.finish(site_object, job, answer, [])
        # the sheet is kept under the ground-truth id, as run_eval.py does
        source = args.out / "ladders" / object_id
        if source.is_dir():
            source.rename(args.out / "ladders" / ladder)
        summary[ladder] = {
            "object": object_id,
            "status": site_object.status,
            "result": site_object.result,
            "photos": [f.name for f in job["frames"]],
            "vlm_calls": vlm.calls - calls0,
            "vlm_requests": vlm.requests - requests0,
            "keyframes": len(keyframes.for_object(object_id)),
            "goals": [],
            "seconds": round(time.time() - start, 1),
        }
        print(
            f"{object_id}={ladder}: {site_object.result.get('status')} calls {vlm.calls - calls0} "
            f"{summary[ladder]['seconds']} s",
            flush=True,
        )
        (args.out / "summary.json").write_text(json.dumps(summary, indent=1, default=str))


if __name__ == "__main__":
    main()
