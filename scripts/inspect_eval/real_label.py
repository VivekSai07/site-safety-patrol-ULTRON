"""The label reader (as the form reader runs it, `labels.inline.read_labels`) on frames of a real recording.
PYTHONPATH=src python3 scripts/inspect_eval/real_label.py FRAMES_DIR bag-00001 bag-00006 ... [--model M]"""

import argparse
import json
from pathlib import Path

from ultron.labels.inline import merge, read_labels
from ultron.protocol.frames import Frame
from ultron.protocol.vlm import OpenAIVlm


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("frames", type=Path)
    ap.add_argument("names", nargs="+")
    ap.add_argument("--model", default="qwen3-vl:8b-instruct")
    ap.add_argument("--base-url", default="http://localhost:11434/v1")
    ap.add_argument("--today", default="2026-11")
    args = ap.parse_args()
    meta = json.loads((args.frames / "frames.json").read_text())
    frames = [Frame.from_file(args.frames / f"{n}.jpg", name=n) for n in args.names]
    # pixels per metre from the depth image's near surface where there is one (else unknown: searched anyway)
    details = [
        (meta[n].get("fy") or 644.8) / meta[n]["depth_p5_median"][0]
        if meta[n].get("depth_p5_median")
        else None
        for n in args.names
    ]
    vlm = OpenAIVlm(
        model=args.model,
        triage_model=args.model,
        base_url=args.base_url,
        api_key="ollama",
        cache_dir=args.frames / "vlm-cache",
        timeout=900,
    )
    result = read_labels(
        vlm,
        frames,
        [None] * len(frames),
        today=tuple(int(v) for v in args.today.split("-")),
        max_frames=len(frames),
    )
    page1 = result["page1"]
    # what stands in the master data after the merge rule (no form-reader answer here: an empty one)
    stands, _, conflicts, provenance = merge(page1, {}, {"present": False}, result["trusted"])
    keep = {
        k: page1.get(k)
        for k in (
            "hersteller",
            "artikel_typ_nr",
            "aufstiegsart",
            "anzahl_stufen",
            "leiterlaenge_m",
            "inventar_nr",
            "naechste_pruefung_mm_yyyy",
            "plakette_status",
            "flags",
            "barcodes",
        )
    }
    print(
        json.dumps(
            {
                "trusted": result["trusted"],
                "stands": stands,
                "provenance": provenance,
                "needs_manual_review": page1.get("needs_manual_review"),
                "page1": keep,
                "evidence": page1.get("evidence"),
                "sources": result["sources"],
                "searched": [args.names[i] for i in result["searched"]],
                "errors": result["errors"],
                "details_px_per_m": details,
                "calls": vlm.calls,
            },
            indent=1,
            ensure_ascii=False,
            default=str,
        )
    )


if __name__ == "__main__":
    main()
