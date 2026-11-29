"""Score inspection runs (run_eval.py output) against the ladderworld ground truth. Simulation evidence only.

Per visual criterion that applies to the ladder (ground truth not n/a; hands-on rows left out):
decided (ok or defect, not unknown), correct (decided and equal to the truth), defects found, false defects,
and unsupported OKs: an OK whose cited box does not lie on the ladder in the cited photo (instance
segmentation box) or that cites no box. Master data: each field the truth has, right or wrong or empty.
    python3 scripts/inspect_eval/score_eval.py --data DATA --world defect RUN_DIR [RUN_DIR ...]
"""

import argparse
import json
from pathlib import Path

try:
    from ultron.pipeline.parts import LYING, STANDING

    PART_ROWS = {p.name: set(p.criteria) for p in STANDING + LYING} | {"label": {"7.1"}}
except ImportError:  # the code before part crops: no crops to check against
    PART_ROWS = {}

GT_ROWS = {
    ("1_holme", "verformung"): "1.1",
    ("1_holme", "beschaedigung"): "1.2",
    ("1_holme", "scharfe_kanten"): "1.3",
    ("1_holme", "abnutzung"): "1.4",
    ("2_sprossen_stufen", "verformung"): "2.1",
    ("2_sprossen_stufen", "beschaedigung"): "2.2",
    ("2_sprossen_stufen", "scharfe_kanten"): "2.3",
    ("2_sprossen_stufen", "verbindung_holm"): "2.4",
    ("2_sprossen_stufen", "abnutzung"): "2.5",
    ("3_spreizsicherung", "vollstaendigkeit"): "3.1",
    ("3_spreizsicherung", "beschaedigung"): "3.3",
    ("4_beschlagteile", "beschaedigung_korrosion"): "4.1",
    ("4_beschlagteile", "vollstaendigkeit"): "4.2",
    ("4_beschlagteile", "abnutzung"): "4.4",
    ("5_fuesse_rollen", "vollstaendigkeit"): "5.1",
    ("5_fuesse_rollen", "abnutzung_beschaedigung"): "5.2",
    ("6_zubehoer", "vollstaendigkeit"): "6.1",
    ("7_kennzeichnung", "piktogramme"): "7.1",
}
MASTER = {
    "aufstiegsart": "type",
    "werkstoff": "material",
    "hersteller": "manufacturer",
    "artikel_typ_nummer": "art_no",
    "inventar_nummer": "inventory_no",
    "anzahl_sprossen": "rungs_steps",
}


def overlap(cited, truth):
    """Share of the cited box lying inside the ladder's box."""
    ix = max(0, min(cited[2], truth[2]) - max(cited[0], truth[0]))
    iy = max(0, min(cited[3], truth[3]) - max(cited[1], truth[1]))
    area = max(1, (cited[2] - cited[0]) * (cited[3] - cited[1]))
    return ix * iy / area


def same(field, value, truth):
    if value is None:
        return None
    if field == "aufstiegsart":
        return value == truth or (
            truth.startswith("Schiebeleiter") and value in ("Schiebeleiter", "Anlegeleiter")
        )
    if field == "werkstoff":
        return value == truth
    return "".join(ch for ch in str(value).lower() if ch.isalnum()) == "".join(
        ch for ch in str(truth).lower() if ch.isalnum()
    )


def score_run(run, gt, renders):
    summary = json.loads((run / "summary.json").read_text())
    out = {}
    for ladder, info in summary.items():
        sheet_path = run / "ladders" / ladder / "sheet.json"
        if not sheet_path.is_file():
            continue
        sheet = json.loads(sheet_path.read_text())
        last = sheet["inspections"][-1]
        truth = gt[ladder]["gt"]
        kf_views = info.get("kf_views", {})
        rows = {}
        for (section, item), cid in GT_ROWS.items():
            want = truth["checks"].get(section, {}).get(item)
            if want not in ("ok", "defect"):
                continue
            got = last["criteria"][cid]
            status = got["status"]
            supported = None
            if status == "ok" and "kf_views" in info:  # (a re-read of a recorded run has no segmentation)
                supported = False
                if got.get("photo") is not None and got.get("box"):
                    view = kf_views.get(last["photos"][got["photo"]]["source"])
                    if view:
                        boxes = json.loads((renders / f"{view}.boxes.json").read_text())
                        box = boxes.get(ladder, {}).get("box")
                        supported = bool(box) and overlap(got["box"], box) >= 0.3
                    crops = [c for c in last.get("evidence_crops") or [] if c["photo"] == got["photo"]]
                    if (
                        supported and crops
                    ):  # part-aware: the cited region must be a crop of a part showing this row
                        cx, cy = (got["box"][0] + got["box"][2]) / 2, (got["box"][1] + got["box"][3]) / 2
                        holding = [
                            c
                            for c in crops
                            if c["box"][0] <= cx <= c["box"][2] and c["box"][1] <= cy <= c["box"][3]
                        ]
                        supported = any(cid in PART_ROWS.get(c["part"].split("-")[0], set()) for c in holding)
            rows[cid] = {
                "truth": want,
                "status": status,
                "supported": supported,
                "suspected": got.get("suspected"),
                "dropped": status == "not_visible" and "nicht belegt" in (got.get("remark") or ""),
            }
        n = len(rows)
        decided = [c for c, r in rows.items() if r["status"] in ("ok", "defect")]
        correct = [c for c in decided if rows[c]["status"] == rows[c]["truth"]]
        defects = [c for c, r in rows.items() if r["truth"] == "defect"]
        found = [c for c in defects if rows[c]["status"] == "defect"]
        suspected = [c for c in defects if rows[c]["status"] == "human_check"]
        false_defects = [c for c, r in rows.items() if r["truth"] == "ok" and r["status"] == "defect"]
        false_suspicions = [
            c
            for c, r in rows.items()
            if r["truth"] == "ok" and r["status"] == "human_check" and r["suspected"]
        ]
        unsupported = [c for c, r in rows.items() if r["status"] == "ok" and r["supported"] is False]
        missed_as_ok = [c for c in defects if rows[c]["status"] == "ok"]
        dropped = [f"{c}({rows[c]['truth']})" for c, r in rows.items() if r.get("dropped")]
        master = {}
        for field, key in MASTER.items():
            t = truth["data"].get(key)
            if t is None:
                continue
            master[field] = same(field, sheet["master"].get(field), t)
        due = truth["data"].get("next_inspection")
        ni = last.get("next_inspection") or {}
        if due:
            y, m = (int(v) for v in due.split("-"))
            master["naechste_pruefung"] = (
                None if ni.get("year") is None else (ni.get("year"), ni.get("month")) == (y, m)
            )
        out[ladder] = {
            "rows": n,
            "decided": len(decided),
            "correct": len(correct),
            "defects": len(defects),
            "found": found,
            "suspected": suspected,
            "false_defects": false_defects,
            "false_suspicions": false_suspicions,
            "unsupported_ok": unsupported,
            "missed_as_ok": missed_as_ok,
            "dropped_defects": dropped,
            "light": last.get("light"),
            "master": master,
            "result": last["result"],
            "truth_result": truth.get("result"),
            "goals": len(info.get("goals", [])),
            "keyframes": info.get("keyframes"),
            "vlm_calls": info.get("vlm_requests", info.get("vlm_calls")),
            "label_conflicts": (last.get("label_reader") or {}).get("conflicts", []),
            "detail": rows,
        }
    return out


def table(name, scored):
    keys = ("rows", "decided", "correct", "defects")
    tot = {k: sum(s[k] for s in scored.values()) for k in keys}
    found = sum(len(s["found"]) for s in scored.values())
    susp = sum(len(s["suspected"]) for s in scored.values())
    false = sum(len(s["false_defects"]) for s in scored.values())
    unsup = sum(len(s["unsupported_ok"]) for s in scored.values())
    missed_ok = sum(len(s.get("missed_as_ok", [])) for s in scored.values())
    green_bad = [k for k, s in scored.items() if s.get("light") == "green" and s["truth_result"] != "ok"]
    alarm_good = [
        f"{k} {s.get('light')}"
        for k, s in scored.items()
        if s.get("light") in ("red", "amber") and s["truth_result"] == "ok"
    ]
    false_susp = sum(len(s.get("false_suspicions", [])) for s in scored.values())
    dropped = [d for s in scored.values() for d in s.get("dropped_defects", [])]
    dropped_ok, dropped_bad = (
        sum(d.endswith("(ok)") for d in dropped),
        sum(d.endswith("(defect)") for d in dropped),
    )
    m_right = sum(1 for s in scored.values() for v in s["master"].values() if v)
    m_wrong = sum(1 for s in scored.values() for v in s["master"].values() if v is False)
    m_all = sum(len(s["master"]) for s in scored.values())
    goals = sum(s["goals"] for s in scored.values())
    calls = sum(s["vlm_calls"] or 0 for s in scored.values())
    print(
        f"| {name} | {tot['decided']}/{tot['rows']} ({100 * tot['decided'] / max(1, tot['rows']):.0f} %) | "
        f"{tot['correct']}/{tot['decided']} ({100 * tot['correct'] / max(1, tot['decided']):.0f} %) | "
        f"{found}/{tot['defects']} (+{susp} suspected) | {missed_ok} | {false} (+{false_susp} suspected) | "
        f"{', '.join(alarm_good) or 'none'} | {dropped_ok} / {dropped_bad} | {unsup} | "
        f"{m_right} right, {m_wrong} wrong of {m_all} | {', '.join(green_bad) or 'none'} | {goals} | {calls} |"
    )


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--data", type=Path, required=True)
    ap.add_argument("--world", default="defect")
    ap.add_argument("runs", type=Path, nargs="+")
    args = ap.parse_args()
    gt = json.loads((args.data / f"{args.world}_gt.json").read_text())
    renders = args.data / f"{args.world}_render"
    print(
        "| run | decided | correct of decided | defects found | defect rows called OK | false defects | "
        "red/amber on a good ladder | unpinned defects dropped (truth ok / defect) | unsupported OK | master data | green with a real defect | view goals | VLM requests (cache hits too) |"
    )
    print("|---|---|---|---|---|---|---|---|---|---|---|---|---|")
    for run in args.runs:
        scored = score_run(run, gt, renders)
        (run / "score.json").write_text(json.dumps(scored, indent=1, default=str))
        table(run.name, scored)
    for run in args.runs:
        scored = json.loads((run / "score.json").read_text())
        print(f"\n{run.name}")
        for ladder, s in scored.items():
            print(
                f"  {ladder}: decided {s['decided']}/{s['rows']} correct {s['correct']} found {s['found']} of "
                f"{s['defects']} suspected {s['suspected']} called-ok {s.get('missed_as_ok')} false {s['false_defects']} susp {s.get('false_suspicions')} "
                f"unsupported {s['unsupported_ok']} dropped {s.get('dropped_defects')} light {s.get('light')} "
                f"result {s['result']} (truth {s['truth_result']}) master {s['master']} conflicts {s['label_conflicts']}"
            )


if __name__ == "__main__":
    main()
