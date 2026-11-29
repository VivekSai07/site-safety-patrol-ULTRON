"""Self-contained HTML report: annotated views, zoomed crops, readings and Page 1 per backend."""

import base64
import html
import io
from pathlib import Path

from PIL import Image

from . import score

PAGE1 = (
    ("inventar_nr", "Inventar-Nr."),
    ("hersteller", "Hersteller"),
    ("artikel_typ_nr", "Artikel-/Typ-Nr."),
    ("aufstiegsart", "Aufstiegsart"),
    ("anzahl_stufen", "Sprossen/Stufen"),
    ("leiterlaenge_m", "Leiterlänge [m]"),
    ("naechste_pruefung_mm_yyyy", "Nächste Prüfung"),
    ("plakette_status", "Prüfplakette"),
)

CSS = """
:root{--bg:#f6f7f9;--card:#fff;--ink:#1c2330;--mute:#677085;--line:#dfe3ea;--ok:#1f8a4c;--bad:#c0392b;--warn:#b7791f;--info:#2563eb}
@media (prefers-color-scheme:dark){:root{--bg:#12151b;--card:#1b2029;--ink:#e6e9ef;--mute:#9aa3b5;--line:#2c3340}}
*{box-sizing:border-box}body{margin:0;background:var(--bg);color:var(--ink);font:14px/1.45 system-ui,sans-serif;padding:24px 16px}
main{max-width:1280px;margin:0 auto}h1{font-size:22px;margin:0 0 4px}h2{font-size:17px;margin:0}
.sub{color:var(--mute);margin:0 0 20px}.card{background:var(--card);border:1px solid var(--line);border-radius:10px;padding:16px;margin:0 0 18px}
table{border-collapse:collapse;width:100%}td,th{border-bottom:1px solid var(--line);padding:5px 8px;text-align:left;vertical-align:top}
th{color:var(--mute);font-weight:600;font-size:12px}.scroll{overflow-x:auto}
.badge{display:inline-block;padding:1px 8px;border-radius:99px;font-weight:700;font-size:12px;color:#fff}
.VALID{background:var(--ok)}.EXPIRED{background:var(--bad)}.MISSING{background:var(--bad)}.ILLEGIBLE{background:var(--warn)}
.hit{color:var(--ok);font-weight:700}.miss{color:var(--bad);font-weight:700}.flag{display:inline-block;font-size:11px;border:1px solid var(--line);border-radius:4px;padding:0 5px;margin:2px 2px 0 0;color:var(--mute)}
.strip{display:flex;gap:10px;overflow-x:auto;padding:6px 0}.strip figure{margin:0;flex:0 0 auto}.strip img{height:230px;border-radius:6px;border:1px solid var(--line)}
.strip figcaption{font-size:11px;color:var(--mute);max-width:260px}.crops img{height:170px}
.head{display:flex;gap:12px;align-items:baseline;flex-wrap:wrap;margin-bottom:10px}.backend{font-weight:700;margin:14px 0 2px}
.legend span{display:inline-block;width:10px;height:10px;border-radius:2px;margin:0 4px 0 10px}
"""


def _img(path, height=460):
    image = Image.open(path).convert("RGB")
    image.thumbnail((height * 3, height))
    buffer = io.BytesIO()
    image.save(buffer, "JPEG", quality=72)
    return "data:image/jpeg;base64," + base64.b64encode(buffer.getvalue()).decode()


def _cell(value):
    return "<span style='color:var(--mute)'>—</span>" if value is None else html.escape(str(value))


def _badges(status):
    return " ".join(f"<span class='badge {k}'>{k} {v}</span>" for k, v in sorted(status.items()))


def _flags(page1):
    flags = "".join("<span class='flag'>" + html.escape(f) + "</span>" for f in page1["flags"])
    codes = ", ".join(c["text"] for c in page1["barcodes"]) or "none"
    return (
        f"<td>{flags}<div class='sub' style='margin:4px 0 0'>{html.escape(page1.get('notes') or '')}</div>"
        f"<div class='sub' style='margin:0'>barcodes: {html.escape(codes)}</div></td>"
    )


def build(results, expected, out_dir, today):
    """results: {backend: {"model": str, "ladders": [record]}} -> report.html path."""
    out_dir = Path(out_dir)
    backends = list(results)
    ladders = list(dict.fromkeys(r["ladder"] for b in backends for r in results[b]["ladders"]))
    by = {b: {r["ladder"]: r for r in results[b]["ladders"]} for b in backends}
    parts = [
        f"<title>Ladder Label Reader</title><style>{CSS}</style><main>",
        "<h1>Ladder label &amp; Prüfplakette reader</h1>",
        f"<p class='sub'>Kontrollblatt Page 1 from photos · today = {today[1]:02d}/{today[0]} · "
        "visual evidence for a qualified person, not a safe-to-use certificate</p>",
    ]

    rows = []
    for b in backends:
        hits = total = 0
        status = {}
        for ladder, record in by[b].items():
            status[record["page1"]["plakette_status"]] = status.get(record["page1"]["plakette_status"], 0) + 1
            for _, _, ok in score.score(record["page1"], expected.get(ladder, {})).values():
                hits, total = hits + ok, total + 1
        seconds = sum(r["seconds"] for r in by[b].values())
        rows.append(
            f"<tr><td><b>{html.escape(b)}</b></td><td>{html.escape(results[b]['model'])}</td>"
            f"<td>{hits}/{total} ({100 * hits / max(total, 1):.0f}%)</td>"
            f"<td>{_badges(status)}</td>"
            f"<td>{seconds:.0f} s</td></tr>"
        )
    parts.append(
        "<div class='card scroll'><h2>Summary</h2><table><tr><th>Backend</th><th>Model (locate / read)</th>"
        "<th>Hand-checked fields correct</th><th>Prüfplakette status</th><th>Time</th></tr>"
        + "".join(rows)
        + "</table></div>"
    )
    parts.append(
        "<p class='legend sub'>Boxes:<span style='background:#00a0ff'></span>type label"
        "<span style='background:#ff3c3c'></span>Prüfplakette<span style='background:#ff9600'></span>"
        "embedded-sticker zoom<span style='background:#28c850'></span>hand-written ID · c = confidence, "
        "s = view score (confidence × log area × log sharpness)</p>"
    )

    for ladder in ladders:
        want = expected.get(ladder, {})
        head = "".join(f"<th>{html.escape(b)}</th>" for b in backends)
        body = []
        for key, label in PAGE1:
            cells = []
            for b in backends:
                record = by[b].get(ladder)
                got = record["page1"].get(key) if record else None
                shown = (
                    f"<span class='badge {got}'>{got}</span>"
                    if key == "plakette_status" and got
                    else _cell(got)
                )
                if key in want:
                    shown += (
                        " <span class='hit'>✓</span>"
                        if score.match(key, got, want[key])
                        else " <span class='miss'>✗</span>"
                    )
                method = (record or {}).get("page1", {}).get("evidence", {}).get(key, {}).get("method")
                if method and method != "vlm":
                    shown += f" <span class='flag'>{method}</span>"
                cells.append(f"<td>{shown}</td>")
            expect = want.get(key)
            expect = " or ".join(expect) if isinstance(expect, list) else expect
            body.append(f"<tr><td>{label}</td>{''.join(cells)}<td>{_cell(expect)}</td></tr>")
        flags = "".join(_flags(by[b][ladder]["page1"]) if ladder in by[b] else "<td></td>" for b in backends)
        body.append(f"<tr><td>Flags / notes</td>{flags}<td></td></tr>")
        parts.append(
            f"<section class='card'><div class='head'><h2>{html.escape(ladder)}</h2>"
            f"<span class='sub'>{len(next(iter(by[b][ladder] for b in backends if ladder in by[b]))['views'])} photo(s)</span></div>"
            f"<div class='scroll'><table><tr><th>Page 1 field</th>{head}<th>Hand-checked</th></tr>{''.join(body)}</table></div>"
        )
        for b in backends:
            record = by[b].get(ladder)
            if not record:
                continue
            base = out_dir / b
            views = sorted(record["views"], key=lambda v: v["best_score"], reverse=True)
            parts.append(
                f"<div class='backend'>{html.escape(b)} · views ranked best first · {record['seconds']} s</div><div class='strip'>"
            )
            for v in views:
                parts.append(
                    f"<figure><img src='{_img(base / v['annotated'])}' alt=''><figcaption>{html.escape(v['photo'])} · "
                    f"score {v['best_score']} · sharpness {v['sharpness']}</figcaption></figure>"
                )
            parts.append("</div><div class='strip crops'>")
            used = {s.get("crop") for s in record["read_sources"]}
            for c in sorted(record["crops"], key=lambda c: c["score"], reverse=True):
                mark = " · <b>sent to reader</b>" if c["file"] in used else ""
                parts.append(
                    f"<figure><img src='{_img(base / c['file'], 340)}' alt=''><figcaption>{c['cls']} · "
                    f"s={c['score']}{mark}</figcaption></figure>"
                )
            parts.append("</div>")
            for error in record["errors"]:
                parts.append(f"<p class='miss'>{html.escape(error[:300])}</p>")
        parts.append("</section>")
    parts.append("</main>")
    path = out_dir / "report.html"
    path.write_text("\n".join(parts), encoding="utf-8")
    return path
