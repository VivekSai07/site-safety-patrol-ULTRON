# ULTRON pitch deck: handoff for Claude Code

A 5-minute pitch for the nesseler Site Safety Patrol challenge (Construction Robotics Hackathon 2026, Aachen). This is the source of a live deck made in Claude: [ULTRON Dashboard: the 5-minute pitch](https://claude.ai/artifact/RsmuyS7xbHWdmL1VLonKbj). Its design system is here: [ULTRON](https://claude.ai/artifact/R39dRrUkpMojbvemTTe1qW).

Open `deck/preview.html` in a browser to see every slide with its speaker notes.

**Current deck (29 Nov): `../ULTRON pitch v4.pptx`.** It is the version to present: a hackathon showcase (the problem, then the features), 10 slides plus the two appendix slides. It replaces `ULTRON Dashboard the 5-minute pitch.pptx`, which is removed. Against the HTML source below it differs on purpose:

- no `proof` slide (test-result numbers) and no `pilot` slide (KPIs and the ask): the team is not proposing a pilot;
- slide titles name the feature instead of a slogan, and the body lines are reworded plainly;
- the closing slide says "Questions";
- its speaker notes still carry the earlier wording.

The HTML source (`deck/`) has **not** been brought in line with v4 yet: it still has `proof`, `pilot` and the earlier wording. It does have the new `recon` slide and the sourced figure on `problem`. Bring it in line before republishing the Claude deck.

## What's here

| Path | What it is |
| --- | --- |
| `deck/deck.json` | Index: slide order, sections, fonts, title |
| `deck/deck.css` | Shared styles and design tokens as CSS variables. Every slide uses these classes |
| `deck/slides/<id>.html` | One slide each: exactly one `<section id="<id>">`, speaker notes in its last `<aside>` |
| `deck/preview.html` | Generated preview of all slides (read-only, regenerate if you change slides) |
| `design-system/tokens.json` | Design tokens: colours, type, spacing, radii, each with a usage note |
| `design-system/tokens.css` | The same tokens as CSS custom properties |
| `design-system/README.md` | Brand guide: voice, colour rules, type, pattern |
| `design-system/cover.html` | The design system's cover card |

## Slide order and timing (6:20 total with `ask`, `recon` and `twin`; trim 1:20 elsewhere to keep 5:00)

| # | id | Title | Time |
| --- | --- | --- | --- |
| 1 | `cover` | ULTRON | 0:10 |
| 2 | `problem` | Every ladder. Every round. With proof. | 0:30 |
| 3 | `what` | Walk. Find. Check. Report. (+ the Kontrollblatt's 7 parts, 23 points) | 0:35 |
| 4 | `video` | See it on site. (**video placeholder**) | 0:30 |
| 5 | `live` | Watch the round. (live demo) | 0:50 |
| 6 | `glance` | The site at a glance, and the paperwork done. | 0:40 |
| 7 | `act` | Act from the same screen. (live demo) | 0:40 |
| 8 | `ask` | Ask the site. Answers stay in-house. (Ask tab; local open-weight AI model: no API fees, data stays on the company network) | 0:30 |
| 9 | `recon` | One walk. The room in 3D. (20 s clip from a real B2 recording: the path walked and the room building up as a coloured 3D point cloud; leads into the twin) | 0:20 |
| 10 | `twin` | Built and tested on a digital twin. (30 s Isaac Sim clip: autonomous exploration, dashboard in sync) | 0:30 |
| 11 | `proof` | Where it stands today. | 0:25 |
| 12 | `pilot` | What we measure, and the ask. | 0:35 |
| 13 | `close` | Watch it live. Act on it. File it. | 0:05 |
| A1 | `appendix-chat` | Appendix: Ask a question. Get the robot’s proof. (how the Ask tab answers from the site’s memory) | Q&A only |
| A2 | `appendix-identity` | Appendix: One ladder, one record. (3D voxel fingerprint: no ladder counted twice, no two ladders counted as one; sim numbers vs ground truth) | Q&A only |

Revision 29 Nov (Claude Code): construction wording instead of technical terms. The architecture diagram, test count and loop-closure figure are gone; the slides now use the Kontrollblatt parts and points (`src/ultron/nesseler.py`), the Prüfplakette states, nesseler's BG BAU checklists and the dashboard's own button and status words (`src/ultron/dashboard/static/i18n.js`). New `video` slide: a 16:9 frame and a shot list to replace with the clip, or to play the clip from at that point.

## Rules the slide files must keep

These let the files go back into the Claude deck unchanged:

- Canvas is 1920×1080; margins are `padding:128px`, with `128px 128px 160px` when there is a footer. Nothing goes below y≈920 except the pinned footer row (`.foot`, `bottom:64px`).
- One `<section>` per file and nothing outside it: no `<html>`, `<head>`, `<style>`, `<link>` or `<script>`. Shared styles go in `deck/deck.css`, as classes, not `#id` rules.
- Text is at least 24px. Use only these elements: `h1`–`h3`, `p`, `ul`/`ol`/`li`, `b`, `i`, `span`, `div`, `img`, `table`, inline `svg` (under 52 KB), `<x-shape>`, `<x-icon>`.
- Images must be uploaded assets (`/_blob/<id>`), not local paths or `data:` URIs. To add one, send the image file back and Claude uploads it.
- Motion is CSS only (`.rise`, `.fadein`, `.d1`–`.d4` in `deck.css`). No scripts.
- Speaker notes: plain text in one `<aside>`, the section's last child.

## Design rules (short version: see `design-system/README.md`)

- Primary is a dull steel blue `#3e5c76` on warm concrete `#f2f0eb`; ink `#17191c` for text and the dark demo slides; `primary-light` `#a9bdd0` as the highlight on dark.
- **No yellow anywhere.** Status colours always come with their word: red *Do not use*, orange *Have it checked*, green *No damage seen*. Never "safe".
- The robot is the brighter blue `#6aa6e0`, never used for status.
- Type: Barlow Condensed (headlines), Barlow (text), IBM Plex Mono (numbers, IDs). Scale: 200 / 96 / 56 / 32 / 24 px.
- Square corners, no gradients, no shadows. One pattern: diagonal stripes, `primary-dark` on `primary`.

## Numbers used, and where they come from

From the team's architecture page ("Checked today, 29 Nov"):

- Simulation, demo dashboard: 2 patrols replayed; 6 ladder inspections, 3 flagged (1 on patrol 1, 2 on patrol 2); 92 checklist rows per patrol, 23 answerable by the robot; 718 tests passing.
- Real B2 hall recording (team's record, not re-run): 267 frames; 9 objects found, 6 inspected; hall map loop closed at 0.4 m; the relay never sends commands; no Nav2 goal has moved the robot.

From BG BAU (the `problem` slide; checked on 29 Nov 2026):

- About 7,000 work accidents with portable ladders a year in construction and construction-related services, about half of them falls; in 2023 about 400 were so serious that the people can no longer work as before and draw a pension. Press release, Berlin, 20 Feb 2025 ("Wir haben was gegen Leitern"); the 7,000 and the half also in BG BAU aktuell 1/2025, "Leiterunfälle": https://bgbauaktuell.bgbau.de/bg-bau-aktuell-12025/leiterunfaelle
- These are mostly falls and misuse, not damaged ladders. The slide and the note use the figure for how much harm ladders do, not as accidents ULTRON would prevent.

## Still open

- Appendix A1 and A2 are in the .pptx as full-slide images rendered from the HTML slides (not editable there): edit the HTML and re-render.

- `recon`: the clip is `demo_reconstruction.mp4` (16:9, 1280x720, 30 fps, 20 s), made by `python -m ultron.recon3d.splat_video` on branch `om/room-recon3d` from a real B2 recording (lidar odometry, depth-camera surface, computed after the walk, no loop closure). It is embedded on slide 8 of the .pptx (click to play), re-encoded from 70 MB to 21 MB; the Claude deck shows a frame for it. Which recording it was made from is not noted here: add it before quoting a path length or room size. The slide does not claim the digital twin was built from this scan.

- `twin`: the clip is `ultron_isaac_explore_30s.mp4` (16:9, 1920x1080, 30 fps, simulation). It is embedded on slide 9 of the .pptx (click to play); the Claude deck shows a frame for it, since slides there cannot hold a video.

- `video`: the clip itself (about 30 s: robot walks the round, photographs a ladder, ladder turns red, "I took it away"). Slides can't hold a video element; drop it into the exported .pptx or play it separately.

- `pilot`: pilot length `[N] weeks`.
- `cover`: confirm the team names (Vivek, Aravind, Kaan, Sahil, Om).
- The escalation after 5 minutes was removed from slide 6 at the team's request. `PITCH.md` and its claims ledger still mention it.
- The design system is a small first version built from the pitch, not from `dashboard/static/app.css`. Syncing it to the real dashboard CSS is a good next step.

## Numbers worth pulling from the repo

These would make the `proof` and `pilot` slides stronger. Each should come from a run or the dashboard's API, not from logs or estimates:

1. Round time and ladders checked for a sim patrol, giving seconds per ladder, the first pilot KPI.
2. Evidence coverage on a patrol: the share of checklist points that have a photo.
3. Latency from detection to the ladder showing on the dashboard, which proves "while the robot is still walking".
4. Detection quality from `src/ultron/detection_world/` (box-level precision and recall), with what it was measured on.
5. Answer counts for one patrol's 92 rows: how many ja / nein / offen / nicht gefunden / kein Detektor / person.
6. Time from a "Do not use" alert to "I took it away" in the demo, if it is recorded.

## Getting changes back into the Claude deck

Send the changed files from `deck/` (and `design-system/` if you change tokens) back to the Claude chat. Claude republishes them to the same deck and design system, so the links stay the same.
