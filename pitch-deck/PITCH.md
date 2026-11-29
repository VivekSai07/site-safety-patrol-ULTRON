# ULTRON Dashboard: the 5-minute pitch

> The current deck source is `ultron-pitch-handoff/deck/` (10 slides, with a video slot), published to the Claude Slides deck. This file is the first story draft and its claims ledger.

**Audience:** nesseler site and safety management, and the challenge jury. They don't need the technology explained. They want to know what changes on site on Monday morning.

**One line:** A robot dog walks the site, checks every ladder and the fire and first-aid equipment against nesseler's own forms, and the site manager watches it live, acts from the same screen, and gets the paperwork at the end.

**Length:** 6 slides, 5 minutes. Timings are in brackets; 🎥 marks a live demo moment.

---

## 1. The problem (0:40)

**Every ladder. Every round. With proof.**

- Today, ladder and safety-equipment checks are done by hand, on paper, at fixed intervals.
- Damage between two checks goes unnoticed. The proof is a ticked box, not a photo.
- Findings reach the site manager late.

*Visual:* paper Kontrollblatt next to a cracked rung.
> Placeholder: one ladder-accident figure for German construction (e.g. BG BAU). **Source needed.**

## 2. What ULTRON does (0:40)

Walk → Find → Check → Report.

- The robot dog patrols the site and builds the site plan as it goes.
- It finds every ladder, plus fire and first-aid equipment.
- It fills in **nesseler's own forms**, with a photo for each point.
- Results show up on the dashboard **while the robot is still walking**.

*Visual:* four icons, then the dashboard.

## 3. 🎥 Live: watch the round (1:00)

- **The site plan builds live**, and the robot moves on it.
- **What the robot sees:** a live camera view and a distance view.
- **Ladders pop onto the plan** as they're found and turn 🔴 *Do not use* · 🟡 *Have it checked* · 🟢 *No damage seen*.
- Plain German by default, English with one tap, and it works on a phone.

> Demo: the robot walks, the plan grows, a ladder turns red.

## 4. The site at a glance, and the paperwork done (1:00)

**Every round:** ladders checked and how many of each colour, how long the round took, inspection stickers (valid / run out / missing), and fire and first-aid checklists answered *yes / no / open*, including what **wasn't seen**.
**Every ladder over time:** its result in every round, and the **full inspection sheet** (every point of the form, five rounds side by side).
**Paperwork:** one PDF per ladder in **nesseler's Kontrollblatt**, plus spreadsheet downloads per round.

*Visual:* round summary + full inspection sheet + the PDF.

## 5. 🎥 Act from the same screen (0:50)

- **"I took it away":** confirm a *Do not use* ladder is gone. The alert closes and the time is recorded.
- **Phone alerts** with an Acknowledge button. If nobody responds in **5 minutes**, it escalates.
- **Direct the robot:** *Send it somewhere*, *Block an area* (a line it must not cross), *Let it look around*.

> Demo: tap a red ladder → "I took it away" → draw a no-go line across a door.

## 6. Pilot: what we measure, and the ask (0:50)

| KPI | Measured by the dashboard |

|---|---|

| Inspection time per ladder vs. manual | Round time ÷ ladders checked |
| **"Do not use" → taken away** | Alert time → "I took it away" time |
| Evidence coverage | Checklist points backed by a photo |
| Human workload | Ladders still needing *Have it checked* |

- **Honest status:** tested end to end in simulation and on recordings from a real B2. A supervised site pilot is next. The robot only looks; a qualified person still releases every ladder.
- **The ask:** one site for [N] weeks, a site manager as pilot user, and today's manual baseline.

**Close:** *Watch it live. Act on it. File it.*

---

## Claims ledger: where each claim comes from

| Claim | Source in repo | Status |

|---|---|---|

| Fills nesseler's ladder Kontrollblatt and fire/first-aid rows, photo per point | README.md, `src/ultron/nesseler.py` | In code |
| Results appear while the robot is still walking | README.md | In code; shown in sim |
| Live site plan from SLAM, robot position, camera + distance view | Redesign commit `97afac0`, `scripts/dashboard_bridge.py` | In code; live map not yet run on this laptop |
| Status words, German/English, phone layout | `static/i18n.js`, `static/app.css` | In code |
| Sticker status, checklists yes/no/open, not seen | `static/app.js` | In code |
| Full inspection sheet, 5 rounds per sheet; PDF in nesseler's form | `static/app.js` `renderSheet`, `protocol_pdf.py` | In code (commit `53e5a48`) |
| "I took it away" with timestamp | `/api/alerts/{id}/ack`, `notify.py` | In code |
| Phone push with Acknowledge, escalation after 5 min | `notify.py` (`escalate_after_s: 300`) | In code; ntfy server must be configured |
| Send robot / block area / explore | Robot tab, `docs/dashboard_nav_goal.md` | In code; goals only with `--goals` |
| Tested on recordings from a real B2 | `docs/OBJECT_MAP_3D.md` (hall replays) | Reported in docs; not re-run here |
| Robot never marks a ladder safe | `docs/DASHBOARD.md`, dashboard footer | Policy, shown in UI |
| Email reports when the robot is home | `docs/DASHBOARD.md` | **Planned only, so left out** |
| Ladder accident statistic | none | **Source needed** |
