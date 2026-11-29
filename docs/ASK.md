# Ask tab: questions to the site's memory

The dashboard's fourth tab (DE *Fragen*, EN *Ask*) answers questions such as "Is the site safe
against fire?" or "Are there safety measures for worker injuries?" from what the patrols stored.
Each answer shows the robot's own photos, puts the objects it is about on the site plan, says when
each was first and last seen, and what is still open. It never calls the site safe: it says what
the robot found, and a qualified person decides.

## How it answers

```
question ──▶ kinds (keywords; the model only if none match) ──▶ retrieval over the object map
         ──▶ facts + best keyframes ──▶ answer (vision model, or a template without one)
```

| Step | Where | What |
|------|-------|------|
| Patrol record | `pipeline/history.py` | One line per patrol in `history.jsonl` next to `objects.json`: every object with what this patrol made of it (`new`, `seen`, `moved`, `back`, `not_seen`), the keyframes it added, the checklist it read, and the robot's path (what was covered) |
| Question to kinds | `recall.plan` | fire: extinguisher, hose cabinet/hydrant, alarm; injuries: first-aid kit (ladders as context); ladder; a kind named directly; "what changed" |
| Retrieval | `recall.facts` | Objects of those kinds with position, first/last patrol, state in the latest patrol, moves, checklist rows; kinds not found with how many patrols, frames and metres looked |
| Answer | `recall.ask` | The evidence points are always the template's checked lines (object, place, first and last patrol with time, latest state, open checklist rows; absent kinds with patrols, frames and metres looked). The vision model only rewrites the summary from those lines and up to 6 photos; a summary naming an object it was not given or calling the site safe is dropped for the template's. "Covered / partly / not covered" is counted, never the model's word |
| Running patrol | `history-live.json` | Rewritten every 5 s and on each object event while a patrol runs, read as the latest patrol: a question asked mid-patrol already sees what it found |

This is the part of STaR that fits: objects anchored in the map, each with its keyframes and its
patrol timeline, retrieved by kind, time and place. There is no embedding search: five kinds and
a few patrols are filtered exactly.

## Run it

The dashboard reads the pipeline's folders from disk on every question:

```bash
python -m ultron.dashboard --memory runs/pipeline --memory runs/sites      # default: --memory runs
python -m ultron.dashboard --ask-model none                                # template answers only, no network
```

`--memory` is any folder holding the pipeline's `objects.json` (its `--data`, or `--sites` when
patrols share a map with `--map-id`), searched four levels deep. The robot container passes
`$RUNS/data` and `$MODELS/runs/sites` (`scripts/robot/launch.sh`). The answer model is the
pipeline's (config/vlm.env, `OPENAI_API_KEY`, or `OPENAI_BASE_URL` for a local Ollama).

API: `POST /api/ask {"question", "lang"?, "site"?}`, `GET /api/memory`,
`GET /api/memory/{map}/keyframes/{id}.jpg`, `GET /api/memory/{map}/evidence/{object}/{file}`.

Questions can be linked: `/?tab=ask&q=Is%20the%20site%20safe%20against%20fire%3F` asks on opening.

## Demo runbook (robot container)

The container's dashboard reads the pipeline's `--data` (`$RUNS/data`) and `$MODELS/runs/sites`.
The pipeline keeps one `MISSION` for the container's lifetime, and a restart with the same mission
adds to the same history line. For a before/after story, give each patrol its own mission:

```bash
export ULTRON_RUNS_DIR=$HOME/demo-runs-$(date +%m%d)   # a fresh folder: runs/ keeps every earlier test's objects
mkdir -p $ULTRON_RUNS_DIR
MISSION=DEMO-1 scripts/robot.sh up map     # patrol 1: the site as set up
scripts/robot.sh down                      # (TERM: the live record becomes DEMO-1's line at the next start)
# bring the hydrant and the first-aid box into the demo area
MISSION=DEMO-2 scripts/robot.sh up map     # patrol 2
```

`ULTRON_RUNS_DIR` is the host folder mounted as the container's runs/ (docker/robot/compose.yaml);
it survives `down`/`up`. Left at its default, the Ask tab also answers from objects of earlier test
runs in other map frames (they show as "not seen in the latest patrol", with pins).

Then, on the dashboard's *Fragen / Ask* tab: "Ist die Baustelle gegen Feuer gesichert?" and "Gibt es
Vorkehrungen für Verletzungen von Arbeitern?" (also chips under the box, and links such as
`/?tab=ask&q=...`). Questions work during a patrol too: the running one is read from
`history-live.json`. Objects of both patrols line up only if their poses are in one map frame
(the same SLAM session or a saved map); without that, patrol 2 makes new ids for the same things.
The Ask tab needs the pipeline's folders on the dashboard's disk, as in the container. In the
two-machine setup of the README (dashboard on the robot, pipeline on a GPU box) it has no memory
to read.

With a hosted model (gpt-6.1-terra in config/vlm.env) the dashboard needs `OPENAI_API_KEY` in its
environment too; without a model, or when it takes over 15 s, the template answers.

## Measured on the real hall recording

Two patrols of `rosbag2_2026_11_28-00_48_42` on one stored map (`--site hall --map-id hall-v1`,
`patrol --navigator passive`, YOLOE 11l, Qwen3-VL 8B on the lab server; script
`~/ultron-work/chat/hall.sh`). HALL-1 has the hose cabinet hidden (its YOLOE threshold forced to
0.99, sweep off), HALL-2 runs normally: the cabinet "appears" in HALL-2, as when one is brought in.

| | HALL-1 | HALL-2 |
|---|---|---|
| history line | FEX-001, LAD-001, LAD-002, ALM-001: `new` | the four `seen`; HYD-001 `new` (2 keyframes, checklist OFFEN) |
| run time, peak memory | 132 s, 2.4 GB | 112 s, 2.5 GB |

Questions after HALL-2 (dashboard `/api/ask`, answer by Qwen3-VL 8B, 0.7 to 1.4 s each):

| Question | Coverage | What the answer says |
|---|---|---|
| Is the site safe against fire? | covered | FEX-001 (sticker unreadable, BS-2 open), ALM-001 in order, HYD-001 new in HALL-2 with its open row; first/last patrol and time for each; 3 photo cards and pins |
| Are there safety measures for worker injuries? | not covered | no first-aid kit seen in 2 patrols (532 frames, 28.3 m walked); LAD-001/002 as fall-risk context with photos |
| What changed since the last patrol? | (none) | "HALL-2 found 1 change(s)": HYD-001 new at (-5.8, -2.6) m. Written by the template: the model, asked, added a door "left open" and other things not in the facts |
| Ist die Baustelle gegen Feuer gesichert? / Gibt es Vorkehrungen für Verletzungen von Arbeitern? | as above | the same facts in German |

`online`, as the robot container runs it (`--navigator passive`, no map id, one `--data`, mission
ONLINE-1, dashboard reading that folder; `~/ultron-work/chat/online.sh`), with the fire question
asked every 15 s during the run: at 19 s the answer already listed ONLINE-1 (105 frames) with
FEX-001, ALM-001 and HYD-001; from 41 s on it was "open" (checklists read); one of six answers came
from the template (the model was busy with the pipeline's own reads, over 15 s). After the run the
live file was gone and `history.jsonl` held ONLINE-1 (266 frames, 14.1 m). The hose cabinet's open
row there had no remark, and its text (a requirement worded as a statement) made the model call
the cabinet "in order": open rows are now quoted as "not confirmed", and a summary sentence that
calls an object with an open row in order is dropped. Three repeats afterwards: all correct.

The runbook's two missions in one folder, no map id (`~/ultron-work/chat/online2.sh`): ONLINE-2 on a
copy of ONLINE-1's `--data`. Every object came back under its ONLINE-1 id (no duplicates), history
has two lines (ONLINE-1 all `new`, ONLINE-2 all `seen`), "what changed" says nothing changed, and
the fire and injury answers name both patrols. One summary said "all other equipment appears in
order" with the cabinet's row open: a sweeping "all ... in order" now counts as praising an open
object too.

HALL-3, a third patrol on the same map with the hose cabinet hidden again (anchored, 0.08 m):
HYD-001 is recorded `not_seen` (the pipeline does not judge it gone: it was found in one patrol only,
so no side of it is reliable yet). Fire question: "open" (amber), HYD-001 "first seen in HALL-2 (not
seen in the latest patrol)", plus "unconfirmed fire alarm candidate at (-4.0, -3.8) m (seen 2x)".
Change question: "HALL-3 found 1 change(s)": HYD-001 not seen.

Photos or not (the three topic questions above, twice each, Qwen3-VL 8B): with the photos 1 of
6 summaries said something false (German: FEX-001 "works per the inspection report", its row is
open); without them 3 to 4 of 6 did (FEX-001 "in order", "fall risks are not mitigated",
"everything needed is present"). The photos stay.

With all checks in place (after merging main, 2f65c07): the three topic questions six times each
on HALL-1/2: 12 of 18 summaries by the model, read and correct; 6 dropped, each for calling FEX-001
"in order" or "working" while its sticker row is open, and the template answered those. The
reason and the dropped text are in the answer's `model_error`.

Before the summary was restricted to the checked lines, Qwen3-VL 8B given the raw facts called
HYD-001 "not found", invented a checklist row and mentioned an unconfirmed second alarm (2
sightings): that design was dropped. With the restriction it still embellishes now and then
("functional" for an alarm whose sheet says in order); the points under it are exact.

Not measured: a real first-aid kit (no recording of one exists; detection of the kind is only
shown in simulation), a hydrant carried into a room (the catalog describes a red wall cabinet with
a hose; the vision check may reject a free-standing hydrant), and answers by gpt-6.1-terra (no key
on this machine). The hose cabinet's checklist is the extinguisher sheet's BS rows, so its open row
talks about extinguisher stickers: that is the pipeline's checklist mapping, not the Ask tab.
