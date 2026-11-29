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
| Answer | `recall.ask` | The vision model writes 2 to 5 sentences and evidence points from the facts and up to 6 photos. Ids it was not given are dropped; "covered / partly / not covered" is counted, not taken from the model. Without a model, or when it fails, a template writes the same facts |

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

## Measured

See "Real hall recording" below; numbers are from runs on `rosbag2_2026_11_28-00_48_42`.
