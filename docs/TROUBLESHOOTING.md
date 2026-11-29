# Troubleshooting and FAQ

Rendering and display problems are in [Display troubleshooting](DISPLAY_TROUBLESHOOTING.md).

## `ModuleNotFoundError: rclpy` when starting a ROS script

Do not prefix it with `PYTHONPATH=src`: that replaces the `PYTHONPATH` ROS sets. Run
`pip install -e .` once; the ROS scripts find `src/` on their own. If you must set it by hand,
append: `export PYTHONPATH="$PWD/src${PYTHONPATH:+:$PYTHONPATH}"`.

## The dashboard answers 403 to a goal

Goals are off by default. Start the dashboard with `--goals`, and only against an
independently verified simulation; see [Dashboard nav goals](DASHBOARD_NAV_GOAL.md).

## A goal is refused with 409

| Detail | Meaning |
|---|---|
| `exploring` / `pausing` | The frontier explorer drives Nav2; ask for a pause first |
| `operator goal underway` | An operator goal wins over the pipeline's; the pipeline waits |

See [Exploration contract](EXPLORATION_CONTRACT.md). A goal fails with `navigation not available`
when no Nav2 server answers within a few seconds, instead of hanging.

## Exploration fails or Nav2 is down

Send a goal by hand from the Robot tab, or drive by teleop: the pipeline still maps and reads
whatever the camera sees. Of the navigators, only `passive` (no driving) has been exercised so far.

## No internet for the vision model

Point the pipeline at a local Ollama:
`--base-url http://localhost:11434/v1 --model qwen3-vl:8b-instruct --triage-model qwen3-vl:8b-instruct`.
See [Online patrol](ONLINE.md).

## Reaching the dashboard from a laptop

`ssh -L 8011:localhost:8000 USER@ROBOT`, then open `http://localhost:8011`. `--lan` exposes an
unauthenticated dashboard on all interfaces; do not use it on a shared network.

## Why are most ladder rows "close-up needed"?

A row is filled only when the cited photo shows enough detail. A model cannot report "no cracks"
from across the room. Close-ups of labels and stickers have not yet been shown on the real robot.

## FAQ

**Is a result a safety certificate?** No. It is a proposal for a qualified inspector to countersign.

**Are the simulation results real perception?** No. Simulated detections are oracles and base
motion is kinematic. See [Simulation](SIMULATION.md).

**Can I run this on the real B2?** Only following [Simulation to hardware](SIM_TO_HARDWARE.md):
documented simulation acceptance, verified RC priority, independent watchdog, a working E-stop and
a responsible operator. Optional intelligence has no motion authority.

**The map on the dashboard updates slowly.** Three rate limits apply in a row; see [Map rate](DASHBOARD_MAP_RATE.md).
