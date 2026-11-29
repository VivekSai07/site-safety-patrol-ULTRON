# ULTRON · Site Safety Patrol — Documentation

ULTRON is an autonomous site-safety patrol for the Unitree B2: it explores a construction site, finds
ladders, inspection labels (Prüfplaketten), checklists and safety equipment, reads them with a vision
model, and keeps a persistent evidence memory that the dashboard and the *Ask* tab query.

Start with the [project README](https://github.com/VivekSai07/site-safety-patrol-ULTRON#readme) for the quick launch.

## Run it

| Guide | What it covers |
|---|---|
| [Robot container](ROBOT_CONTAINER.md) | Everything on the B2 with one command (`scripts/robot.sh`) |
| [Online patrol](ONLINE.md) | `python -m ultron.pipeline online` end to end |
| [Pipeline](PIPELINE.md) | Offline/online site patrol pipeline |
| [Dashboard](DASHBOARD.md) | Live dashboard, map, goals, reports |
| [Ask tab](ASK.md) | Questions to the site's memory |
| [Record on the B2](RECORD_ON_B2.md) · [Recording](RECORDING.md) | Capturing bags on the real robot |
| [Display troubleshooting](DISPLAY_TROUBLESHOOTING.md) | Rendering, GPU and resource issues |

## Architecture

| Doc | What it covers |
|---|---|
| [Design](DESIGN.md) | Simulation architecture |
| [Integration](INTEGRATION.md) | B2, DimOS and visualization integration |
| [Exploration contract](EXPLORATION_CONTRACT.md) | Who drives, goals and no-cross lines |
| [Object map 3D](OBJECT_MAP_3D.md) · [Depth points](DEPTH_POINTS.md) | Object identity and localisation |
| [Autonomous supervisor](AUTONOMOUS_SUPERVISOR.md) | Inspection supervisor |
| [B2 ROS stack](B2_STACK_HANDOFF.md) | `ros2_ws/`: odometry, SLAM, Nav2, bag replay |

## Perception and reading

[Label reader](LABEL_READER.md) · [Protocol / checklist reader](PROTOCOL.md) · [Site safety sweep](SITE_SAFETY.md) ·
[API prompt packs](API_PROMPTS.md) · [Inspection pack design](INSPECTION_PACK_DESIGN.md) ·
[Prompt v2 evaluation](PROMPT_V2_EVALUATION.md) · [Detection evaluation](DETECTION_EVALUATION.md) ·
[Label baseline](DETECTION_LABEL_BASELINE.md) · [Label-first baseline](LABEL_FIRST_BASELINE.md) ·
[Label-first usage](LABEL_FIRST_USAGE.md) · [Detection world](DETECTION_WORLD_USAGE.md) ·
[Detection world sources](DETECTION_WORLD_SOURCES.md) · [Data collection](DATA_COLLECTION.md)

## Safety and hardware

[Simulation to hardware policy](SIM_TO_HARDWARE.md) · [Hardware readiness](HARDWARE_READINESS.md) ·
[First motion checklist](FIRST_MOTION.md) · [Perception to motion](PERCEPTION_MOTION.md) ·
[Organizer B2 sim](ORGANIZER_B2_SIM.md) · [Validation](VALIDATION.md) · [Runtime v0.4](RUNTIME_V04.md)

## Autonomy workstream

[Handoff](SAHIL_HANDOFF.md) · [SLAM plan](SAHIL_SLAM_PLAN.md) · [Nav plan](SAHIL_NAV_PLAN.md) ·
[Validation](SAHIL_VALIDATION.md) · [Isaac Sim feasibility](ISAAC_SIM_FEASIBILITY.md)

## Project and pitch

[Pitch](PITCH.md) · [Jury strategy](JURY_STRATEGY.md) · [48h build plan](BUILD_PLAN_48H.md) ·
[Weekend plan](WEEKEND_PLAN.md) · [Source review](SOURCE_REVIEW.md) · [Event handoff](EVENT_HANDOFF.md) ·
[Organizer alignment](ORGANIZER_ALIGNMENT.md) · [Reconciliation pass 7](RECONCILIATION_PASS7.md) ·
[Dashboard team TODO](DASHBOARD_TEAM_TODO.md) · [Dashboard import](DASHBOARD_IMPORT.md) ·
[Map refresh rate](dashboard_map_rate.md) · [Nav goals](dashboard_nav_goal.md) · [Real-data shots](REAL_DATA_SHOTS.md)

## Code quality

Code is formatted and linted with [ruff](https://docs.astral.sh/ruff/) (config in `pyproject.toml`);
CI runs `ruff check`, `ruff format --check` and the unit tests on every push. See
[CONTRIBUTING](https://github.com/VivekSai07/site-safety-patrol-ULTRON/blob/main/CONTRIBUTING.md).
