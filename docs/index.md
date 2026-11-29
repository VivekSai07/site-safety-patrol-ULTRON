# ULTRON · Site Safety Patrol — Documentation

ULTRON is an autonomous site-safety patrol for the Unitree B2: it explores a construction site, finds
ladders, inspection labels (Prüfplaketten), checklists and safety equipment, reads them with a vision
model, and keeps a persistent evidence memory that the dashboard and the *Ask* tab query.

Start with the [project README](https://github.com/VivekSai07/site-safety-patrol-ULTRON#readme) for the quick launch.

## How it fits together

```mermaid
flowchart LR
  subgraph Robot["Unitree B2 (ROS 2)"]
    CAM[camera · depth · lidar · pose]
    NAV[SLAM + Nav2<br/>behind motion gate]
    RELAY[scripts/ros_relay.py<br/>subscribe-only]
    CAM --> RELAY
  end
  subgraph GPU["Pipeline machine · ultron.pipeline"]
    S[1 Survey<br/>detector + depth + tracking] --> C[2 Check<br/>vision-language model]
    C --> I[3 Inspect<br/>view planning + form reading]
    I --> R[4 Report]
    MEM[(Spatial memory<br/>per-site object map)]
    S <--> MEM
    I <--> MEM
  end
  subgraph DASH["ultron.dashboard"]
    UI[Live map · checklists · PDF export · Ask tab]
  end
  RELAY -- TCP frames --> S
  R -- HTTP records + evidence --> UI
  I -- missing views --> UI
  UI -- goals · no-cross lines --> NAV
```

1. **Survey**: an open-vocabulary detector finds objects; depth and pose place them in the map.
2. **Check**: a vision-language model confirms, corrects or rejects each detection.
3. **Inspect**: the pipeline plans the views each form still lacks and reads the form.
4. **Report**: records and evidence photos go to the dashboard, which exports the original form as PDF.

!!! warning "Not a certificate"
    A form row is filled only when a cited photo shows it. Function checks stay with a person, and every
    result is a proposal for a qualified inspector to countersign.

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

## B2 ROS 2 stack (`ros2_ws/`)

[Overview](b2_ros_stack/README.md) · [Plan](b2_ros_stack/PLAN.md) · [Sim test guide](b2_ros_stack/SIM_TEST_GUIDE.md) ·
[Visualisation](b2_ros_stack/VIZ_GUIDE.md) · [Validation](b2_ros_stack/VALIDATION.md) ·
[Replay acceptance](b2_ros_stack/REPLAY_ACCEPTANCE.md) · [Bag facts](b2_ros_stack/BAG_FACTS.md) ·
[Real bag facts](b2_ros_stack/REAL_BAG_FACTS.md) · [Calibration](b2_ros_stack/CALIBRATION_CANDIDATES.md) ·
[Integration adapters](b2_ros_stack/INTEGRATION_ADAPTERS.md)

## Design specs and plans

Specs: [Autonomous patrol (live)](superpowers/specs/2026-11-28-autonomous-patrol-live-design.md) ·
[Model safety perception](superpowers/specs/2026-11-28-model-safety-perception-design.md) ·
[Site safety checklists](superpowers/specs/2026-11-28-site-safety-checklists-design.md).
Implementation plans live in [superpowers/plans/](https://github.com/VivekSai07/site-safety-patrol-ULTRON/tree/main/docs/superpowers/plans).

## Project and pitch

[Pitch](PITCH.md) · [Jury strategy](JURY_STRATEGY.md) · [48h build plan](BUILD_PLAN_48H.md) ·
[Weekend plan](WEEKEND_PLAN.md) · [Source review](SOURCE_REVIEW.md) · [Event handoff](EVENT_HANDOFF.md) ·
[Organizer alignment](ORGANIZER_ALIGNMENT.md) · [Reconciliation pass 7](RECONCILIATION_PASS7.md) ·
[Dashboard team TODO](DASHBOARD_TEAM_TODO.md) · [Dashboard import](DASHBOARD_IMPORT.md) ·
[Map refresh rate](DASHBOARD_MAP_RATE.md) · [Nav goals](DASHBOARD_NAV_GOAL.md) · [Real-data shots](REAL_DATA_SHOTS.md)

## Code quality

Code is formatted and linted with [ruff](https://docs.astral.sh/ruff/) (config in `pyproject.toml`);
CI runs `ruff check`, `ruff format --check` and the unit tests on every push. See
[CONTRIBUTING](https://github.com/VivekSai07/site-safety-patrol-ULTRON/blob/main/CONTRIBUTING.md).
