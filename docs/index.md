# ULTRON · Site Safety Patrol

<div class="hero" markdown>

**ULTRON is a site-safety patrol prototype for a Unitree B2: it detects ladders and safety equipment, uses a vision model to help read inspection forms, and reports photo evidence on a dashboard.**

![Simulated ULTRON B2 patrolling a construction yard](images/ultron-patrol.gif)

*The preview is the MuJoCo simulation: detections are oracles and base motion is kinematic, not walking.*

</div>

!!! warning "Not a safe-to-use certificate"
    A form row is filled only when a cited photo shows it. Function checks stay with a person, and every
    result is a proposal for a qualified inspector to countersign. Nothing here is hardware-ready.

## How it works

```mermaid
flowchart LR
  A[Robot camera, depth, pose] --> S[1 Survey]
  S --> C[2 Check]
  C --> I[3 Inspect]
  I --> R[4 Report]
  S <--> M[(Spatial memory)]
  I <--> M
  R --> D[Dashboard + PDF]
  D -- goals, no-cross lines --> N[Nav2 behind motion gate]
```

<div class="grid cards" markdown>

-   ![Top-down view of the simulated construction yard with scripted ladders and obstacles](images/sim-yard-overview.png)

    **1 · Survey and detect.** An open-vocabulary detector (YOLOE) finds ladders and safety equipment;
    depth and pose place each one in the site map.
    *Simulation: scripted yard, oracle detections.*

-   ![Simulated safety sweep in which a first-aid sign is marked model-confirmed](images/ultron-safety-sweep-model.gif)

    **2 · Vision-model check.** A vision-language model confirms, corrects or rejects each detection.
    *Simulation: model-backed confirmation on a synthetic scene; targets and routing still come from the simulator.*

-   ![Simulated close-up of a ladder carrying a synthetic barcode label](images/sim-wall-leaning-label-close.png)

    **3 · Filled Kontrollblatt.** The pipeline plans the views a form still lacks, reads labels and fills
    nesseler's 23-row *Kontrollblatt* only where a cited photo shows the row.
    *Simulation: synthetic label; no real sticker has been read yet.*

-   ![Close-up of a damaged A-frame ladder from the simulation](images/sim-damaged-aframe-close.png)

    **4 · Dashboard.** Records and evidence photos go to the live [dashboard](DASHBOARD.md), which exports
    the original form as PDF for an inspector to countersign.
    *Simulation: the evidence photo shown is a scripted fault.*

</div>

All images on this page are from the simulation (scripted scenes, oracle detections, kinematic base
motion). The real-robot results are in the table below.

## Results

What has been shown, and on what:

| Part | Shown on | Result |
|---|---|---|
| Survey | 36 s recording of the real B2 in the hackathon hall | 5 objects, each real and correctly typed: two ladders, fire extinguisher, hose cabinet, alarm box |
| Object check | same recording, Qwen3-VL 8B | ladders, extinguisher and hose cabinet confirmed in every run |
| Ladder form | same recording | shape rows filled with photo and box (22 % and 31 % of visual rows); the rest reported as "close-up needed" |
| Whole chain, live | the recording replayed as ROS topics through the relay | mission, live view, both ladders and all events on the dashboard |
| SLAM, localisation, Nav2 behind a motion gate | simulation only | see the [validation record](SAHIL_VALIDATION.md) |
| Patrol, coverage planner, safety sweep, 360° capture | MuJoCo simulation with ground-truth detections | see [Simulation](SIMULATION.md) |

!!! info "Not yet shown"
    The relay on the robot itself, a pose from running localisation, the robot driving to a requested
    view, and any close-up (about 0.4 m) of a label or inspection sticker. Until a close-up exists, no
    sticker date and no fine row (cracks, wear, burrs) has been read for real. Thresholds are fitted
    to one recording. Details: [Pipeline](PIPELINE.md).

## Gallery

<div class="grid cards" markdown>

-   ![Fallen ladder in the simulated yard](images/sim-fallen-ladder-close.png)

    Fallen ladder (simulation, scripted scenario).

-   ![A-frame ladder blocked by an obstacle in the simulation](images/sim-blocked-aframe-close.png)

    Blocked A-frame (simulation, scripted scenario).

-   ![Simulated workers next to ladders, one without helmet or vest](images/safety-ppe-violation.jpg)

    PPE violation flagged by the safety sweep (simulation, primitive figures).

-   ![Simulated safety sweep over fire, first-aid and escape-route signs](images/ultron-safety-sweep.gif)

    Site safety sweep (simulation, oracle targets). [Details](SITE_SAFETY.md).

-   ![Open A-frame ladder close-up from the simulation](images/sim-open-aframe-close.png)

    Open A-frame close-up (simulation).

-   ![Isaac Sim scene with a primitive room and A-frame ladder](images/isaac/isaac_scene.png)

    Isaac Sim feasibility scene, box as robot stand-in ([notes](ISAAC_SIM_FEASIBILITY.md)).

</div>

## Demo video & slides

!!! note "Coming soon"
    The demo video and the slides will be linked here after the final presentation.

<!-- TODO(om): paste YouTube embed iframe here -->
<!-- TODO(om): slides URL -->

## Start here

<div class="grid cards" markdown>

-   :material-play-circle: **[Run the demo](ONLINE.md)**

    Replay a bag or patrol live, step by step.

-   :material-sitemap: **[Architecture](ARCHITECTURE.md)**

    Pipeline stages, dashboard to Nav2 goal sequence, spatial memory.

-   :material-shield-check: **[Safety policy](SIM_TO_HARDWARE.md)**

    Simulation first; hardware is separately gated.

-   :material-account-group: **[Team](https://github.com/VivekSai07/site-safety-patrol-ULTRON/blob/clean_code/README.md#team)**

    Kaan, Aravind, Sahil, Vivek and Om, and who owns what.

-   :material-book-alphabet: **[Glossary](GLOSSARY.md)** · **[Troubleshooting](TROUBLESHOOTING.md)**

</div>

## Documentation map

### Run it

| Guide | What it covers |
|---|---|
| [Robot container](ROBOT_CONTAINER.md) | Everything on the B2 with one command (`scripts/robot.sh`) |
| [Online patrol](ONLINE.md) | `python -m ultron.pipeline online` end to end |
| [Pipeline](PIPELINE.md) | Offline/online site patrol pipeline |
| [Dashboard](DASHBOARD.md) | Live dashboard, map, goals, reports |
| [Ask tab](ASK.md) | Questions to the site's memory |
| [Record on the B2](RECORD_ON_B2.md) · [Recording](RECORDING.md) | Capturing bags on the real robot |
| [Display troubleshooting](DISPLAY_TROUBLESHOOTING.md) | Rendering, GPU and resource issues |

### Architecture

| Doc | What it covers |
|---|---|
| [Design](DESIGN.md) | Simulation architecture |
| [Integration](INTEGRATION.md) | B2, DimOS and visualization integration |
| [Exploration contract](EXPLORATION_CONTRACT.md) | Who drives, goals and no-cross lines |
| [Object map 3D](OBJECT_MAP_3D.md) · [Depth points](DEPTH_POINTS.md) | Object identity and localisation |
| [Autonomous supervisor](AUTONOMOUS_SUPERVISOR.md) | Inspection supervisor |
| [B2 ROS stack](B2_STACK_HANDOFF.md) | `ros2_ws/`: odometry, SLAM, Nav2, bag replay |

### Perception and reading

[Label reader](LABEL_READER.md) · [Protocol / checklist reader](PROTOCOL.md) · [Site safety sweep](SITE_SAFETY.md) ·
[API prompt packs](API_PROMPTS.md) · [Inspection pack design](INSPECTION_PACK_DESIGN.md) ·
[Prompt v2 evaluation](PROMPT_V2_EVALUATION.md) · [Detection evaluation](DETECTION_EVALUATION.md) ·
[Label baseline](DETECTION_LABEL_BASELINE.md) · [Label-first baseline](LABEL_FIRST_BASELINE.md) ·
[Label-first usage](LABEL_FIRST_USAGE.md) · [Detection world](DETECTION_WORLD_USAGE.md) ·
[Detection world sources](DETECTION_WORLD_SOURCES.md) · [Data collection](DATA_COLLECTION.md)

### Safety and hardware

[Simulation to hardware policy](SIM_TO_HARDWARE.md) · [Hardware readiness](HARDWARE_READINESS.md) ·
[First motion checklist](FIRST_MOTION.md) · [Perception to motion](PERCEPTION_MOTION.md) ·
[Organizer B2 sim](ORGANIZER_B2_SIM.md) · [Validation](VALIDATION.md) · [Runtime v0.4](RUNTIME_V04.md)

### Autonomy workstream

[Handoff](SAHIL_HANDOFF.md) · [SLAM plan](SAHIL_SLAM_PLAN.md) · [Nav plan](SAHIL_NAV_PLAN.md) ·
[Validation](SAHIL_VALIDATION.md) · [Isaac Sim feasibility](ISAAC_SIM_FEASIBILITY.md)

### B2 ROS 2 stack (`ros2_ws/`)

[Overview](b2_ros_stack/README.md) · [Plan](b2_ros_stack/PLAN.md) · [Sim test guide](b2_ros_stack/SIM_TEST_GUIDE.md) ·
[Visualisation](b2_ros_stack/VIZ_GUIDE.md) · [Validation](b2_ros_stack/VALIDATION.md) ·
[Replay acceptance](b2_ros_stack/REPLAY_ACCEPTANCE.md) · [Bag facts](b2_ros_stack/BAG_FACTS.md) ·
[Real bag facts](b2_ros_stack/REAL_BAG_FACTS.md) · [Calibration](b2_ros_stack/CALIBRATION_CANDIDATES.md) ·
[Integration adapters](b2_ros_stack/INTEGRATION_ADAPTERS.md)

### Design specs and archive

Specs: [Autonomous patrol (live)](superpowers/specs/2026-11-28-autonomous-patrol-live-design.md) ·
[Model safety perception](superpowers/specs/2026-11-28-model-safety-perception-design.md) ·
[Site safety checklists](superpowers/specs/2026-11-28-site-safety-checklists-design.md).
Implementation plans are in the Archive section of the navigation.

### Project and pitch

[Pitch](PITCH.md) · [Jury strategy](JURY_STRATEGY.md) · [48h build plan](BUILD_PLAN_48H.md) ·
[Weekend plan](WEEKEND_PLAN.md) · [Source review](SOURCE_REVIEW.md) · [Event handoff](EVENT_HANDOFF.md) ·
[Organizer alignment](ORGANIZER_ALIGNMENT.md) · [Reconciliation pass 7](RECONCILIATION_PASS7.md) ·
[Dashboard team TODO](DASHBOARD_TEAM_TODO.md) · [Dashboard import](DASHBOARD_IMPORT.md) ·
[Map refresh rate](DASHBOARD_MAP_RATE.md) · [Nav goals](DASHBOARD_NAV_GOAL.md) · [Real-data shots](REAL_DATA_SHOTS.md)

### Code quality

Code is formatted and linted with [ruff](https://docs.astral.sh/ruff/) (config in `pyproject.toml`);
CI runs `ruff check`, `ruff format --check` and the unit tests on every push. See
[CONTRIBUTING](https://github.com/VivekSai07/site-safety-patrol-ULTRON/blob/clean_code/CONTRIBUTING.md).
