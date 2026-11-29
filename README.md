# ULTRON · Site Safety Patrol

[![Python tests](https://github.com/VivekSai07/site-safety-patrol-ULTRON/actions/workflows/tests.yml/badge.svg)](https://github.com/VivekSai07/site-safety-patrol-ULTRON/actions/workflows/tests.yml) [![Lint](https://github.com/VivekSai07/site-safety-patrol-ULTRON/actions/workflows/lint.yml/badge.svg)](https://github.com/VivekSai07/site-safety-patrol-ULTRON/actions/workflows/lint.yml) ![Python 3.10 | 3.12](https://img.shields.io/badge/python-3.10%20%7C%203.12-blue) ![ROS 2 Humble](https://img.shields.io/badge/ROS%202-Humble-22314E)

**ULTRON is a site-safety patrol prototype for a Unitree B2: it detects ladders and safety equipment,
uses a vision model to help read inspection forms, and reports photo evidence on a dashboard.**

**[Documentation](docs/index.md)** · **[Contributing](CONTRIBUTING.md)** · **[Pitch](docs/PITCH.md)** · **[Safety policy](docs/SIM_TO_HARDWARE.md)**

## At a glance

| | |
|---|---|
| **Finds** | Ladders, fire extinguishers, hose cabinets, alarm boxes, first-aid kits (open-vocabulary YOLOE) |
| **Reads** | nesseler's 23-row ladder *Kontrollblatt*, site fire/first-aid checklist, labels and Prüfplaketten |
| **Remembers** | Per-site 3D object map: identity across patrols, moved or missing objects, an *Ask* tab over the history |
| **Drives** | SLAM + Nav2 behind a motion gate; the dashboard draws no-cross lines and sends goals |
| **Reports** | Live dashboard, evidence photos, export into the original form as PDF |
| **Guarantees** | A row is filled only when a cited photo shows it; function checks stay with a person; nothing is a safe-to-use certificate |

![Simulated ULTRON B2 patrolling a construction yard](docs/images/ultron-patrol.gif)

*The preview is the MuJoCo simulation: detections are oracles and the base motion is kinematic, not walking.*

## Architecture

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

1. **Survey.** An open-vocabulary detector (YOLOE) finds objects; depth and pose place them in the map.
2. **Check.** A vision-language model confirms, corrects or rejects each detection.
3. **Inspect.** The pipeline works out which views a form still lacks, asks navigation for them and reads the form.
4. **Report.** Records and evidence photos go to the dashboard, which exports nesseler's original form as a PDF.

More in [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md).

## Quick start

No robot needed: replay a recorded bag through the pipeline and dashboard.

```bash
python -m venv .venv && source .venv/bin/activate
pip install -e '.[protocol,dashboard,bags,detector]'
export OPENAI_API_KEY=ollama OPENAI_BASE_URL=http://HOST:11434/v1   # any OpenAI-compatible vision model
python -m ultron.dashboard --port 8010 &
python -m ultron.pipeline patrol --source bag:PATH,rate=8 --calibration bag:PATH --detector yolo \
    --mission HALL-1 --site my-site --dashboard http://127.0.0.1:8010
```

On the robot, relay, container and navigation options: [docs/ONLINE.md](docs/ONLINE.md), [docs/ROBOT_CONTAINER.md](docs/ROBOT_CONTAINER.md).
Pure simulation: [docs/SIMULATION.md](docs/SIMULATION.md).

## What has been shown, and on what

| Part | Shown on | Result |
|---|---|---|
| Survey | 36 s recording of the real B2 in the hackathon hall | 5 objects, each real and correctly typed: two ladders, fire extinguisher, hose cabinet, alarm box |
| Object check | same recording, Qwen3-VL 8B | ladders, extinguisher and hose cabinet confirmed in every run |
| Ladder form | same recording | shape rows filled with photo and box (22 % and 31 % of visual rows); the rest reported as "close-up needed" |
| Whole chain, live | the recording replayed as ROS topics through the relay | mission, live view, both ladders and all events on the dashboard |
| SLAM, localisation, Nav2 behind a motion gate | simulation only (`ultron.autonomy`) | see [validation record](docs/SAHIL_VALIDATION.md) |
| Patrol, coverage planner, safety sweep, 360° capture | MuJoCo simulation with ground-truth detections | see [simulation](docs/SIMULATION.md) |

Not yet shown: the relay on the robot itself, a pose from running localisation, the robot driving to a requested view, and any close-up (about 0.4 m) of a label or inspection sticker. Until a close-up exists, no sticker date and no fine row (cracks, wear, burrs) has been read for real. Thresholds are fitted to one recording. Details and numbers: [docs/PIPELINE.md](docs/PIPELINE.md).

## Safety and honesty

- **Not a safe-to-use certificate.** Every result is a proposal for a qualified inspector to countersign; function checks stay with a person.
- **Simulation is not hardware evidence.** Simulated detections are oracles, base motion is kinematic (not walking), and nothing here is hardware-ready.
- **Optional intelligence has no motion authority.** Model output is data and cannot grant motion.
- **Simulation first.** Hardware needs the gates in [docs/SIM_TO_HARDWARE.md](docs/SIM_TO_HARDWARE.md) (RC priority, independent watchdog, E-stop, responsible operator). Do not connect to hardware or send commands without explicit authorisation.

## Team

| Who | Owns | Where |
|---|---|---|
| Kaan | Pipeline, spatial memory, protocol readers, robot relay | `src/ultron/pipeline/`, `src/ultron/protocol/`, `scripts/ros_relay.py` |
| Aravind | Dashboard, PDF export, goal bridge to Nav2 | `src/ultron/dashboard/`, `scripts/dashboard_bridge.py` |
| Sahil | Autonomy: SLAM, Nav2 behind a motion gate, navigation contract | `src/ultron/autonomy/`, `config/autonomy/` |
| Vivek | MuJoCo simulation, assessment and prompt packs, integration | `src/ultron/` (top level) |
| Om | Detection world and label baseline; B2 ROS 2 stack (separate, not hardware-ready) | `src/ultron/detection_world/`, `ros2_ws/` ([handoff](docs/B2_STACK_HANDOFF.md)) |

`src/site_safety_patrol/` and `scenarios/` are an earlier standard-library fixture demo kept for reference.

## Tests

```bash
pip install -e '.[sim,dashboard,autonomy,protocol]'
python -m unittest discover -s tests
uvx ruff check . && uvx ruff format --check .
```

CI runs the suite on Python 3.10 and 3.12 without GPU, ROS or network: detectors, vision models and Nav2 are stand-ins, so passing tests show the logic holds, not that a model sees correctly. `MUJOCO_GL=egl ULTRON_RENDER_TESTS=1` adds the rendered simulation tests.

## Documentation

Browse the [documentation site](docs/index.md): [Architecture](docs/ARCHITECTURE.md), [Glossary](docs/GLOSSARY.md), [Troubleshooting](docs/TROUBLESHOOTING.md), [Hardware readiness](docs/HARDWARE_READINESS.md), [Pitch](docs/PITCH.md). Contributions: [CONTRIBUTING.md](CONTRIBUTING.md).

## License and credits

The simulated B2 uses Unitree Robotics' B2 MJCF (`unitree_mujoco`), retained under its BSD-3-Clause licence ([licence](src/ultron/assets/b2/LICENSE), [provenance](src/ultron/assets/b2/PROVENANCE.md)). nesseler's checklists are referenced, not redistributed; organizer PDFs and the reference-derived catalog are not part of this repository. Built for the Aachen hackathon by the team above.

