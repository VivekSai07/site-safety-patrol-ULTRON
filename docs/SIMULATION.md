# MuJoCo simulation

Moved from the README. Everything here runs in simulation only: detections are oracles, base motion is kinematic, and nothing is hardware evidence (see [simulation to hardware](SIM_TO_HARDWARE.md)).

**Fixed-camera body-pitch capture:** the opt-in [evidence sweep](EVIDENCE_SWEEP.md)
saves a bounded accessible-angle sweep, decodes a rendered barcode, selects a
coverage-preserving image subset and optionally creates a local ZIP. No retraining,
hardware connection or upload; simulated pitch is not verified B2 balance.

**Readiness:** [Integrated launch commands, tested evidence and remaining hardware blockers](HARDWARE_READINESS.md). Hardware motion remains NO-GO; SLAM/Nav2 and real sensor/control validation are outstanding.

**API prompts:** [Versioned ladder and site-safety prompt packs, schemas and request-building adapter](API_PROMPTS.md). Targeted `inspection_v2` wording is available as an opt-in candidate; the evaluated v1 baseline is preserved. [Evaluation plan](PROMPT_V2_EVALUATION.md).

**A lightweight Unitree B2 MuJoCo simulation for the nesseler challenge.** The existing demo has a robot model patrol a bounded construction scene, discover ladders, approach for evidence, request one second look, and remember ladder identities across patrols. Actual simulated RGB/depth frames become a traceable inspection report. Rerun export and ROS 2 Humble/RViz replay consume the same recording. The label-first baseline has a rendered synthetic capture-to-draft probe with manual fixture transcription, plus bounded browser-control checks; real OCR and real-world operation remain unverified. See the [baseline and source overview](LABEL_FIRST_BASELINE.md).

This is ULTRON's team-side working repository. The organizer starter remains the integration authority for real hardware. The simulation demo does not contact organizers or send robot commands; the optional hardware hook is not verified for real operation.

An independently authored minimal synthetic draft schema and an
`ULTRON_FORM_SCHEMA` override for a compatible, locally supplied schema are
available. The public example is not the official Nesseler form or a complete
mapping. The source-specific catalog remains local, is excluded from
distribution and may be used locally only with verified local-use rights.
Local catalogs are fixture-only in the optional OpenAI adapter; live use is
not enabled for them. Earlier probe results do not validate this example or
override.

**Organizer starter alignment:** retain ULTRON for inspection workflows and use the SMAROBIX Unitree simulator for SDK/DDS/ROS tests. See the [source comparison, launch commands and nesseler checklist export](ORGANIZER_ALIGNMENT.md). The organizer simulator stands with physics and joint interfaces; it has no walking controller, camera or lidar.

Version 0.4 adds optional model-backed simulation observations, grouped synthetic corpus generation, training entry points and a DimOS goal adapter. [Commands and verification limits](RUNTIME_V04.md) distinguish implemented interfaces from executed integrations.

For the separate simulation-only ladder and inspection-label detection test,
see the [detection world](DETECTION_WORLD_USAGE.md), [public-source
review](DETECTION_WORLD_SOURCES.md), and [offline evaluation
guide](DETECTION_EVALUATION.md). A [yellow-card label baseline](DETECTION_LABEL_BASELINE.md)
exercises the evaluator using image pixels; it is not a trained label model.
Synthetic ground truth is not a detector.


## Seven-section assessment and photoreal dataset prompt pack

The [assessment runbook](ASSESSMENT_RUNBOOK.md) describes an optional
live adapter and a separate 24-view simulation experiment. The current
[integrated patrol worker](HARDWARE_READINESS.md#reproduce-on-the-laptop)
uses the user-authorized OpenAI path when explicitly enabled; images and prompts
leave the laptop and can incur API charges. A one-keyframe cloud response was verified from the user laptop;
a verified-reference synthetic comparison subsequently detected the seeded missing rung.
Real-data accuracy and performance across other defects remain unverified.
Default simulation makes no cloud calls.

The existing [generation-prompt ZIP](../deliverables/ULTRON_inspection_prompt_pack_v1.zip)
contains scenario recipes and prompts, not reviewed images or a validated
dataset. It includes source-derived rubric material whose reuse rights remain
unverified. Do not upload it, its prompts or images to any external service
without separate authorization and rights/privacy review.

```bash
# Optional 24-view experiment; virtual pan/tilt, kinematic motion, oracle visibility.
PYTHONPATH=src MUJOCO_GL=egl LP_NUM_THREADS=2 python3 -m ultron.inspect360 --out runs/my-360-capture
# Build a private Responses API JSON body locally; does not send it or spend credits.
PYTHONPATH=src python3 -m ultron.assessment request runs/my-360-capture/keyframes.json --model YOUR_AVAILABLE_VISION_MODEL --out runs/my-360-capture/request.json
```

## Simulation-first; hardware is separately gated

Do most development and validation in simulation. Complete integrated hardware deployment requires documented full-system simulation acceptance, followed by separate real-world readiness, explicit authorization and operator supervision. Simulation acceptance records unresolved assumptions; it does not validate physical locomotion, real sensors or optional SDKs.

Targeted component hardware tests may happen before full-system simulation acceptance, but only with component-appropriate tests and risk assessment, authorization and a bounded plan. Any motion also requires verified RC priority, an independent watchdog/stop, a functional E-stop, a measured environment and a controlled operator. Any hardware connection requires explicit user/operator authority and independent safety validation; this reconciliation authorizes none. See [simulation-to-hardware gates](SIM_TO_HARDWARE.md).

Optional advanced intelligence has no control authority. Proposed System One remains off by default, offboard and read-only/audit-only after the hard-fail scan, with no route to motion, verdict or veto. Inspection verdicts are prescreening, never safe-to-use certification.

Numeric thresholds and launch, network and device details in plans or examples are proposed until verified for their intended environment; simulation settings are not hardware approvals. The [Pass 7 Build Bible](bible/BUILD_BIBLE_PASS7.md) and [reconciliation record](RECONCILIATION_PASS7.md) distinguish current implementation from proposed work; neither authorizes hardware operation.

## Run the simulation

Separate organizer-kit probes observed B2 DDS samples and a standing B2
viewer image via isolated container loopback; browser GUI/host access,
walking and hardware remain untested. For exact commands and limits see
[organizer B2 simulation](ORGANIZER_B2_SIM.md).
For the distinct simulated capture UI and local manifest-to-draft commands,
see [label-first usage](LABEL_FIRST_USAGE.md). The separate
[validation record](VALIDATION.md) scopes the rendered synthetic probe.
The host-local teleop UI has no user authentication; localhost does not
protect it from other local users. Use a trusted host and non-sensitive data.

From the repository root, on a machine with MuJoCo, NumPy and Pillow (verify dependencies and launch details locally):

```bash
PYTHONPATH=src MUJOCO_GL=egl python3 -m ultron demo --out runs/ultron-demo
```

## Site safety sweep beyond ladders

The optional `--safety` simulation visits fixture fire, first-aid, escape and
PPE props and writes `safety_sweep.json` for the 9-criterion
`site_safety_v1` pack. By default, discovery and PPE flags use simulator
oracles, not learned perception or a site inspection. `--nav auto` replaces
the scripted route with coverage-planner goal selection, and
`ultron.dashboard.live_tail` streams a running patrol to the dashboard. See
[docs/SITE_SAFETY.md](SITE_SAFETY.md).

```bash
PYTHONPATH=src MUJOCO_GL=egl python3 -m ultron demo --out runs/safety-demo --patrols 1 --safety
```

Omit `--out` for a unique run folder. Existing folders are refused. Default: two patrols with acceleration-limited motion; simulated duration follows the route and turn profile, and rendering speed depends on the machine. Run data is roughly 200–300 MB because depth arrays are preserved.

After generating a run at `runs/ultron-demo/`, open `report.html` directly, or serve it:

```bash
python3 -m http.server 8000 --bind 127.0.0.1 --directory runs/ultron-demo
```

Open <http://localhost:8000/report.html>. `preview.gif` shows the rendered robot and camera without requiring a viewer.

For a fresh machine (Python 3.10+):

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -e '.[sim,rerun]'
ultron demo --out runs/demo
```

Install the simulation extra in a suitable isolated environment if those dependencies are not already available.

## What to demonstrate

| Case | Implemented behavior |
|---|---|
| Patrol 1: intact leaning ladder | Overview + close-up; `AUTOMATED_PASS` within demo visual scope |
| Missing rung / overdue label | `FLAGGED`; hard-fail early exit before completeness/recovery |
| A-frame rear feet/spreader unknown | At most one approved side pose, fused evidence under one LAD ID |
| Patrol 2: newly missing foot cap | Same LAD-001; append history and highlight status change |
| Missing expected ladder | Mission becomes `COVERAGE_INCOMPLETE` |
| Blocked approach | Reject goal, preserve evidence, unresolved components require review |

`AUTOMATED_PASS` is the teammate bible's scoped pre-screening status. It is **not a declaration that a ladder is safe to use**. All records retain `safe_to_use=false`, human sign-off, and pending tactile/functional checks.

```bash
PYTHONPATH=src python3 -m ultron demo --variant missing
PYTHONPATH=src python3 -m ultron demo --variant blocked --patrols 1
PYTHONPATH=src python3 -m ultron demo --no-recovery --patrols 1
PYTHONPATH=src python3 -m ultron demo --variant intervention --patrols 1
PYTHONPATH=src python3 -m ultron query runs/ultron-demo/memory.sqlite --text FLAGGED
PYTHONPATH=src python3 -m ultron query runs/ultron-demo/memory.sqlite --near 3 6 --radius 1
```

Use `--database runs/team-memory.sqlite` to retain history across separate runs on the same map. Prior flags remain unresolved until human resolution (a release workflow is future work). Old history evidence is copied into each export; retain source run folders while reusing the database. Query is explicit text/spatial filtering, not an LLM or embedding search.

## View in MuJoCo, Rerun or RViz

```bash
# Native MuJoCo viewer, on a desktop with working display access
bash scripts/launch-demo.sh
# Rerun SDK 0.32.0 required; save ultron.rrd and open viewer
PYTHONPATH=src python3 -m ultron rerun runs/ultron-demo --spawn
# ROS 2 Humble + RViz + system Pillow required; isolated localhost domain 71
scripts/rviz.sh runs/ultron-demo
```

Rerun logs the B2, site primitives, route, camera transforms, RGB/depth, spatial asset pins, and events. RViz replay publishes only `/ultron/sim/*` visualization topics and TF. It publishes **no `/cmd_vel`, DDS low-level commands or hardware goals**. Primitive capsule visuals are approximated by bounding boxes in Rerun and cylinders in RViz; MuJoCo renders original primitives.

**Verification limits:** headless EGL rendering and SQLite workflows have been exercised in simulation. Rerun/DimOS adapters were not verified end to end in the recorded validation; their availability and graphical/ROS restrictions vary by environment. Portable recordings remain available for supported viewers.

## What is real in the simulation

The B2 description comes from Unitree's official MJCF, retaining its joint tree and inertials with primitive geometry. MuJoCo renders RGB, metric depth, occlusion and semantic segmentation. Rail pixels are projected with camera intrinsics/extrinsics to map coordinates. A* avoids inflated obstacles/zone edges, and SQLite associates spatial observations independently of fixture IDs.

**Motion is kinematically prescribed; this is not a walking controller or a dynamics validation. Detection/type and inspection readings use explicit simulation oracles.** The patrol demo still uses oracles. Optional YOLOE/YOLO-World and Qwen3-VL image-analysis adapters and a B2 SportClient transport hook are implemented separately; their runtime inference/hardware operation is unverified. Real SLAM, sensor calibration and physical walking control remain integration work. Discovery confirmation occurs in stationary waypoint bursts. A-frame evidence recovery is scripted, not proof of actual component visibility. Waypoint completion is reported separately from unknown area coverage. See [design and limitations](DESIGN.md).

## Motion, perception, dataset and mission intelligence

The default motion profile turns towards travel, accelerates/decelerates, and records `Move/StopMove` commands in `motion_commands.jsonl`. B2 SDK calls are behind an explicit connection hook; the demo never connects to hardware. The leg cycle is cosmetic animation, not a contact controller.

A deterministic supervisor prioritizes reachable known targets, records gaps and returns to base. It distinguishes completed known inspections from verified site coverage. Static scene objects are stored in memory from **simulation world truth**, not a working semantic mapper. The DimOS adapter can ingest these objects and inspection history when its runtime is available.

```bash
# Export visible synthetic ladder boxes and annotation metadata for dataset development
PYTHONPATH=src python3 -m ultron export-dataset runs/ultron-intelligent --out runs/synthetic-dataset --split train
# Selected images of one ladder: optional local Qwen3-VL, no hardware commands
PYTHONPATH=src python3 -m ultron analyze front.jpg side.jpg --qwen /path/to/local/model --out runs/model-review --ladder-type A_FRAME_STEPLADDER
# Watch the capture stream while the demo is running (Rerun SDK required)
PYTHONPATH=src python3 -m ultron rerun runs/live-patrol --spawn --follow
```

A normal COCO YOLO checkpoint lacks a ladder class; use a ladder-trained checkpoint or open-vocabulary YOLOE/YOLO-World. Model confidence is not a calibrated safety probability. Unseen/weak evidence is UNKNOWN, and unvalidated model PASS proposals require human review. Synthetic defect metadata does not establish pixel visibility. See [motion/perception](PERCEPTION_MOTION.md), [supervisor architecture](AUTONOMOUS_SUPERVISOR.md), and [data collection](DATA_COLLECTION.md).

Start with [source review](SOURCE_REVIEW.md), [jury strategy](JURY_STRATEGY.md), [B2/DimOS integration](INTEGRATION.md), [handoff](EVENT_HANDOFF.md) and [pitch/video plan](PITCH.md). The organizer source PDFs are not included in this team checkout. The [baseline overview](LABEL_FIRST_BASELINE.md) cites the locally supplied Nesseller checklist's source revision; the original remains outside this team repository. The local reference-derived catalog is not approved for public distribution.

