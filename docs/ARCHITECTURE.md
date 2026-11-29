# Architecture

ULTRON is three programs on up to three machines. They talk over plain TCP and HTTP, so each can be
replaced, replayed from a recording, or run without the others.

| Part | Runs on | Code | Role |
|---|---|---|---|
| Relay | The robot (ROS 2 sourced) | `scripts/ros_relay.py` | Subscribes to camera, depth, pose and lidar and forwards frames over TCP. It never commands the robot. |
| Pipeline | A GPU machine | `src/ultron/pipeline/`, `src/ultron/protocol/` | Survey, check, inspect, report. Owns the spatial memory. |
| Dashboard and bridge | Any machine on the robot's ROS network | `src/ultron/dashboard/`, `scripts/dashboard_bridge.py` | Live map, records, PDF export, goals and no-cross lines. The bridge turns goals into Nav2 `NavigateToPose` actions. |

## Pipeline stages

```mermaid
flowchart LR
  F[Frame source<br/>bag · relay · ROS 2] --> S[1 Survey<br/>detect · depth lift · track]
  S --> M[(ObjectMap<br/>objects.json)]
  S --> K[Keyframes<br/>best frame per object and side]
  M --> C[2 Check<br/>vision-language model]
  C --> I[3 Inspect<br/>coverage.missing_views · reader]
  I -- missing views --> G{Gate}
  G -- allowed goal --> N[Navigator<br/>passive · operator · dashboard · contract]
  I --> R[4 Report<br/>records · photos · events]
```

1. **Survey** (`survey.py`, `detect.py`, `lift.py`, `keyframes.py`): an open-vocabulary detector
   proposes objects; depth and pose lift each detection into the map frame; tracking and the object
   map keep one physical object from becoming several.
2. **Check** (`verify.py`): a vision-language model looks at a keyframe once and confirms, relabels
   or rejects the object.
3. **Inspect** (`inspection.py`, `coverage.py`, `protocol/`): works out which views a form still
   lacks, asks navigation for them, and reads the form section by section. A row is filled only
   when the cited photo resolves enough detail.
4. **Report**: records, evidence photos and events are posted to the dashboard.

Goals pass through a `Gate` (`gate.py`) before being sent: the robot must be able to stand there,
clear of no-cross lines, known free space and known objects. A rejected goal is not sent.

## Dashboard and Nav2 goal sequence

One owner of Nav2 at a time: operator over pipeline over explorer
([contract](EXPLORATION_CONTRACT.md)). Goals are off unless the dashboard starts with `--goals`.

```mermaid
sequenceDiagram
  participant P as Operator or pipeline
  participant D as Dashboard (HTTP)
  participant B as dashboard_bridge.py
  participant N as Nav2 navigate_to_pose
  P->>D: POST /api/goal
  alt goals disabled
    D-->>P: 403
  else explorer driving, or operator goal underway
    D-->>P: 409 (exploring / pausing / operator goal underway)
  else accepted
    D-->>P: 201 goal seq, status SENT
    D->>B: live stream "goal"
    B->>N: send goal
    B->>D: POST /api/goal/status ACCEPTED
    N-->>B: result
    B->>D: POST /api/goal/status SUCCEEDED / FAILED / CANCELED
  end
```

A new goal replaces the current one. A late `ACCEPTED` cannot revive a cancelled goal. The bridge has
no simulation-only guard of its own; read [Dashboard nav goals](DASHBOARD_NAV_GOAL.md) before running it.

## Spatial memory data model

Spatial memory is the per-site object map in `src/ultron/pipeline/`. It answers "which object is
this, and has it moved?" across patrols. Matching uses positions, footprints and voxels, not serial
numbers or embeddings; ambiguity is preserved instead of guessed away.

```mermaid
erDiagram
  OBJECTMAP ||--o{ SITEOBJECT : "objects.json"
  SITEOBJECT ||--o{ KEYFRAME : "best frames"
  PATROLHISTORY ||--o{ PATROLENTRY : "history.jsonl"
  PATROLENTRY }o--o{ SITEOBJECT : "new, seen, moved, back, not_seen"
  SITEOBJECT {
    string id
    string kind
    list position "map frame, running mean"
    int sightings
    float first_seen
    float last_seen
    string status "FOUND, INSPECTED, UNREACHABLE, REJECTED, MOVED"
    bool verified "vision model agreed"
    dict cells "floor-cell footprint"
    dict sides "viewing side: views, detected"
  }
  KEYFRAME {
    string id
    string object_id
    string file
    list pose "robot x, y, yaw"
    float distance
    float sharpness
  }
```

- `objects.json` holds the site as it is now; a voxel sidecar (`voxels.npz`) gives 3D matching.
- `history.jsonl` adds the time axis, one line per patrol: robot path, every object's outcome
  (`new`, `seen`, `moved`, `back`, `not_seen`), the keyframes added and the checklist read. Patrols
  are ordered by line number, not frame stamps.
- "Not seen" is told from "not looked" by the recorded path. Unknown area coverage is never
  inferred from waypoint completion.
- The *Ask* tab reads this history ([Ask](ASK.md)).

## Boundaries that do not move

- Detections and form readings are data. Model output has no motion authority.
- Simulation uses oracle detections and kinematic base motion; see [simulation](SIMULATION.md) and
  the [simulation-to-hardware policy](SIM_TO_HARDWARE.md).
- Nothing is a safe-to-use certificate; see the [Glossary](GLOSSARY.md#automated-pass).

Further detail: [Pipeline](PIPELINE.md), [Object map 3D](OBJECT_MAP_3D.md),
[Integration](INTEGRATION.md), [Hardware readiness](HARDWARE_READINESS.md).
