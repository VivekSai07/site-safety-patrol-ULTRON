# Glossary

**Kontrollblatt**
:   nesseler's 23-row ladder inspection sheet (German for "check sheet"). ULTRON reads it section by
    section and fills a row only when a cited photo shows it. See [Checklist reader](PROTOCOL.md).

**Prüfplakette**
:   The inspection sticker on a ladder, showing when it was last examined. Reading its date needs a
    close-up (about 0.4 m) that has not yet been shown on the real robot. See [Label reader](LABEL_READER.md).

**nesseler**
:   The challenge partner behind the site safety patrol task. It supplied the ladder checklist, 14
    ladder photos and further site safety checklists. Its forms are referenced, not redistributed;
    the dashboard exports into the original form as a PDF.

**no-cross line**
:   A line an operator draws on the dashboard site plan (*Bereich sperren*) across a door or glass
    wall. Goals on the far side, or too close to it, are rejected. See [Exploration contract](EXPLORATION_CONTRACT.md).

**motion gate**
:   A separate ROS 2 node between Nav2 and the velocity command (`src/ultron/autonomy/motion_gate_node.py`).
    Commands pass only while localisation is valid and fresh for the expected map, operator enable is
    true and fresh, and the Nav2 command is fresh; otherwise zero velocity is published. Simulation
    only so far; see [validation](SAHIL_VALIDATION.md). Not the same as the pipeline's goal gate
    (`src/ultron/pipeline/gate.py`), which checks that a requested spot is reachable and clear.

**oracle detections**
:   In simulation, detections and findings taken from scene ground truth instead of a camera model.
    They show the plumbing works, not that perception does.

**spatial memory**
:   The per-site object map that keeps object identity across patrols and records what moved or went
    missing. See [Architecture](ARCHITECTURE.md#spatial-memory-data-model).

**AUTOMATED_PASS** { #automated-pass }
:   A scoped visual pre-screening result. It is never a safe-to-use certificate;
    qualified human review and tactile checks remain required. Confirmed hard failures dominate, and
    unknown or conflicting evidence goes to manual review.

**MANUAL_REVIEW / UNKNOWN**
:   Evidence is missing, weak or conflicting. It is retained, never rounded to a pass.

**Survey / Check / Inspect / Report**
:   The four [pipeline stages](ARCHITECTURE.md#pipeline-stages).

**Kinematic motion**
:   The simulated base follows a prescribed path. It is not a walking controller and validates no dynamics.
