# Live Bag Replay, Part 1 (replay and survey gate) Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Replay the recorded B2 bag through `ultron.pipeline` at real-time pace with the live camera on a dashboard, and learn which of the four ladders the survey finds, before any background inspection is built.

**Architecture:** The existing `bag:` source gains real-time pacing; everything downstream (YOLOE, lifting, object map, keyframes, dashboard publisher) is used unchanged. The stack runs in a new conda env because `kiss-icp` does not build on the base Python 3.14. Part 2 (automatic bands and the background inspector, spec sections "New parts" 2-4) is planned after this gate, because its thresholds and scope depend on what the survey finds.

**Tech Stack:** Python 3.11 (conda env `ultron311`), PyTorch with CUDA, ultralytics YOLOE, rosbags, kiss-icp, FastAPI dashboard.

## Global Constraints

- Spec: `docs/superpowers/specs/2026-11-29-live-replay-inspection-design.md`.
- No paid API call in this part: surveys run with `--no-verify` and a YOLO detector, which needs no credential.
- The credential file `.env` is not readable from the assistant session; nothing here loads it.
- The original bag `/home/vivek/all_20261128_214907` and `runs/real-b2-20261129-a/bag-cache/recording.db3` are read-only inputs.
- The user's dashboard on port 8011 and its database are not touched; this part uses port 8013 and `runs/live-replay-20261129/`.
- Work stays uncommitted on `main`, like the rest of this session's work; no push.

**Status 2026-11-29:** all three tasks done; results are in `docs/B2_LIVE_INSPECTION_TEST.md`, step 1. Part 2 was not
planned: `origin/main` gained `ultron.pipeline online`, which already reads each ladder in the background.

---

### Task 1: Runtime env and a readable bag folder

**Files:**
- Create: `runs/real-b2-20261129-a/bag-live/metadata.yaml`, `runs/real-b2-20261129-a/bag-live/recording.db3` (symlink)

**Interfaces:**
- Produces: env `ultron311`; bag path `runs/real-b2-20261129-a/bag-live` readable by `rosbags.rosbag2.Reader`.

- [x] **Step 1: Create the env and install the stack**

```bash
conda create -y -n ultron311 python=3.11
conda run -n ultron311 python -m pip install --upgrade pip
conda run -n ultron311 python -m pip install -e '/home/vivek/ULTRON[protocol,bags,detector,dashboard]'
```

- [x] **Step 2: Verify imports and the GPU**

```bash
conda run -n ultron311 python -c "import torch, ultralytics, rosbags, kiss_icp, lap, clip, fastapi; print(torch.__version__, torch.cuda.is_available())"
```
Expected: a version and `True`.

- [x] **Step 3: Build the bag folder**

The original bag is file-compressed (`.db3.zstd`); the decompressed copy already exists. Symlink it and write a metadata file that names it and declares no compression (`compression_format: ""`, `compression_mode: ""`, file paths `recording.db3`).

- [x] **Step 4: Verify the reader sees the recording**

```bash
conda run -n ultron311 python -c "
from pathlib import Path
from rosbags.rosbag2 import Reader
with Reader(Path('runs/real-b2-20261129-a/bag-live')) as r:
    print(r.message_count, sorted(c.topic for c in r.connections if 'image' in c.topic or c.topic=='/scan_cloud'))"
```
Expected: 345293 messages and the colour, depth and `/scan_cloud` topics.

### Task 2: Real-time pacing for the bag source

**Files:**
- Modify: `src/ultron/protocol/sources.py` (new `paced`, `bag:` branch of `open_source`)
- Test: `tests/test_source_pacing.py`

**Interfaces:**
- Produces: `paced(frames, speed=1.0, clock=time.monotonic, sleep=time.sleep)` yielding the same frames; source spec option `bag:PATH,pace=realtime[,speed=N]`.

- [x] **Step 1: Write the failing test**

```python
import unittest

from ultron.protocol.frames import Frame
from ultron.protocol.sources import open_source, paced


class PacedTest(unittest.TestCase):
    def run_paced(self, stamps, work, speed=1.0):
        now, slept, out = [100.0], [], []

        def sleep(seconds):
            slept.append(round(seconds, 3))
            now[0] += seconds

        for frame in paced(iter(Frame(None, stamp=s) for s in stamps), speed, clock=lambda: now[0], sleep=sleep):
            out.append(frame.stamp)
            now[0] += work
        return out, slept

    def test_frames_are_released_at_their_recorded_offsets(self):
        out, slept = self.run_paced([50.0, 50.5, 52.0], work=0.2)
        self.assertEqual(out, [50.0, 50.5, 52.0])
        self.assertEqual(slept, [0.3, 1.3])

    def test_a_slow_consumer_is_not_delayed_further_and_speed_scales_the_wait(self):
        self.assertEqual(self.run_paced([0.0, 0.1, 0.2], work=0.5)[1], [])
        self.assertEqual(self.run_paced([0.0, 4.0], work=0.0, speed=2.0)[1], [2.0])

    def test_unknown_pace_is_rejected_before_the_bag_is_opened(self):
        with self.assertRaisesRegex(ValueError, "pace"):
            open_source("bag:/nonexistent,pace=fast")
```

- [x] **Step 2: Run it and see it fail**

Run: `PYTHONPATH=src python3 -m unittest discover -s tests -p test_source_pacing.py -v`
Expected: ImportError, `paced` is not defined.

- [x] **Step 3: Implement**

```python
def paced(frames, speed=1.0, clock=time.monotonic, sleep=time.sleep):
    """Release recorded frames when the wall clock reaches their recorded offset, as a live camera would."""
    first = start = None
    for frame in frames:
        if first is None:
            first, start = frame.stamp, clock()
        wait = (frame.stamp - first) / speed - (clock() - start)
        if wait > 0:
            sleep(wait)
        yield frame
```

and in `open_source`, `bag` branch:

```python
        pace = settings.get("pace")
        if pace not in (None, "realtime"):
            raise ValueError(f"Unknown pace {pace!r}: only pace=realtime")
        frames = bag.frames(path, float(settings.get("rate", 2.0)), settings.get("pose", "lidar"))
        return paced(frames, float(settings.get("speed", 1.0))) if pace else frames
```

- [x] **Step 4: Run the test and the neighbouring source tests**

Run: `PYTHONPATH=src python3 -m unittest discover -s tests -p 'test_source*.py' -v` and `-p 'test_site_check_sources.py'`
Expected: all pass.

### Task 3: Survey-only replay and the gate report

**Files:**
- Create (run output, git-ignored): `runs/live-replay-20261129/`

**Interfaces:**
- Consumes: env and bag folder (Task 1), pacing (Task 2).
- Produces: `runs/live-replay-20261129/survey-fast/objects.json` and keyframes; a contact sheet of each object's best keyframes; the gate report to the user.

- [x] **Step 1: Fast pass without pacing, to judge detection**

```bash
cd /home/vivek/ULTRON
B=runs/real-b2-20261129-a/bag-live
PYTHONPATH=src conda run --no-capture-output -n ultron311 python -m ultron.pipeline survey \
  --source bag:$B,rate=4 --calibration bag:$B --detector yolo:weights/yoloe-11s-seg.pt \
  --interval 0 --no-verify --data runs/live-replay-20261129/survey-fast --mission LIVE-SURVEY-FAST
PYTHONPATH=src conda run -n ultron311 python -m ultron.pipeline status --data runs/live-replay-20261129/survey-fast
```
Expected: an object list. Record how many ladders, their sightings and positions.

- [x] **Step 2: Contact sheet of the best keyframes per object**

A throwaway script draws each object's four best keyframes with the detection box and the object id, so each object can be matched to one of the four real ladders (tall Layher, tall HACA, small stepladder, wooden ladder on the floor).

- [x] **Step 3: Paced pass with the dashboard**

```bash
ULTRON_NESSELER_FORM=/home/vivek/ctrl-hackathon-2026/site-safety-patrol/nesseler-data/kontrollblatt_checkliste_leitern_tritte.pdf \
PYTHONPATH=src conda run --no-capture-output -n ultron311 python -m ultron.dashboard --port 8013 \
  --db runs/live-replay-20261129/dashboard.sqlite --media runs/live-replay-20261129/dashboard-media
# second shell
PYTHONPATH=src conda run --no-capture-output -n ultron311 python -m ultron.pipeline survey \
  --source bag:$B,rate=4,pace=realtime --calibration bag:$B --detector yolo:weights/yoloe-11s-seg.pt \
  --interval 0 --no-verify --data runs/live-replay-20261129/survey-live --mission LIVE-SURVEY-1 \
  --site b2-live-replay --dashboard http://127.0.0.1:8013
```
Expected while it runs: `/api/live` shows mission LIVE-SURVEY-1 running, the camera sequence number rises, poses arrive.

- [x] **Step 4: Gate report**

Report to the user: ladders found out of four, any duplicates or false objects, whether revisits kept one id, frame rate and lag of the paced run. Stop here; Part 2 is planned from this result.
