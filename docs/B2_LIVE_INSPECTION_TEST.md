# Live inspection test on the real B2: runbook

Branch `test/b2-live-inspection`, prepared 2026-11-29. The goal of this test: the B2's own camera
feeds the stack live, the dashboard shows the camera, the robot's position and the ladders as they
are found, each ladder is inspected in the background while the robot walks on, and a report PDF
comes out per ladder.

**This is a perception-only test. A person drives the robot with its remote the whole time.**
Nothing in the steps below sends a goal or a velocity to the robot.

## What this branch contains

| Part | From | State |
|---|---|---|
| Pipeline, online patrol, dashboard app | `origin/main` at `a30450d` | the team's current main |
| Robot container for the Jetson (`docker-deploy/`, `scripts/robot.sh`) | `origin/docker-deploy` (Sahil), not yet in main | see "Not verified" below |
| Component inspection of recorded bags (`ultron.inspection_workflow`), report appendix, bag pacing | this session | tested on the 28 Nov recording |

`origin/robot/bringup` (Kaan: start the containers from the laptop with `scripts/robot`, control
panel, perception only) is **not** merged here. It is a second way to do the same bring-up and
overlaps with `docker-deploy` in `scripts/`. If the team uses that one on the day, follow
`docs/ROBOT_BRINGUP.md` on that branch instead of steps 3 to 5 below; steps 1, 2, 6 and 7 still apply.

## What runs on the robot, and what does not

- `scripts/robot.sh up manual` starts one container with the dashboard, the camera relay and
  `python -m ultron.pipeline online`. In online mode a ladder's form is read by the vision model in a
  worker thread once the robot has left it behind (not seen for 6 s and more than 3.5 m away), while
  the survey keeps running. The ladder then appears on the dashboard with its photos and a report.
- The inspection that runs live is the pipeline's own form reader. It sends whole keyframes.
- The crop-based component inspection built in this session does **not** run live. It works on a
  recorded bag afterwards and needs a person to mark the component regions (step 7). Automatic crops
  were designed (`docs/superpowers/specs/2026-11-29-live-replay-inspection-design.md`) but not built,
  because main's online mode already covers the background part.
- The new dashboard app does not show the per-row observations of a component inspection. They are
  in the report PDF.

## Before anyone connects: gates

From `AGENTS.md` and `docs/SIM_TO_HARDWARE.md`. Do not skip these because the test only reads.

- [ ] The robot's operator has agreed to this test today, knows it is read-only, and stays at the
      remote for the whole run.
- [ ] The E-stop is within reach and has been tried.
- [ ] Mode is `manual` (or `map`). **`auto` and `ULTRON_MOTION=1` are not part of this test.**
- [ ] The Jetson account is shared with other teams: stop only containers and processes that are
      ours (`ultron*`). Never stop a sensor driver.
- [ ] The key used on the robot is one that can be revoked afterwards. Anyone on the shared account
      can read it from the running container.

## 1. Rehearse on the laptop with the recording (no robot)

This is the same pipeline command the container runs, fed from the 28 Nov bag at recording speed.
It needs the conda env `ultron311` (PyTorch with CUDA, YOLOE, rosbags, kiss-icp; already created on
BINO4492) and the readable bag folder `runs/real-b2-20261129-a/bag-live`.

Terminal 1, dashboard:

```bash
cd /home/vivek/ULTRON
ULTRON_NESSELER_FORM=/home/vivek/ctrl-hackathon-2026/site-safety-patrol/nesseler-data/kontrollblatt_checkliste_leitern_tritte.pdf \
PYTHONPATH=src conda run --no-capture-output -n ultron311 python -m ultron.dashboard --port 8013 \
  --db runs/live-replay-20261129/online.sqlite --media runs/live-replay-20261129/online-media
```

Terminal 2, the patrol (export the model key in this shell first; it is not read from here):

```bash
cd /home/vivek/ULTRON
export OPENAI_API_KEY=...            # the same key as on the robot
B=runs/real-b2-20261129-a/bag-live
PYTHONPATH=src conda run --no-capture-output -n ultron311 python -m ultron.pipeline online \
  --source bag:$B,rate=3,lidar=1 --calibration bag:$B --detector yolo:weights/yoloe-11l-seg.pt \
  --interval 0 --realtime --candidates lidar --navigator passive \
  --dashboard http://127.0.0.1:8013 --mission BAG-ONLINE-1 --site b2-live-replay \
  --data runs/live-replay-20261129/online
```

Open <http://127.0.0.1:8013>. Expect about a minute of silence first (lidar odometry over the whole
bag), then the camera under "Roboter", the trail on the plan, and ladders under "Leitern" as they
are read.

Measured on this laptop on 2026-11-29 with the survey stage only (no model calls, pipeline as of
`f6e6a79`, before main's update):

| | `yoloe-11s` | `yoloe-11l` |
|---|---|---|
| Tall Layher ladder | found, 408 sightings, all 8 sides, one object across revisits | found, 464 sightings |
| Tall HACA ladder | found, 208 sightings | found, 192 sightings |
| Small stepladder | found weakly: 7 sightings, 3 keyframes, score 0.53 to 0.57 | found, 65 sightings, 8 keyframes |
| Wooden ladder lying on the floor | **not found** | **not found** |
| False objects | the door once as "fire hydrant" (never announced) | the door as "fire hydrant" (announced); one ladder 10 m away with no keyframes, probably a reflection in the window |
| Speed | 4.7 frames/s; with the dashboard 3.8 frames/s | 4.1 frames/s |

At `rate=4` the paced replay fell 16 s behind over 4.5 minutes, so the command above uses `rate=3`.
Main has since added a glass guard and lidar candidates for lying ladders. On this branch the survey
stage was run over the first 70 s of the recording only (290 frames): the three standing ladders were
found again, the glass guard dropped detections "over a sill", and the door was still announced as a
fire hydrant. Whether the lying ladder is found by the lidar candidates has **not** been measured. `online` itself has not been
run here with a real model: this rehearsal is the first time.

## 2. Get this branch onto the robot

The container mounts the repo checkout on the Jetson, so the Jetson needs this branch. The branch is
local only until someone pushes it:

```bash
git push -u origin test/b2-live-inspection      # on the laptop
```

On the Jetson (repo path as in `docs/ROBOT_CONTAINER.md`: `~/site-safety-patrol`; confirm with Sahil):

```bash
cd ~/site-safety-patrol
git fetch origin && git checkout test/b2-live-inspection && git pull
git log --oneline -1                             # note the commit in the test record
```

If the Jetson has no internet, copy the tree instead: `rsync -a --exclude runs --exclude .git
--exclude weights ./ USER@ROBOT:site-safety-patrol/` from the laptop.

The key goes into `.env` in the repo root **on the Jetson**, by hand, never through git:

```bash
echo 'OPENAI_API_KEY=sk-...' > .env && chmod 600 .env
```

## 3. Image and sensors (on the Jetson)

```bash
scripts/robot.sh check          # every package loads and torch runs on the GPU; must pass before going on
docker info | grep -i runtime   # must list nvidia; without it YOLOE runs on the CPU, too slow
scripts/b2.sh doctor            # read-only report: ROS, drivers, network; note ROS_DOMAIN_ID and RMW
scripts/b2.sh check             # red/green table: camera, depth, lidar, IMU topics and their rates
```

If `check` fails, the image is not ready: stop here and send Sahil the last 50 lines. If a sensor row
is red, the drivers are not running or use other DDS settings; export the same `ROS_DOMAIN_ID` and
`RMW_IMPLEMENTATION` as the drivers before step 4. If the lidar topic is not `/scan_cloud`, set
`CLOUD_TOPIC`.

## 4. Start (on the Jetson)

```bash
export MISSION=B2-LIVE-$(date +%m%d-%H%M) SITE=ctrl-hall
# optional: keep a bag of the run for step 7. About 7 GB a minute: check `df -h` first.
export RELAY_EXTRA="--record /ultron/runs/robot/bags"
scripts/robot.sh up manual
scripts/robot.sh status          # processes up, topic rates not zero, dashboard answering
scripts/robot.sh logs pipeline -f
```

Healthy start: `status` shows dashboard, bridge, relay and pipeline running and non-zero rates on the
camera and `/scan_cloud`; the pipeline log prints `look` events a few times a second. If the
launcher log says "no OPENAI_API_KEY: pipeline NOT started", the `.env` from step 2 is missing.

## 5. Watch from the laptop

```bash
ssh -N -L 8011:localhost:8000 USER@ROBOT        # then open http://localhost:8011
```

- **Roboter**: the live camera. If it stays empty, the relay is not receiving frames: `scripts/robot.sh logs relay`.
- **Plan**: the robot's trail. In `manual` it starts at the robot's start point (lidar odometry); `map` adds the SLAM map.
- **Leitern**: a ladder appears after it has been read. Its page has the verdict, the photos and the report PDF.
- **Verlauf**: this round once it has ended.

## 6. Drive for evidence, then finish

The recording of 28 Nov was inspected with 36 focused model requests and not one form row could be
closed, because no component was ever fully in view. The same camera is on the robot today
(1280 × 720), so how the operator drives decides the result:

1. Approach each ladder to about 1.5 m and **stop for two seconds** before moving on. Frames taken
   while turning are blurred.
2. Go round it: at least the two climbing sides and one side view. The other side of every rail and
   rung end is what was missing.
3. Keep the **feet** in the picture on one pass and the **top hinge** on another. From 1.5 m the head
   camera cuts off the top of a tall ladder: step back to 3 m once for the whole ladder.
4. Bring the camera to about 0.4 m from the **label and inspection sticker**, square on, and hold.
   From further away the sticker is unreadable.
5. Walk away at least 3.5 m and keep the ladder out of view for 6 s. That is what tells the pipeline
   the ladder is done and starts its read. Wait for it to appear under "Leitern" before the next one
   if you want to see the result arrive.
6. A ladder lying on the floor was not detected on the recording. Include one deliberately and note
   whether it is found.

To finish: wait until every ladder you care about shows under "Leitern", download the report PDFs,
then

```bash
scripts/robot.sh down
```

How the container closes a mission and reads the ladders still open at that moment has not been
checked from this branch; ask Sahil, and do not rely on `down` to trigger those reads.

Copy the results to the laptop: `scp -r USER@ROBOT:site-safety-patrol/runs/robot runs/robot-$(date +%m%d-%H%M)`.

## 7. Afterwards: crop-based inspection of the recorded run (optional)

With the bag from `RELAY_EXTRA="--record ..."` on the laptop, the component inspection can be run on
it as on the 28 Nov recording. It needs a catalog of reviewed viewpoints and regions drawn by a
person; the workflow, commands and limits are in `docs/ASSESSMENT_RUNBOOK.md`, section "Component
inspection of a recorded patrol". Nine requests per ladder; the result goes to a dashboard as its own
mission, with the per-row observations in the report PDF.

## Test record: fill in on the day

| | |
|---|---|
| Date, operator, people present | |
| Commit on the Jetson (`git log --oneline -1`) | |
| `scripts/robot.sh check` | pass / fail |
| Sensor table (`scripts/b2.sh check`) | |
| `ROS_DOMAIN_ID`, `RMW_IMPLEMENTATION` used | |
| Mission id | |
| Live camera on the dashboard | yes / no, delay in seconds |
| Ladders in the room / found / read while walking | |
| Lying ladder found | yes / no |
| False objects | |
| Report PDFs downloaded | |
| Bag recorded (path, size) | |
| What went wrong | |

## Not verified from this branch

- The Jetson image: `docker-deploy/README.md` says the full Jetson build had not been run as of
  2026-11-29. Whether it is built and passes `check` now is for Sahil to confirm.
- The robot's DDS settings, the NVIDIA container runtime on the Orin, and memory with YOLOE running.
- `scripts/robot.sh` on this branch after the merge: the conflict in `scripts/robot.sh` was resolved
  to docker-deploy's version (a forwarder); nothing was started with it here.
- `ultron.pipeline online` with a real vision model on this laptop (step 1 is that test).
- Anything involving motion. It is out of scope.

## If something fails

`docs/ROBOT_CONTAINER.md`, section "Troubleshooting", covers: no messages on the sensor topics,
topics listed but no data (shared memory between host and container), pipeline not started, and the
dashboard unreachable from the laptop.
