# Online patrol (`python -m ultron.pipeline online`)

`patrol` surveys first and inspects after the stream ends. `online` reads each object while the
robot walks on: one ladder's form is filled by the vision model in the background while the robot
already collects the next one.

```
frame ─▶ survey (detect, lift, object map, keyframes)            main thread, every frame
           │ object_found                     lidar candidate (optional) ─▶ "look there"
           ▼
         COLLECTING ──▶ object check (vision model, early, quick: confirm / relabel / reject)
           │
           │ done with it when: all views it needs | left behind (unseen 6 s and 3.5 m away)
           │                    | time budget (120 s) | operator types n
           ▼
         READING  (worker thread: form reader on frames copied into memory)
           ▼
         DONE ─ sheet / checklist saved, dashboard told
           │ robot comes back with views it lacked at the first read
           └──▶ COLLECTING again (at most --max-reads reads)
```

- **Only model calls run on the worker.** Every write to the object map, the keyframes and the
  ladder store stays on the main thread, so the survey code is unchanged. The worker serves object
  checks before form reads.
- **When the robot is done with an object, and which comes next, is decided by geometry and time.**
  The model's check can drop an object from the queue (rejected) or rename it (relabelled), as it
  does offline; form answers steer nothing. The focus is the nearest object still collecting. Its next missing view is announced as a `focus` event. With
  `--navigator dashboard|contract` it is also sent as a goal, off-thread, so frames keep flowing
  while the robot walks.
- **A second read never clears the first.** The worse status stays, earlier results are kept in
  `result["earlier"]`, and the ladder sheet keeps every inspection with its own evidence.
- **Leftovers are handled as before.** When the stream ends, the ordinary inspection settles the
  survey (merges fragments, judges missing objects) and reads whatever was not read online. That
  covers objects that stood beside one of their kind, which are only announced at settle.
- **Events.** New events are `object_ready` (why it was flushed and which views it lacked),
  `object_reopened`, `focus`, `candidate`, `candidate_explained` and `candidate_dismissed`. All of
  them are forwarded to the dashboard event list.

## Run it

```bash
export OPENAI_API_KEY=ollama OPENAI_BASE_URL=http://localhost:11434/v1
export ULTRON_VLM_MODEL=qwen3-vl:8b-instruct ULTRON_TRIAGE_MODEL=qwen3-vl:8b-instruct

# simulated patrol at recorded pace, lidar candidates on
python -m ultron.pipeline online --source sim:~/data/sim_hall/patrol_A_south,rate=5,depth=noisy,lidar=1 \
    --calibration sim:~/data/sim_hall/patrol_A_south --detector yolo --interval 0 --realtime \
    --candidates lidar --floor 0 --data runs/online-simA --mission SIM-A

# hall recording (lidar=1 and --candidates lidar: candidates from its scans)
python -m ultron.pipeline online --source bag:BAG,rate=8,lidar=1 --calibration bag:BAG --detector yolo --interval 0 \
    --realtime --candidates lidar

# robot: a person drives (teleop), follows the focus events and types n + Enter when done with one
python -m ultron.pipeline online --source relay:5600 --detector yolo --interval 0 --navigator operator \
    --dashboard http://127.0.0.1:8010 --mission HALL-ONLINE
```

Tuning: `--leave-seconds`, `--leave-distance`, `--budget-seconds`. `--max-reads 2` reads an object
again when the robot comes back with views it lacked. It is off by default because the dashboard
takes one ladder verdict per mission (HTTP 409 for the second): a re-read ladder is in its local
sheet only.

## Discovery from the lidar

`discover.LidarCandidates` looks at the cloud (map frame, z up) about once a second:
1. Keep points 0.3–2.8 m above the floor and 1–6 m from the robot.
2. Bin them on a 20 cm grid and find connected blobs.
3. Keep blobs whose longest side from above is 0.2–1.8 m and that reach at least 1 m high.

Walls, containers and fences are larger than that, so they are dropped. A candidate that shows up
in two clouds counts. An object found within 1.5 m explains it. If the camera looks at it from
1–5 m in five looks (at least 1 s apart) and finds nothing, it is dismissed for this patrol. While no object is collecting, the nearest
open candidate becomes a look goal: stand 2.5 m away and face it.

**Lying ladders** (on by default, `lying=False` turns it off). Points 4–25 cm above the local floor
(estimated per 1 m tile, as odometry tilts the floor) are kept over clouds in a map grid, with
every cell that ever had a taller return. A cell counts when a quarter of its near-floor returns
are raised and nothing taller stands on or beside it; joined blobs 1–6 m long and at most 0.9 m
wide are candidates with `.lying` True. One sweep hits a ladder pointing away only where its floor
rings cross it (2–5 m out they lie 0.3–1.3 m apart): walking on fills the gaps. The B2's lidar sees
the floor densely (hall recording: floor returns from 0.6 m to 8 m and beyond, field of view -53
to +15 degrees), but no recording has a lying ladder in it. `online.py` treats a lying candidate
like any other (a look goal), and nothing sends it to the navigation stack as an obstacle yet.

**Reach.** 6 m by default (10 m before): it covers a 10 x 8 m room from its middle, and on the
hall recording it halves the unexplained candidates (below) without losing a ladder.

**Hall recording** (`bag:...,lidar=1`: each frame carries the latest scan, moved into the odometry
frame with that scan's own pose), scored against the 5 objects of the survey:

| Reach | Free-standing ladders with a candidate within 0.25 m | Unexplained upright candidates (seen in 2+ clouds) | Unexplained lying |
|---|---|---|---|
| 10 m | 2 of 2 | 50 (34 more than 4 m from the route) | 14 |
| 6 m | 2 of 2 | 23 | 12 |

The three wall-mounted objects (extinguisher, alarm box, hose cabinet) cannot pass the upright
test (the extinguisher is 0.5 m tall; the others join the wall's blob). They still have candidates
within 0.2-0.4 m at 6 m, which are neighbours: a 1 m tall bin beside the extinguisher, something
upright beside the alarm box and the cabinet. In `online.py` such a neighbour is "explained" by
the object, which is right for the patrol but is not recall of those kinds.

The hall is open on one side with people, booths and chairs, which make most of the unexplained
candidates; the lying ones include the edges of a low paving platform, which the camera also
boxed as "ladder lying on the floor" at 0.11–0.28. A few candidates lie beyond the hall's west and
south walls (3 at 6 m, 5 at 10 m: the lidar sees through the interior window and doors). They stay
candidates, but with a no-cross line across the door every look at them lies beyond it, so the gate
has no goal for them and they never pause the explorer. The wall-mounted kinds (alarm box, hose cabinet, extinguisher) join the wall's
blob by design: the candidates that explain them may be a neighbour's (the leaning ladder stands
1.2 m from the hose cabinet).

`online --candidates lidar` on the hall recording at recorded pace (rate 8): the same 5 objects as
without candidates, 33 candidates counted, 8 explained by the 5 objects (each object explains at
least one), 4 dismissed by looking, the rest left open (a replay cannot walk to them).

Simulated patrol A (sim evidence), at 10 m and before lying candidates: all 11 ladders the route
passes within 8 m found, including the five leaning on containers, and 12 candidates with no ladder
within 1.2 m. With lying candidates on: 33 such candidates at 10 m, 26 at 6 m (the yard has pallets
and other low things; its three lying ladders are never nearer than 13 m), and 9 of the 11 ladders
at 6 m (the two missed stand 6–8 m from the route).

**On the robot**: the relay still has to forward the cloud with the frame, transformed to `map`
with TF (`map ← lidar`); recordings now carry it (`bag:...,lidar=1`). The floor height is
estimated per cloud unless `--floor` is set.

Do not put the cloud in `frame.points`: `lift.py` then ranges detections from the lidar instead
of the depth image. The attribute is `frame.cloud`.

## Exploration, goals and where the robot may go

Contract: [EXPLORATION_CONTRACT.md](EXPLORATION_CONTRACT.md).

**Explorer: m-explore-ros2 (`explore_lite`), not our own.**
- It is a frontier explorer built on Nav2's costmap, and the dashboard already plans for it. It
  answers the question "where is unmapped space".
- `LidarCandidates` answers a different one: "what nearby is worth a look". It proposes looks at
  things already in sensor range, so the two work together.
- Frontier exploration has no boundary of its own (no polygon parameter in its documented
  options). Through a door or a window it sees "free" space and would chase it. So it reads
  `/map_fenced`, the SLAM map with the operator's no-cross lines drawn in as walls: its frontier
  search starts at the robot and never gets past a closed line.
- Nav2 has never run on the B2, so the demo depends on neither. The ladder is: explore, then
  manual dashboard goals, then teleop. `online` behaves the same at every rung.

**What the pipeline does while exploring** (`--navigator dashboard`):
1. When an object found is within 4 m and the gate has a goal for a view it still lacks, the
   pipeline pauses the explorer through the dashboard. Nearby objects are batched into the same
   pause.
2. While paused it sends view goals and renews the lease.
3. It resumes the explorer when the views are in, no reachable view is left, or 90 s
   (`--pause-cap`) have passed. Each object pauses the explorer once per patrol.
4. Resume also happens on Ctrl-C, on an error, and at the end of the stream. If the pipeline dies,
   the dashboard resumes on its own when the lease runs out.

**One owner of Nav2: operator first.**
- An operator goal underway is never replaced; the pipeline waits until it ends, plus 10 s.
- A goal refused because the explorer drives, or because there is no navigation, is held and
  retried. It is not counted against the place.
- Only a goal Nav2 failed, or one reached without the view, marks that side as tried.

**Goal gate** (`gate.py`, used by `online`, `patrol` and `inspect`). A goal goes out only if:
- it is not on a no-cross line (`--fence FILE` or the dashboard's, re-read every 5 s), by the clearance;
- it is known free in the dashboard's latest map and reachable from the robot through free space,
  with every line cut in as a wall;
- it is clear of every known object's footprint, a ladder lying on the floor included.

Where the middle of a view's distance range is not standable (tight room), the view is placed
nearer or farther. Objects are never dropped for lying beyond a line; one whose views all lie beyond
it is let go at once ("no reachable view").

**Done with an object** also when its views have not grown for 20 s (`--stall-seconds`), or when
no reachable view is left. In a tight room the robot may never get 3.5 m away from an object, so
"left behind" alone would not fire.

**Known footprints go to the navigation stack** through the dashboard (`/api/obstacles`), for an
obstacle layer. That layer is what keeps Nav2's own paths, and the explorer's, off a ladder on the
floor. The pipeline's gate only covers its own goals. **Not configured in the navigation stack yet.**

## Tested

These runs used YOLOE and Qwen3-VL 8B through Ollama on the RTX 5090 workstation, replayed with
`--realtime`.

**Simulated patrol A** (86 s, sim evidence, lidar candidates on; before reach 6 m and lying candidates):
- 14 ladders found. All 9 with usable keyframes were read online; the other 5 were only ever seen
  beyond 4.5 m and have no keyframes, the same as offline.
- The first sheet arrived 19 s into the patrol. Five sheets came in during the walk; the last four
  were drained after the stream ended.
- One ladder was reopened and read a second time with an extra side.
- 17 lidar candidates counted: 14 explained by detected ladders, 2 dismissed by looking, 1 left open.

**Hall recording** (36 s, real B2 data, no lidar candidates):
- The same 5 objects as offline.
- The fire extinguisher, alarm box and both ladders were flushed as the robot passed them; the
  extinguisher's and alarm box's checklists were back during the walk.
- The extinguisher was reopened once (another side).
- The ladder sheets and the hose cabinet were done just after the stream ended.

**Against the offline `patrol` on the hall recording:** the form reader saw the same number of frames
per object (ladders 6 and 2, extinguisher 3, cabinet 2). Ladder coverage was 0.33 vs 0.22 and
0.22 vs 0.25, which is within the model's run-to-run spread, and the checklists came out the same.
The same run with `--dashboard` delivered the `FOCUS`, `OBJECT_READY` and `OBJECT_REOPENED` events,
both ladder inspections and all four checklists.

The cost of reading early: an object flushed when the robot leaves keeps the frames it had then.
In the sim yard one ladder was read from 2 frames at coverage 0.0. Seen better later, it is read
again only with `--max-reads 2`.

Unit tests: `tests/test_pipeline_online.py`. A gated reader proves the survey keeps finding and
collecting the next ladder while the first is being read. The other tests cover reject before
read, reopen, off-thread view goals, and candidate explained or dismissed.

**Hall recording, everything on** (after merging the gate, lying ladders, the glass guard and lidar
from the bag; `bag:...,lidar=1 --candidates lidar --realtime`, 2026-11-28): the same 5 objects as
before, all confirmed by the object check, 4 read during the walk. 33 lidar candidates: 8 explained
by objects, 4 dismissed by looking. No detection doubted as glass, no errors.

**Reflections in glass (demo-room photos, phone camera, 2026-11-28).** The room's glass wall
mirrors its ladders. The object check now counts "a reflection or mirror image in a window or
glass" as none. Qwen3-VL 8B on six hand-cut crops:
- the three reflected A-frames were answered none ("Reflection of ladder in glass window");
- the real A-frame, the wooden ladder lying on the carpet and the stepladder were all answered
  ladder.

A rejected reflection keeps collecting its later sightings as a rejected object, so it costs one
check, not one per pass. Together with the depth checks (`lift.doubt`) this is the defence against
reflections; the no-cross lines keep the robot from driving at them, but do not filter objects. Not yet seen through the B2's own camera and depth.

## Not verified

- Never run on the robot or with Nav2. The driving rules (gate, operator first, pause lease, crash
  resume) are tested against a fake dashboard that follows the contract and against the real
  dashboard app with a stand-in bridge (`tests/test_pipeline_drive.py`). The bridge is tested
  against a fake explorer and a fake Nav2 (`scripts/b2_standin/explore_check.sh`).
- Lidar candidates on real data: one hall recording only. Lying-ladder candidates have never seen a
  real lying ladder (rendered sweeps only).
- A form read takes 10–40 s with Qwen3-VL 8B (eight section calls per ladder). In the sim yard the
  robot finds ladders faster than they are read, so the reader falls behind. The robot never waits
  for it, and what is left is read when the stream ends.


## Step-by-step demo run

Moved from the README.


**On the robot, all in one container:** `export OPENAI_API_KEY=sk-...`, then `scripts/robot.sh up map`.
- `manual` (default): dashboard, relay and pipeline.
- `map`: adds SLAM.
- `auto`: adds Nav2 and exploration.
- Also: `status`, `logs NAME`, `down`; build once with `scripts/robot.sh build`.

[ROBOT_CONTAINER.md](ROBOT_CONTAINER.md) explains the modes, the Jetson build and troubleshooting.
The steps below run the same pieces by hand.

No `PYTHONPATH=src` anywhere: it replaces the PYTHONPATH that sourcing ROS 2 sets, and ROS imports
break. `pip install -e .` makes `ultron` importable from any folder, and the two ROS scripts find
`src/` on their own. If you must set it by hand, append: `export PYTHONPATH="$PWD/src${PYTHONPATH:+:$PYTHONPATH}"`.

### Setup and run

**Once, on the pipeline machine (GPU):**
```bash
git pull
python3 -m venv .venv && source .venv/bin/activate
pip install -U pip && pip install -e '.[protocol,dashboard,bags,detector]'
```

**Each run**, in this order (`ROBOT` and `GPU` are the two machines' addresses; one machine can be both):

1. **Robot:** SLAM (`/map`, TF `map -> base_link`) and Nav2 up, as the autonomy team starts them.
2. **Dashboard + ROS bridge** (any machine on the robot's ROS network, ROS 2 sourced, needs the `.venv` above):
   ```bash
   scripts/dashboard.sh live --lan            # http://ROBOT:8000; goals, exploration, map, pose
   ```
3. **Camera relay on the robot** (ROS 2 sourced; subscribes only, never commands):
   ```bash
   python3 scripts/ros_relay.py --to GPU:5600
   ```
4. **Pipeline on the GPU machine:**
   ```bash
   source .venv/bin/activate
   export OPENAI_API_KEY=sk-...                # models and settings come from config/vlm.env
   python -m ultron.protocol check             # two "OK: gpt-6.1-terra ..." lines, a few seconds each
   python -m ultron.pipeline online --source relay:5600 --detector yolo --interval 0 \
       --navigator dashboard --dashboard http://ROBOT:8000 --candidates lidar \
       --mission DEMO-1 --site demo-site
   ```
5. **On the dashboard** (Robot tab, *Control the robot*; you draw on the site plan):
   - **Block an area** (DE *Bereich sperren*), a no-cross line: click across the door, overshooting into both walls; double-click to finish.
     Also along any floor-to-ceiling glass. No orange ring at an end means it reaches a wall.
   - **Let it look around** (DE *Umschauen lassen*) starts exploration. The pipeline pauses the explorer at each object, collects its views and
     resumes it. Ladders, sheets and photos appear on the dashboard as they are read.

**When something goes wrong:**
- **Exploration fails:** press **Send the robot somewhere** (DE *Roboter irgendwohin schicken*) and click a spot on the plan (Nav2 drives there; goals may cross a line).
  If Nav2 is down, drive by teleop: the pipeline still maps and reads whatever the camera sees.
- **No internet for OpenAI:** add `--base-url http://localhost:11434/v1 --model qwen3-vl:8b-instruct --triage-model qwen3-vl:8b-instruct`
  to the pipeline (a local Ollama).
- **Ctrl-C the pipeline** once: it stops driving, resumes the explorer and reads what is left.
- **Dashboard from a laptop:** `ssh -L 8011:localhost:8000 USER@ROBOT`, then open http://localhost:8011.

Details: [EXPLORATION_CONTRACT.md](EXPLORATION_CONTRACT.md) (who drives, no-cross lines).

> **Om's B2 ROS 2 stack (`ros2_ws/`)** is a separate, switchable stack (MOLA-LO/KISS-ICP odometry, slam_toolbox, Nav2, ladder perception) for simulation and bag replay; see [B2_STACK_HANDOFF.md](B2_STACK_HANDOFF.md). Its full autonomous simulation gate remains incomplete and it is not hardware-ready. The robot demo above uses the team stack.

A Unitree B2 walks a construction site, finds every ladder and the fire and first-aid equipment, and fills in nesseler's checklists with a photo as evidence for each point. Results arrive on a live dashboard while the robot is still walking.

```
robot (ROS 2)                     GPU machine                            anywhere
scripts/ros_relay.py ──TCP──▶ python -m ultron.pipeline patrol ──HTTP──▶ python -m ultron.dashboard
 camera, depth, pose,           survey → check → inspect                  mission, live view,
 lidar if there is no pose      (detector + vision model)                 checklist records, events
```

1. **Survey.** An open-vocabulary detector (YOLOE) finds ladders, fire extinguishers, hose cabinets, alarm boxes and first-aid kits in the camera stream. Depth and the robot's pose place each one in the map; tracking keeps one object from becoming several. The best frames per object and viewing side are kept.
2. **Check.** A vision-language model looks at each object once and confirms, corrects or rejects what the detector called it.
3. **Inspect.** For each object the pipeline works out which views its form still lacks, asks navigation for them, and reads the form: nesseler's 23-row ladder Kontrollblatt, or the fire and first-aid rows of their site checklist.
4. **Report.** Records, evidence photos and events go to the dashboard, which exports nesseler's original form as a PDF.

A form row is only filled when the cited photo resolves enough detail to show it: a model cannot report "no cracks" from across the room. Function checks (does the spreader lock, are the hinges greased) always stay with a person, and every result is a proposal for a qualified inspector to countersign. **Nothing here is a safe-to-use certificate.**

![ULTRON B2 patrol preview](images/ultron-patrol.gif)

*The preview shows the simulation described in the second half of this page.*

## Minimal manual run


```bash
python -m venv .venv && source .venv/bin/activate
pip install -e '.[protocol,dashboard,bags,detector]'      # GPU machine
export OPENAI_API_KEY=ollama OPENAI_BASE_URL=http://HOST:11434/v1          # any OpenAI-compatible vision model
export ULTRON_VLM_MODEL=qwen3-vl:8b-instruct ULTRON_TRIAGE_MODEL=qwen3-vl:8b-instruct

python -m ultron.dashboard --port 8010 &
python -m ultron.pipeline patrol --source relay:5600 --detector yolo --interval 0 \
    --mission HALL-1 --site my-site --dashboard http://127.0.0.1:8010
```

On the robot, in a shell with ROS 2 sourced (needs only `rclpy`, `tf2_ros`, `numpy`; it subscribes and never commands):

```bash
python3 scripts/ros_relay.py --to GPU_MACHINE:5600
```

Without a robot, run the same pipeline on a recorded bag: `--source bag:PATH,rate=8 --calibration bag:PATH`. Press Ctrl-C once to end the survey and start the inspection. `--navigator` chooses how missing views are reached: `passive` (not at all), `operator` (a person drives), `dashboard` (goal through the dashboard bridge to Nav2) or `contract` (the `ultron.autonomy` navigation contract with `--map DIR`). Only `passive` has been exercised.
