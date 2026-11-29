# Robot bring-up from the laptop (`scripts/robot`)

One command on the laptop starts the patrol on the B2's computer in containers and brings the
dashboard to the laptop's browser. Nothing is installed on the robot's host, no `.bashrc`, venv or
conda environment there is used, and nothing of ours lives outside `~/ultron-robot` and docker
objects named `ultron*`.

```
laptop                                   B2 computer (Jetson AGX Orin, shared account)
scripts/robot ──one SSH connection──▶    ~/ultron-robot/app      this working tree (copied, not a git checkout)
browser ◀──tunnel 127.0.0.1:8010──       dashboard ◀─HTTP─ pipeline ◀─TCP 5600─ relay ◀─DDS─ host sensor drivers
```

**Perception only.** The relay subscribes. The pipeline runs with `--navigator passive`, the
dashboard without `--goals` and without its ROS bridge, and `scripts/b2_motion_bridge.py` is not
started. Nothing here can send a goal or a velocity. The robot is driven by its operator. Connecting
to the robot's computer still needs the operator's go-ahead on the day
([SIM_TO_HARDWARE.md](SIM_TO_HARDWARE.md)).

## First time

```bash
cp deploy/robot/robot.env.example deploy/robot/robot.env   # git-ignored; set OPENAI_API_KEY
scripts/robot doctor       # can this laptop reach the robot, and still the internet?
scripts/robot key          # in your own terminal: installs ~/.ssh/ultron_b2.pub, asks the robot's password once
scripts/robot              # the control panel
```

The robot is the ssh host `b2` (`~/.ssh/config`: `icom@192.168.123.222`, key `~/.ssh/ultron_b2`),
reachable on the robot's own network. A laptop has one WiFi radio: on the robot's WiFi it is off
eduroam, and without another uplink (cable, phone tethering) it has no internet, so Claude Code
cannot help from it. `scripts/robot doctor` shows which interface leads to the robot and whether
the internet still answers. With two interfaces the robot's `192.168.123.x` goes over the robot
network by itself; nothing needs to be re-routed.

## The control panel

`scripts/robot` without arguments, in a terminal:

```
 ULTRON · B2 control panel    01:27:24 as kaan
  robot       b2 — connected
  mission     HALL-1129-012606   mode patrol   detector yolo   image gpu
  dashboard   ● running    pipeline  ● running    relay  ● running
  relay says  sent 87 frames, pose from TF: no (forwarding lidar)
  code there  c638a26-dirty robot/bringup 2026-11-29 01:25:59 by claude
  browser     http://127.0.0.1:8010
  last        01:25:59 claude: start patrol

  WATCH — the operator drives, we only look
    [p] start PATROL  survey now, inspect after      [o] start ONLINE  read objects while walking
    [f] finish survey → inspect what was found       [x] STOP everything of ours
  LOOK
    [s] status + last log lines   [l] pipeline log   [r] relay log   [d] dashboard log
    [c] sensor check (camera → relay)   [m] machine survey (memory, containers, processes)
    [b] open dashboard in the browser   [g] get results to this laptop   [D] doctor
  DRIVE — the robot moves by itself
    [e] explore   LOCKED  robot drives itself: simulation only, not on this robot
  [q] quit (nothing on the robot stops)
```

One key per action; anything that ends a running mission asks `y/N` first. It refreshes every
5 seconds. Every key runs the subcommand shown below, so the panel and the subcommands are the same
thing.

**Several people at once.** The panel holds nothing open: each action is its own short SSH session
over the shared connection, and the state it shows is read from the robot. Two terminals (yours and
Claude Code's) therefore see the same thing and do not block each other. A start, stop or finish
takes a lock on the robot; a second one meanwhile is refused with who holds it
(`busy: kaan is running 'start online' since 01:27:28`). The `last` line shows who did what
(`ROBOT_ACTOR=name scripts/robot ...` sets the name; default: your login).

## Commands

| | |
|---|---|
| `scripts/robot up [patrol\|online] [--detector yolo\|vlm] [--cpu] [--rebuild]` | copy the working tree (uncommitted changes included), build if dependencies changed, restart the three containers with a new mission id, open the dashboard |
| `scripts/robot status` / `brief` | containers, whether the detector has the GPU, last log lines / the panel's state as text |
| `scripts/robot logs -f pipeline` | follow one service (`dashboard`, `pipeline`, `relay`) |
| `scripts/robot check` | camera frames per second reaching the relay container, per DDS setting |
| `scripts/robot finish` | stop the relay: the stream ends, the pipeline inspects what it found and exits |
| `scripts/robot down` | stop and remove our containers |
| `scripts/robot fetch` | copy missions, object maps and the dashboard database to `runs/robot/<time>/` |
| `scripts/robot survey` | read-only report: memory, tegrastats, all containers, top processes, leftover ULTRON processes, ports |
| `scripts/robot kill [--force] PID...` | SIGTERM host processes there |
| `scripts/robot stop-container NAME...` | `docker stop` (not removed; `docker start NAME` undoes it) |
| `scripts/robot ssh [COMMAND...]` | a shell or one command on the robot over the same connection |
| `scripts/robot key` / `connect` / `disconnect` / `doctor` / `open` / `sync` | connection and laptop-side helpers |

`kill` refuses the sensor drivers the relay reads (RealSense, RoboSense, Xsens and their launch),
anything that looks like robot control (`unitree`, `sport`, `motion`, `nav2`, `teleop`, ...) and
system services. `--force` overrides that and escalates to SIGKILL; a robot standing on a
controller you kill may drop. The account is shared: other teams' processes are theirs, so look at
`survey` and ask before stopping what you do not recognise.

## How it stays out of the shared account's mess

- **No host Python.** Dependencies are in two images: `ultron-app` (Ultralytics' Jetson image for
  JetPack 6, `ultralytics/ultralytics:8.4.220-jetson-jetpack6`, itself NVIDIA's
  `l4t-jetpack:r36.4.0` with PyTorch 2.10 for the Orin's GPU, plus the `protocol`, `dashboard`,
  `bags` and `detector` extras of `pyproject.toml`) and `ultron-relay` (`ros:humble-ros-base`).
  The code is mounted read-only from `~/ultron-robot/app`.
- **No rebuild for code changes.** An image is rebuilt only when its Dockerfile or `pyproject.toml`
  changed (a hash kept as an image label). Builds run detached on the robot: if the WiFi drops,
  `scripts/robot up` again follows the same build.
- **The key is not stored on the robot.** It stays in `deploy/robot/robot.env` on the laptop and is
  sent over SSH (on stdin, not on a command line) at every start. On the robot it exists only in
  the pipeline container's environment while that runs; `~/ultron-robot/state/run.env` keeps the
  other settings. People on the shared account can still read it from the running container
  (`docker inspect`): use a limited key and revoke it afterwards.
- **Ports are never assumed free.** On the robot the dashboard and relay take the configured port
  or the next free one of the 20 above it, and say who held the configured one. On the laptop the
  tunnel does the same and is re-pointed when the robot's port changes.
- **The relay measures how to reach the drivers.** The drivers run on the host, started by someone
  else. The relay measures the camera frames per second it receives with CycloneDDS, with Fast DDS
  over shared memory and with Fast DDS over UDP, in that order, and uses the first that delivers 8
  per second, else the best. If none delivers it says so and keeps trying, so it starts by itself
  once the drivers are up. It never starts or stops a driver.

## Driving modes, and the controller

The organisers' rule is that the B2's own controller must take precedence over anything autonomous.
The repository has the software half of that in `scripts/b2_motion_bridge.py`: it stands down the
moment a stick or key of the remote is used, pauses the dashboard's exploration "by operator" and
cancels Nav2's goals. It has **never run on the robot**, and whether the B2's firmware itself lets
the remote override is unknown until the ten supervised steps of
[FIRST_MOTION.md](FIRST_MOTION.md) have passed. Exploration also needs the SLAM/Nav2/`explore_lite`
stack, which is not installed on the robot and not part of this bring-up. **Team decision (2026-11-29): exploration is shown in simulation only.** There was not enough time
with the robot to run that checklist, so the robot does not drive by itself at this event, and the
panel's `e explore` is locked and says so. What works today is rung 3 of the fallback
ladder in [EXPLORATION_CONTRACT.md](EXPLORATION_CONTRACT.md): the operator drives, the pipeline
watches, in `patrol` or `online` mode.

## When something fails

| Symptom | What to do |
|---|---|
| the GPU image fails to build or start | `scripts/robot up --cpu` (Ubuntu base, CPU PyTorch: slower detector, same pipeline); the build log is `~/ultron-robot/state/build-dashboard.log` |
| `status` says CUDA NOT available | the GPU image runs but without the GPU; check `scripts/robot survey` for who holds the memory, then `up` again |
| relay: `no camera frames` | the drivers are not running or use another domain: `scripts/robot check`, set `ROS_DOMAIN_ID` in `robot.env` |
| `busy: ... is running ...` | someone else's start or stop is underway; wait for it |
| pipeline log shows HTTP 401 from the model | wrong or revoked `OPENAI_API_KEY` |
| `scripts/robot doctor`: SSH port not reachable | this laptop is not on the robot's network |

## Verified, and not

**Rehearsed end to end on 2026-11-29** against a Linux arm64 VM standing in for the Jetson
([standin/README.md](../deploy/robot/standin/README.md)), over real SSH with the real images:

- both images build (the app image on the real Jetson base: PyTorch 2.10.0, ultralytics 8.4.220,
  numpy 1.26.4, every import passes);
- `up` copies the tree, builds, starts the three containers and tunnels the dashboard; a taken
  local port was detected and the next one used;
- stand-in drivers → relay → pipeline → dashboard: frames arrived, the detector ran (on the CPU),
  the mission showed as `RUNNING` in the dashboard through the tunnel;
- DDS: with Fast DDS drivers, CycloneDDS lost the large colour images and shared memory failed for
  another user or without host IPC; with CycloneDDS drivers, CycloneDDS was best. The relay picked
  a working setting every time;
- `patrol` and `online`, `finish`, `fetch`, `down`, `survey`, `check`, `kill` refusals, the lock
  between two callers, and no file on the "robot" containing the key.

**Not verifiable without the robot:** the Orin's GPU inside the container (`--runtime nvidia`),
the real drivers' DDS behaviour, a real model key, and the network between laptop and robot.
Allow twenty minutes for the first `up` there (7.7 GB base image, 23 GB unpacked).
