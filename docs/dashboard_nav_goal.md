# Dashboard navigation in the simulator

## Watch the map while it is being built

The dashboard can display slam_toolbox's current `/map` and fresh
`map -> base_link` estimates as the simulator maps. This mode streams live
occupancy updates and labels the pose `MAPPING_ESTIMATE`.

Start the dashboard on loopback and create a mission for the live pose.

```bash
PYTHONPATH=src .venv-ros/bin/python -m ultron.dashboard --port 8000 \
  --db runs/live-mapping-dashboard.sqlite --media runs/live-mapping-dashboard-media
```

In another terminal, create the dashboard mission and start mapping.

```bash
curl -X POST http://127.0.0.1:8000/api/missions \
  -H 'Content-Type: application/json' -d '{"mission_id":"LIVE-MAP-01","site_id":"sim"}'
scripts/sim-slam.sh map runs/sim-hall-live-map --dashboard-url http://127.0.0.1:8000
```

Open `http://127.0.0.1:8000`. The mapper saves a versioned map at the end of
the survey. This preview is read-only.

## Navigate while mapping

Start the dashboard with `--goals`, build and source the action overlay as
described below, and start the simulator in live navigation mode. This launch
starts SLAM Toolbox in mapping mode. Nav2's global costmap, the dashboard and
the goal checker all subscribe to the same `/map` stream.

```bash
scripts/sim-slam.sh nav runs/live-navigation --live-map --serve-dashboard \
  --dashboard-url http://127.0.0.1:8000
```

Create a mission and publish the simulation operator heartbeat as shown
below. In the dashboard, choose **Set goal** and click and drag on a mapped
free area. The browser submits the mapping session ID, the displayed grid
stamp and the goal coordinates. The goal checker uses its latest grid and
refuses a source grid more than 2.5 simulated seconds old or a revision it
has not received. It rechecks the target footprint while Nav2 runs and
requests cancellation if the map becomes stale or the target is no longer
known and clear. A localization drop also inhibits motion through the gate.

The simulation test starts with an empty map and supplies the operator
heartbeat automatically.

```bash
scripts/sim-slam.sh nav runs/live-navigation-check --live-map \
  --dashboard-url http://127.0.0.1:8000
```

This test exercises navigation through the dashboard HTTP API and ROS 2.
The simulator provides the recorded ground truth used to score arrival.
[Measured results](SAHIL_VALIDATION.md#dashboard-navigation-on-the-live-slam-grid)

### Use the 3D LiDAR backend in MuJoCo

On the `sahil/3d-slam-nav2` branch, install ROS Humble's
`ros-humble-rtabmap-ros` package and build the action overlay described
below. Start a fresh loopback dashboard with `--goals`.

```bash
scripts/sim-slam.sh nav runs/live-3d-navigation-check --live-map-3d \
  --dashboard-url http://127.0.0.1:8000
```

This case uses ICP odometry from the simulated 3D LiDAR. RTAB-Map publishes
the 3D cloud and its 2D occupancy projection. The dashboard, goal checker
and Nav2 use the projection for single-floor navigation. For manual control,
add `--serve-dashboard`, then create a mission and publish the simulator
operator heartbeat as below. The 3D mode defaults to 0.6× simulation speed
and a 0.28 m/s desired controller speed in the simulated hall.

The automated run saves its checked results in `nav_cases.json`, a
`cloud_map.ply` snapshot and the RTAB-Map database. [3D navigation results](SAHIL_VALIDATION.md#3d-lidar-slam-with-dashboard-navigation-in-mujoco)

To watch the interactive run on a desktop, start the dashboard with
`--goals`, source the action overlay, and add the MuJoCo viewer flag.

```bash
scripts/sim-slam.sh nav runs/live-3d-desktop --live-map-3d --serve-dashboard \
  --viewer --dashboard-url http://127.0.0.1:8000
```

In another terminal, open the RViz2 layout for the fused 3D cloud, live
occupancy projection, TF frames and Nav2 path.

```bash
scripts/sim-slam.sh rviz 3d
```

Open the dashboard, create a mission, and start the simulation operator
heartbeat as shown below. Use **Set goal** on the dashboard to send the
same goal to all three views. Press Esc in MuJoCo or Ctrl-C in the navigation
terminal to stop the simulation.

### Relaunch the three-window desktop demo

On the same checkout, run the original local launcher from the repository root when its output folder and mission ID are unused.

```bash
bash runs/live-3d-desktop-01/launch.sh
```

If the original run already exists, use a fresh run folder.

```bash
demo="live-3d-desktop-$(date +%Y%m%d-%H%M%S)"
mkdir -p "runs/$demo"
sed "s/live-3d-desktop-01/$demo/g" runs/live-3d-desktop-01/launch.sh > "runs/$demo/launch.sh"
bash "runs/$demo/launch.sh"
```

Open the [dashboard](http://127.0.0.1:8000), choose **Set goal**, then click and drag on a clear mapped area. Press Ctrl-C in the launch terminal to stop the demo. On a fresh checkout, use the desktop commands above to start the three views separately.

## Navigate on a checked map

The dashboard uploads a saved occupancy map and the simulator's current valid
localization pose. Its goal bridge sends a map-scoped ROS action to the checked
navigation adapter. The adapter verifies the frame, map ID and version, fresh
operator enable, current localization and the target footprint before handing
the goal to Nav2. Nav2 velocities reach the simulated driver through the motion
gate.

```mermaid
flowchart LR
    UI[Dashboard map and HTTP API] --> Bridge[Dashboard bridge]
    Bridge --> Guard[Checked dashboard action]
    Guard --> Nav2
    Nav2 --> Gate[Motion gate]
    Gate --> Driver[Kinematic simulation driver]
    Gate -. optional .-> SDK[Recording SDK stand-in]
    Map[Saved occupancy map] --> Bridge
    Pose[Localization monitor] --> Bridge
    Pose --> Guard
    Pose --> Gate
```

| Call | Purpose |
| --- | --- |
| `POST /api/goal` `{"x": 3.0, "y": 1.0, "yaw": 1.57}` | Send a goal. A new goal replaces and cancels the running one. Returns `201` and the goal with its `seq`. Returns `403` if the dashboard runs without `--goals`. |
| `GET /api/goal` | The current goal and its `status`. |
| `GET /api/stream` | Live events (Server-Sent Events). Each `goal` event carries the new status. |
| `GET /api/map` / `GET /api/map.png` | Occupancy map metadata and image (from the bridge). |
| `POST /api/exploration` `{"action": "start"}` | Exploration: `start`, `pause`, `renew`, `resume`, `finish` (see docs/EXPLORATION_CONTRACT.md). |
| `GET/PUT/DELETE /api/fence`, `GET/PUT /api/obstacles` | No-cross lines exploration never steers past (drawn on the live map); objects Nav2 may not see. |

A goal also takes `"by": "pipeline"` (default `operator`). Every goal is refused with 409 `exploring` while
the explorer drives, and `pausing` while it stops; pause it first. A pipeline goal is refused with
`operator goal underway` while an operator goal runs.
The dashboard has no user authentication. The commands below use loopback
HTTP and the isolated simulation ROS domain. Physical B2 setup and operation
have separate requirements. [Hardware readiness](HARDWARE_READINESS.md)

## Build the action interface

Use a ROS 2 Humble shell with `colcon` and the simulation dependencies installed.

```bash
source /opt/ros/humble/setup.bash
colcon --log-base runs/ros-nav-interfaces/log build \
  --base-paths adapters/ros2/ultron_nav_interfaces \
  --build-base runs/ros-nav-interfaces/build \
  --install-base runs/ros-nav-interfaces/install
source runs/ros-nav-interfaces/install/local_setup.bash
```

Use `scripts/setup-ros-venv.sh` for the ROS virtual environment. The dashboard
process needs the `dashboard` extra. The build output stays under `runs/`.

## Run the simulator and dashboard

In terminal 1, start a dashboard with goals enabled.

```bash
PYTHONPATH=src .venv-ros/bin/python -m ultron.dashboard --goals --port 8000 \
  --db runs/nav-dashboard.sqlite --media runs/nav-dashboard-media
```

In terminal 2, source the action overlay and load a map from the simulation.
If needed, first create one with `scripts/sim-slam.sh map runs/sim-hall-map`.
For an existing map, pass its mapping-run folder to `--map`.

- Unit tests: `tests/test_dashboard.py` (goal and map endpoints) and `tests/test_ros_link.py` (map conversion, stream parsing).
- A teammate reported a ROS 2 Jazzy test against a stand-in
  `navigate_to_pose` server: map and pose reached the dashboard, success and
  cancellation were observed, and no server yielded failure. The exact
  network isolation and reproduction were not independently verified here.
- `scripts/b2_standin/explore_check.sh`: the bridge against `fake_nav2.py` (stand-in NavigateToPose
  server and `/map`) and `fake_explore.py` (stand-in explorer) in a Jazzy container with the network off:
  manual goals, start / pause / pipeline goal / resume / finish, operator takeover, lease expiry, fence and
  obstacle topics, explorer crash, bridge restart, Nav2 absent; with and without `explore_lite_msgs`.
- **Not yet checked:** real Nav2 with SLAM, real explore_lite, ROS Humble, and the B2's real base frame name.
```bash
source /opt/ros/humble/setup.bash
source runs/ros-nav-interfaces/install/local_setup.bash
scripts/sim-slam.sh nav runs/nav-dashboard-live --map runs/sim-hall-map \
  --serve-dashboard --dashboard-url http://127.0.0.1:8000
```

Start a dashboard mission so the live page shows the robot pose.

```bash
curl -X POST http://127.0.0.1:8000/api/missions \
  -H 'Content-Type: application/json' -d '{"mission_id":"NAV-01","site_id":"sim"}'
```

In a third terminal, publish the simulation operator heartbeat while you
intend to allow command dispatch. Ctrl-C stops the heartbeat, and the gate
inhibits command forwarding when it expires.

```bash
scripts/sim-slam.sh exec ros2 topic pub -r 5 /ultron/sim/operator_enable \
  std_msgs/msg/Bool '{data: true}'
```

Open the dashboard at `http://127.0.0.1:8000` and select **Set goal**. Click
the map and drag to choose the heading. For scripted testing, send
`POST /api/goal` with `{"x": 3.0, "y": 1.0, "yaw": 1.57}` and read
`GET /api/goal`. Coordinates are in metres in the `map` frame. Yaw is
counterclockwise from +x, in radians. HTTP callers can supply `map_id` and
`map_version` explicitly. The dashboard binds requests that omit both to the
current displayed map.

| Status | Meaning |
|---|---|
| `SENT` | The dashboard queued the request. |
| `ACCEPTED` | The checked action passed its preconditions and dispatched to Nav2. |
| `REJECTED` | A precondition failed. `detail` carries the reason. |
| `SUCCEEDED` | Nav2 reported arrival in the simulation. |
| `FAILED` | Navigation failed or the action was unavailable. |
| `CANCELED` | Cancellation completed. A replacement waits for the previous goal to finish before dispatch. |

## Run the automated check

Start a fresh local dashboard with goals enabled, then run this command from
the same ROS Humble setup used above. The test creates its own mission and
publishes a simulation operator heartbeat.

```bash
scripts/sim-slam.sh nav runs/nav-dashboard-check --map runs/sim-hall-map \
  --cases dashboard,operator_inhibit --dashboard-url http://127.0.0.1:8000 \
  --sdk-stand-in
```

The SDK wrapper is optional and starts only with `--sdk-stand-in` or an
explicit `--stand-in-log`. Its input is `/ultron/sim/cmd_vel`, the motion
gate's output. The stand-in records `Move` and `StopMove` calls, including a
shutdown stop. The wrapper clamps forward and yaw speed to the simulation
limits, rejects unsupported axes, and uses a steady-clock 250 ms timeout for
missing commands. SDK errors latch inhibition and failed stops are retried
while the process is running. An independently supervised stop remains a
hardware prerequisite. [Pinned Unitree B2 SportClient source](https://github.com/unitreerobotics/unitree_sdk2_python/blob/814556d15970dd2ecf1c9984e845ca02ab07e206/unitree_sdk2py/b2/sport/sport_client.py#L125)

Look for `nav_cases.json`, `dashboard_bridge.log`, `gate.json` and
`sdk_stand_in.jsonl` in the run folder. [Measured validation](SAHIL_VALIDATION.md)

## Using the standard dashboard bridge

The dashboard can send a goal from its map or an HTTP call.
`scripts/dashboard_bridge.py` forwards it to a Nav2 `NavigateToPose` action
server. Goals are off by default, but **the bridge has no independent
simulation-only guard**: any reachable matching server, including one attached
to real hardware, could receive a goal. The dashboard endpoints have no user
authentication, including on localhost.

Do not run the bridge or goal examples unless a responsible operator has
independently verified an isolated simulation with no route to hardware.
Localhost, a ROS domain or a namespace alone do not prove isolation. This
document authorizes no hardware connection or motion.

```text
browser / curl ──HTTP──▶ dashboard ──live stream──▶ dashboard_bridge.py ──▶ nav2 navigate_to_pose
               ◀─status─           ◀── status, /map, TF pose ──
```

## 1. Run it next to your Nav2 + SLAM sim

The dashboard is present in main. Only after independently verifying the
simulation isolation above, install the extras with
`pip install -e '.[dashboard]'` and use a simulated Nav2/SLAM environment.
The following are examples, not evidence that the present host is isolated:

```bash
# terminal 1: the dashboard, with goals turned on (they are off by default)
PYTHONPATH=src .venv/bin/python -m ultron.dashboard --goals        # open http://127.0.0.1:8000

# terminal 2: the bridge, in a shell with ROS sourced (Humble or Jazzy)
python3 scripts/dashboard_bridge.py --ros-args -p base_frame:=base_link
```

Do **not** prefix the bridge with `PYTHONPATH=src`. That replaces ROS's `PYTHONPATH`, so `rclpy` is not found. The script finds `src/` itself.

The robot only shows on the map while a mission is running. The pose API is per mission. To start one by hand:

```bash
curl -X POST http://127.0.0.1:8000/api/missions -H 'Content-Type: application/json' -d '{"mission_id":"NAV-01","site_id":"sim"}'
```

| Bridge parameter | Default | Purpose |
| --- | --- | --- |
| `dashboard_url` | `http://127.0.0.1:8000` | Where the dashboard runs |
| `map_topic` | `/map` | OccupancyGrid from SLAM or map_server |
| `map_frame` / `base_frame` | `map` / `base_link` | TF used for the robot pose; set `base_frame` to your robot's frame |
| `action_name` | `navigate_to_pose` | nav2 action |
| `pose_rate_hz` / `map_min_period_s` | `5` / `2` | Upload rates |
| `nav_wait_s` / `nav_accept_timeout_s` | `3` / `5` | A goal fails with `navigation not available` instead of hanging: no Nav2 found in 3 s, or no answer in 5 s |
| `coarse_xy`, `coarse_yaw` | `0.4`, `0.4` | Goal tolerance (m, rad) for goals from afar and every pipeline goal |
| `fine_xy`, `fine_yaw` | `0.1`, `0.1` | For an operator goal set within `coarse_xy` of where the robot stands: asking again there means "more precisely" |
| `tolerance_wait_s` | `3.0` | Longest a goal waits for the controller to confirm its tolerance; then it is sent with Nav2's own |
| `controller_server`, `goal_checker` | `controller_server`, `` | Where the tolerance is set before each goal (empty: the first of the controller's `goal_checker_plugins`) |
| `explore_command` | `ros2 run explore_lite explore --ros-args -p use_sim_time:=false -p costmap_topic:=/map_fenced -p costmap_updates_topic:=/map_fenced_updates -p return_to_init:=false` | Started on Start exploration, stopped on Finish. Reads the fenced map `/map_fenced`, so no frontier beyond the fence (windows) |
| `explore_resume_topic` / `explore_status_topic` | `explore/resume` / `explore/status` | explore_lite's topics |
| `fenced_map_topic` / `keepout_mask_topic` / `obstacles_topic` | `/map_fenced` / `/keepout_mask` / `/ultron/object_obstacles` | Fence and object obstacles out to ROS |

`--lan` exposes the unauthenticated dashboard on all interfaces. Do not use it
on a shared network or with sensitive data; a private network alone is not an
authentication or hardware-isolation boundary.

## 2. The API

Positions are in metres in the `map` frame. `yaw` is in radians, counter-clockwise from +x (0 faces +x, 1.57 faces +y).

| Call | Purpose |
| --- | --- |
| `POST /api/goal` `{"x": 3.0, "y": 1.0, "yaw": 1.57}` | Send a goal. A new goal replaces and cancels the running one. Returns `201` and the goal with its `seq`. Returns `403` if the dashboard runs without `--goals`. |
| `GET /api/goal` | The current goal and its `status`. |
| `GET /api/stream` | Live events (Server-Sent Events). Each `goal` event carries the new status. |
| `GET /api/map` / `GET /api/map.png` | Occupancy map metadata and image (from the bridge). |
| `POST /api/exploration` `{"action": "start"}` | Exploration: `start`, `pause`, `renew`, `resume`, `finish` (see docs/EXPLORATION_CONTRACT.md). |
| `GET/PUT/DELETE /api/fence`, `GET/PUT /api/obstacles` | No-cross lines exploration never steers past (drawn on the live map); objects Nav2 may not see. |

A goal also takes `"by": "pipeline"` (default `operator`). Every goal is refused with 409 `exploring` while
the explorer drives, and `pausing` while it stops; pause it first. A pipeline goal is refused with
`operator goal underway` while an operator goal runs.

Goal `status` moves through these values:

- `SENT`: the dashboard has the goal.
- `ACCEPTED`: Nav2 took it.
- One final value:
  - `SUCCEEDED`: the action server reported success, not independent proof of physical arrival.
  - `FAILED`: Nav2 rejected or aborted the goal, or no Nav2 is running. `detail` says why.
  - `CANCELED`: a newer goal replaced this one.

### curl

```bash
H=http://127.0.0.1:8000
curl -X POST $H/api/goal -H 'Content-Type: application/json' -d '{"x": 3.0, "y": 1.0, "yaw": 1.57}'
curl $H/api/goal                  # poll the status
curl -N $H/api/stream             # or watch it live (Ctrl-C to stop)
```

### Python (standard library only)

```python
import json, time, urllib.request

HOST = 'http://127.0.0.1:8000'

def send_goal(x, y, yaw=0.0):
    req = urllib.request.Request(f'{HOST}/api/goal', method='POST', headers={'Content-Type': 'application/json'},
                                 data=json.dumps({'x': x, 'y': y, 'yaw': yaw}).encode())
    return json.load(urllib.request.urlopen(req, timeout=5))

def wait(seq, timeout=120):
    end = time.time() + timeout
    while time.time() < end:
        goal = json.load(urllib.request.urlopen(f'{HOST}/api/goal', timeout=5))
        if goal['seq'] != seq:
            return 'REPLACED'
        if goal['status'] in ('SUCCEEDED', 'FAILED', 'CANCELED'):
            return goal['status'], goal['detail']
        time.sleep(0.5)
    return 'TIMEOUT'

goal = send_goal(3.0, 1.0, 1.57)
print(wait(goal['seq']))
```

## What has been checked

- Unit tests: `tests/test_dashboard.py` (goal and map endpoints) and `tests/test_ros_link.py` (map conversion, stream parsing).
- A teammate reported a ROS 2 Jazzy test against a stand-in
  `navigate_to_pose` server: map and pose reached the dashboard, success and
  cancellation were observed, and no server yielded failure. The exact
  network isolation and reproduction were not independently verified here.
- `scripts/b2_standin/explore_check.sh`: the bridge against `fake_nav2.py` (stand-in NavigateToPose
  server and `/map`) and `fake_explore.py` (stand-in explorer) in a Jazzy container with the network off:
  manual goals, start / pause / pipeline goal / resume / finish, operator takeover, lease expiry, fence and
  obstacle topics, explorer crash, bridge restart, Nav2 absent; with and without `explore_lite_msgs`.
- **Not yet checked:** real Nav2 with SLAM, real explore_lite, ROS Humble, and the B2's real base frame name.
