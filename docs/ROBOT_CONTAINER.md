# The robot container: everything on the B2 with one command

One container on the B2's computer runs everything that is not the robot's own drivers:
- the dashboard and its ROS bridge;
- the camera relay;
- the pipeline (YOLOE on the GPU, the vision model over HTTPS);
- lidar odometry and SLAM;
- Nav2 and explore_lite.

The robot's drivers keep running on the host: camera (`/camera_depth/head/*`), lidar (`/scan_cloud`), IMU.
The container joins their ROS 2 network over the host network.

```bash
git pull                                  # the repo is mounted into the container: no rebuild for code changes
# the vision model's key: export OPENAI_API_KEY=sk-..., or once: a line OPENAI_API_KEY=sk-... in the repo's .env
# (git-ignored, chmod 600, copied to the robot by hand: scp .env USER@ROBOT:site-safety-patrol/). Never in the image.
scripts/robot.sh up map                   # or manual / auto
# dashboard: http://<robot>:8000   (from a laptop: ssh -N -L 8011:localhost:8000 USER@ROBOT, open localhost:8011)
scripts/robot.sh status                   # processes, topic rates, dashboard
scripts/robot.sh logs pipeline -f         # any of: dashboard bridge odometry nav pipeline relay motion
scripts/robot.sh down
```

## Modes

| Mode | Runs | Who drives |
|---|---|---|
| `manual` | dashboard + bridge, relay, pipeline (`--navigator operator`; its own lidar odometry for object positions) | remote controller |
| `map` | manual + `lidar_odometry.py` (odom -> base_link), pointcloud_to_laserscan, slam_toolbox: live map and pose on the dashboard, objects placed in that map | remote controller |
| `auto` | map + Nav2 + explore_lite (Let it look around on the dashboard's Robot tab), pipeline `--navigator dashboard` (view goals) | Nav2, only with `ULTRON_MOTION=1` (`scripts/b2_motion_bridge.py`); the remote always takes over |

`map` and `auto` take odometry and the map from `ULTRON_LOCALIZATION`: `team_kiss` (default, as described
below) or the ros2_ws stack (`om_mola`, `om_kiss`, `om_b2`). See
[b2_ros_stack/INTEGRATION_ADAPTERS.md](b2_ros_stack/INTEGRATION_ADAPTERS.md).

Without `ULTRON_MOTION=1`, `auto` plans and publishes `/cmd_vel`, but nothing turns it into motion. That is a
dry run of the whole autonomy chain with the robot standing or driven by remote.

Each process restarts 3 s after it exits. Its log is `runs/robot/logs/<name>.log`; the launcher's own log is
`launch.log`.

## Frames (map and auto)

The robot publishes no odometry and no `base_link`, only `world -> imu_link` from the IMU and the camera's
static frames. `scripts/robot/lidar_odometry.py` adds:
- `odom -> base_link`: planar (x, y, yaw), from KISS-ICP on `/scan_cloud`. `odom` is where the robot started.
- `base_link -> lidar_link`: base_link is level on the floor right below the lidar. Each scan's floor plane
  gives the lidar's height and tilt. On the hall recording that was 0.71 m and about 1°, varying by half a
  degree as the robot walks. 1° is 9 cm at 5 m, more than a ladder lying on the floor is tall.

So heights in `base_link`, `odom` and `map` are heights above the floor:
- pointcloud_to_laserscan takes 0.2-1.5 m for SLAM;
- Nav2 marks obstacles from 5 cm (within 3 m) and from 0.3 m (within 6 m);
- the bridge's `/ultron/object_obstacles` (known object footprints, lying ladders included) is a layer of its own.

The relay takes the pose from TF `map -> base_link` once SLAM runs. In `manual` it forwards clouds, and the
pipeline runs its own lidar odometry, as on the hall recording. The camera's frames (`head_link`) are not
connected to `base_link`, because no extrinsic is measured. The pipeline treats the camera as at the robot's
pose, as it always has.

## Building

**x86 workstation** (for testing):
```bash
scripts/robot.sh build
```
This uses `ros:humble-ros-base` and CUDA PyTorch.

**Jetson (the B2's Orin), JetPack 6.** On the robot, in the repo:
```bash
scripts/robot.sh build      # stops at once unless L4T R36 (JetPack 6) and ~30 GB free for Docker
scripts/robot.sh check      # pass/fail: all packages load, torch runs on the GPU
```
Or build it on an x86 PC under emulation and copy it over: `scripts/robot.sh build-jetson`
(steps in [docker-deploy/README.md](../docker-deploy/README.md)). All container files live in `docker-deploy/`.

On aarch64 `build` defaults to (each overridable):
- base `nvcr.io/nvidia/l4t-jetpack:r36.4.0` (CUDA 12.6, cuDNN 9; the Dockerfile adds the ROS apt repository);
- torch `torch==2.11.0 torchvision==0.26.0` from `https://pypi.jetson-ai-lab.io/jp6/cu126` (`ULTRON_TORCH_INDEX`,
  `ULTRON_TORCH_PACKAGES`). The old `pypi.jetson-ai-lab.dev` answers 410 Gone. PyPI's aarch64 torch is CPU-only;
- cuDSS 0.7.1 (Jetson, CUDA 12, checksum-pinned) and OpenBLAS, which that torch links and JetPack lacks.

The image also has Unitree's software (`docker-deploy/install_unitree.sh`, commits pinned there): the
unitree_ros2 messages (`unitree_go`, `unitree_api`, `unitree_hg`), unitree_sdk2 (C++, `/opt/unitree_robotics`) and
unitree_sdk2py with CycloneDDS 0.10.2. The last build step (`docker-deploy/check_image.sh`) imports everything
and fails the build if anything is missing or torch is a CPU build.

The build needs internet: apt, PyTorch, the pipeline's packages, explore_lite and Unitree from GitHub, and the
YOLOE weights baked into `/opt/ultron/models`. Allow 20-40 min on the Orin, longer on an Orin Nano. It needs no
internet at run time, except for the vision model.

Not yet built on a Jetson (2026-11-29); checked from here: the base image tag exists, the index serves only the
Jetson torch wheel, the libraries that wheel links (readelf), the cuDSS archive and its checksum, the ROS apt key
(valid to 2030). The Unitree layer was built and tested on x86 Humble.

Still open on the robot:
- Whether it has the NVIDIA container runtime: `docker info | grep -i runtime` must list `nvidia`.
  Without it, YOLOE runs on the CPU, far too slow; `check` fails.
- Memory on an Orin Nano (8 GB shared by CPU and GPU) with YOLOE, Nav2 and SLAM together.
- The robot's DDS settings: `ROS_DOMAIN_ID`, `RMW_IMPLEMENTATION`, and any `CYCLONEDDS_URI` its drivers use.
  `scripts/b2.sh doctor` reports them. Export the same before `scripts/robot.sh up`.
- The lidar topic, if not `/scan_cloud` (e.g. `/rslidar_points`): `CLOUD_TOPIC=/rslidar_points`.
- Optionally, a TensorRT export of the detector on the Orin (`python -m ultron.pipeline export`), passed as
  `PIPELINE_EXTRA="--detector yolo:/ultron/runs/yoloe.engine"`.

## Testing without the robot

```bash
export ROS_DOMAIN_ID=77 ROS_LOCALHOST_ONLY=1 OPENAI_API_KEY=sk-...
ULTRON_SIM_TIME=1 scripts/robot.sh up map          # or auto; manual needs no ULTRON_SIM_TIME
scripts/robot.sh play ~/data/b2_real/rosbag2_2026_11_28-00_48_42
```

`play` publishes a recorded bag's camera, lidar and IMU topics, and its clock, into the running stack.
`ULTRON_SIM_TIME=1` makes every ROS node use that clock. The bag's stamps are hours old, so explore_lite and
Nav2 would otherwise fail to find the robot's pose at "now". Never set it on the robot. Use your own domain
id on a shared machine. For a local model instead of OpenAI, set `OPENAI_BASE_URL=http://localhost:11434/v1
OPENAI_API_KEY=ollama ULTRON_VLM_MODEL=qwen3-vl:8b-instruct ULTRON_TRIAGE_MODEL=qwen3-vl:8b-instruct`.

## What was tested, and on what

On an x86 workstation (RTX 5090), with the hall recording of the real B2 played into the container, and the
local qwen3-vl via Ollama instead of OpenAI:

| Mode | Result |
|---|---|
| manual | 267 frames relayed; 9 objects found, 7 verified, 6 inspected, one sheet; 35 lidar candidates; mission and pose on the dashboard |
| map | floor in every scan (lidar 0.71 m above it); odometry 11 ms a scan, loop closed to 0.4 m; slam_toolbox map of the hall on the dashboard; relay pose from TF |
| auto | Nav2 nodes active; Start exploration -> EXPLORING; 6 goals taken by the controller (the bag's robot does not follow them, so plans then fail); nothing sent to the robot |

Not tested:
- the Jetson build;
- the robot's own DDS setup;
- driving: there is no motion bridge yet in this branch, and the robot never followed `/cmd_vel`.

Lessons that are now in the configuration:
- **The robot's own body:** the lidar sees it at 0.15-0.3 m, about 2000 points a scan. Nav2 and SLAM ignore
  everything within 0.5 m of the lidar. Marked, those points put the robot inside an obstacle and no plan
  succeeds.
- **explore_lite pose lookups:** it asks TF for the robot pose at "now". Lidar odometry stamps its TF with the
  scan's time, a scan period and its processing behind. The explorer waits up to 1 s (`transform_tolerance`),
  not 0.3 s.
- **Dropped clouds:** of the 10 Hz clouds, about 70 % reach the odometry node under full load. Between
  containers DDS delivers all of them (measured: 10 Hz cloud, 30 Hz colour). The losses happen inside the busy
  stack. KISS-ICP copes with them on the hall recording.

## Troubleshooting

- **`status` shows no messages on `/scan_cloud` or the camera:** the container does not see the drivers. Use
  the same `ROS_DOMAIN_ID` and `RMW_IMPLEMENTATION` as they do. `ROS_LOCALHOST_ONLY` must match too.
- **Topics listed but no data:** Fast DDS's shared memory between host and container. compose uses
  `ipc: host`. If it persists, use UDP only: `FASTRTPS_DEFAULT_PROFILES_FILE` pointing to a profile without
  the SHM transport, or `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` on both sides.
- **No map in `map`/`auto`:** read `logs odometry`. "no floor in view yet" means the lidar sees no floor
  within 1-6 m. Then read `logs nav` for slam_toolbox or TF errors.
- **Pipeline not started:** `logs launch` says so when `OPENAI_API_KEY` is missing. Export it, then `up` again.
- **Dashboard unreachable from a laptop:** it listens on all interfaces, on port `DASHBOARD_PORT` (8000).
  Use the ssh tunnel above if the robot's firewall blocks it.
