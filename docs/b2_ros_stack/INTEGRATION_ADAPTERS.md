# Integration adapters: plugging the B2 ROS stack (`ros2_ws`) into the team runtime

The team runtime (`scripts/robot.sh`, `ultron.pipeline`, dashboard) and Om's ROS 2 stack (`ros2_ws/`) overlap in
localization, mapping, identity, close-up capture and label reading. Every overlapping block has a **contract**
and a **selector**, so one implementation can replace the other without changing the rest.
**Defaults keep the team behaviour.**

| Block | Selector | Default (team) | Om's backend | Contract |
|---|---|---|---|---|
| Odometry + SLAM | `ULTRON_LOCALIZATION` (env, `scripts/robot/launch.sh`, `docker/robot/compose.yaml`) | `team_kiss`: `lidar_odometry.py` + `slam_toolbox` (`robot_nav.launch.py`) | `om_mola`, `om_kiss`, `om_b2` via `ultron_b2_bringup/launch/team_adapter.launch.py` | one publisher each of `/odom` (child `base_link`), `/scan`, `/map`, `/map_metadata`; TF `map→odom→base_link` |
| Object identity (LAD ids) | tracker param `identity_backend` (`perception_sim.yaml`, `mission.launch.py`) | `objectmap`: `ultron.pipeline` ObjectMap assigns ids; tracker keeps only short-lived `CAND-####` | `om_registry`: legacy `memory.py` registry (0.65 m radius), for offline comparison | exactly one identity writer per run |
| Detector into the pipeline | `--detector` | `yolo`, `vlm`, `replay:FILE` | `om_ros[:TOPIC][,oracle=1]` (`src/ultron/pipeline/om_ros.py`) | `detect(frame) -> [Detection(kind, box thousandths, score)]` |
| Close-up views | `--navigator` | `operator`, `dashboard`, `contract` | `om_view` + `--map DIR` (`src/ultron/pipeline/om_view.py`) | `ViewRequest → ultron.navigation_goal/v1`; capture only when `REACHED` and settled |
| Label reading input | `python -m ultron.labels` | `--photos DIR` | `--objectmap runs/sites/SITE/MAP-ID [--max-photos 3]` | best keyframe per side first (pipeline `quality`), one vision-model call per photo |
| Motion | `ULTRON_MOTION=1` | `scripts/b2_motion_bridge.py` (auto only) | none on the robot: `ultron_b2_control` is simulation-only | one `/cmd_vel` → robot path |

## 1. Localization / SLAM: `ULTRON_LOCALIZATION`

```bash
ULTRON_LOCALIZATION=team_kiss scripts/robot.sh up map   # default, unchanged
ULTRON_LOCALIZATION=om_mola  scripts/robot.sh up map    # needs ros2_ws built in the container (colcon build)
```

For `om_*`, `launch.sh` does not start `lidar_odometry.py`. It runs `robot_nav.launch.py slam:=false`, so Nav2 and
explore_lite stay the team's, plus:

```bash
ros2 launch ultron_b2_bringup team_adapter.launch.py backend:=om_mola cloud:=/scan_cloud use_sim_time:=false
```

The adapter runs, in namespace `/om`, Om's cloud filter, cloud→scan, odometry (`odom_source` mola|kiss|b2)
and slam_toolbox (`slam_mode:=mapping`, or `localization map:=...` on a saved map). It remaps to the team
names: `state/odom→/odom`, `sensors/scan→/scan`, `map→/map`. If ros2_ws is not built, or the value is
unknown, the launcher logs the reason and starts no localization (fail closed).

Frames: Om's description publishes `base_link→lidar_link` and `cam_head_link→head_link` from the
**calibration candidates** (`docs/b2_ros_stack/CALIBRATION_CANDIDATES.md`). These are not measured extrinsics.
The team backend publishes its own floor-levelled `base_link→lidar_link`, and the two backends never run together.

Tests: `ultron_b2_bringup/test/test_launch_structure.py` (`team_adapter` remaps) and `test_sim_launch.py`
(`om_kiss` in simulation publishes `/odom`, `/scan`, `/map`).

## 2. Identity: `identity_backend`

The default is `objectmap`. The tracker keeps `CAND-####` ids only, to approach and capture, and writes no LAD
ids. Its detections reach the pipeline through the `om_ros` detector, and the ObjectMap matches floor
footprints across patrols, anchors each patrol and reports moved or missing objects. `om_registry` restores the
old registry writes into `memory.py`. Do not combine it with the ObjectMap in one run. Mission logic keys on
`asset_id or candidate_id`, so it works with either backend.

## 3. Detector: `--detector om_ros`

```bash
source ros2_ws/install/setup.bash          # the pipeline process needs ultron_b2_interfaces
ROS_DOMAIN_ID=0 python -m ultron.pipeline online --source relay:5600 \
    --detector om_ros:/ultron/live/perception/ladder_detections --site SITE --map-id MAP
```

Frames still come from `scripts/ros_relay.py`. A frame is matched to the `LadderDetectionArray` whose header
stamp (the colour image stamp) is nearest, within 50 ms (`,tolerance=S`). The detector waits up to 0.3 s for a
late array and otherwise reports no detections. Pixel boxes become thousandths. Labels map to catalog kinds
(`ladder` for any label containing "ladder"). Simulation oracle detections (`is_oracle`) are dropped unless
`,oracle=1` is set, which is for simulation tests only. Use the stack's domain: live 0, sim 71, replay 72.

## 4. Close-up views: `--navigator om_view`

```bash
python -m ultron.pipeline inspect --navigator om_view --map MAPDIR \
    --om-view-action /ultron/live/nav/navigate_to_view ...
```

Each `ViewRequest` becomes an `ultron.navigation_goal/v1` goal (map id and version from `MAPDIR/map_meta.json`,
`asset_id` = object id) sent to `nav_contract_server`. That server rejects goals for another map and runs its
pre-checks and localization gate. The view counts as reached only on `REACHED` with `settled` (capture-ready).
The pipeline then captures from its own stream, so keyframes stay in `keyframes.json`. This adapter sends goals
only, never velocity.

## 5. Label reading: `--objectmap`

```bash
python -m ultron.labels --objectmap runs/sites/SITE/MAP-ID --backend cloud --max-photos 3 --out outputs/labels
```

The reader uses ladders from `objects.json`, excluding `REJECTED` and `MOVED`. For each, it sends the best
keyframe of each side, then the next best, up to `--max-photos`. Each photo costs one vision-model call to
locate the label. The model's own per-backend image cap (cloud 6, Ollama 3) still applies to the read step.
Output is label evidence for a human reviewer. It is not a safe-to-use verdict.

## 6. Open item: camera pose on `Frame` (pair with the pipeline owner)

The relay sends `Frame.pose` = TF `map→base_link` (x, y, yaw), and `lift.py` treats the camera as sitting at
that pose facing +x. Om's stack has a full `map→camera_optical` chain (candidate extrinsics). Proposal, not
implemented:
- add an optional `Frame.camera_pose` (camera position, yaw and pitch in the map frame), filled by the relay from
  TF when the chain exists;
- `lift.py` uses it when present and falls back to today's assumption otherwise;
- existing pipeline tests stay unchanged, and one new test lifts a box with a camera 0.3 m forward and 0.5 m up.

## Status and evidence

All adapters are tested with unit tests and ROS round trips in the dev container (`ros2_ws/scripts/dev.sh`):
- `om_ros`: a published array is received and converted;
- `om_view`: a stub `NavigateToView` server receives and answers the goal;
- `om_kiss`: the simulation run publishes the team contract.

None of this is hardware evidence. Real-bag replay comparisons (`team_kiss` vs `om_mola`/`om_kiss`; ObjectMap with
`om_ros`) are still to be run. Real motion needs explicit authorization, a responsible operator, verified RC
priority, an independently tested watchdog and a physical E-stop.
