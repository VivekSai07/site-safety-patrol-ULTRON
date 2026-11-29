# Integration adapters: plugging the B2 ROS stack (`ros2_ws`) into the team runtime

The team runtime (`scripts/robot.sh`, `ultron.pipeline`, dashboard) and Om's ROS 2 stack (`ros2_ws/`) overlap in
localization, mapping, identity, close-up capture and label reading. Overlapping blocks have selectors, but
the integrations below remain experimental and do not yet establish an end-to-end inspection workflow.
**Defaults keep the team behaviour.**

| Block | Selector | Default (team) | Om's backend | Contract |
|---|---|---|---|---|
| Odometry + SLAM | `ULTRON_LOCALIZATION` (env, `scripts/robot/launch.sh`, `docker/robot/compose.yaml`) | `team_kiss`: `lidar_odometry.py` + `slam_toolbox` (`robot_nav.launch.py`) | `om_mola`, `om_kiss`, `om_b2` via `ultron_b2_bringup/launch/team_adapter.launch.py` | one publisher each of `/odom` (child `base_link`), `/scan`, `/map`, `/map_metadata`; TF `map→odom→base_link` |
| Object identity (LAD ids) | bringup argument `identity_backend` or tracker parameter | `objectmap`: `ultron.pipeline` ObjectMap assigns ids; tracker keeps only short-lived `CAND-####` | `om_registry`: legacy `memory.py` registry (0.65 m radius), for offline comparison | exactly one identity writer per run |
| Detector into the pipeline | `--detector` | `yolo`, `vlm`, `replay:FILE` | `om_ros[:TOPIC]` or `yolo+om_ros[:WEIGHTS]` | stamped detections in image-box thousandths; ObjectMap assigns identities |
| Close-up views | `--navigator` | `operator`, `dashboard`, `contract` | `om_view` + `--map DIR` (`src/ultron/pipeline/om_view.py`), simulation only | `ViewRequest → ultron.navigation_goal/v1`; capture freshness is not guaranteed |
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
old registry writes into `memory.py`. Select it on the top-level ROS bringup with
`identity_backend:=om_registry`, for example in an isolated simulation comparison.
This does not disable a separately running pipeline's ObjectMap: do not run both identity writers together.
That separation is an operational requirement, not an automatic preflight check. Mission logic keys on
`asset_id or candidate_id`.

## 3. Detector: `om_ros` or `yolo+om_ros`

```bash
source ros2_ws/install/setup.bash          # the pipeline process needs ultron_b2_interfaces
ROS_DOMAIN_ID=71 ROS_LOCALHOST_ONLY=1 python -m ultron.pipeline survey --source relay:5600 \
    --detector yolo+om_ros:LOCAL_WEIGHTS \
    --om-ros-options /ultron/sim/perception/ladder_detections --no-verify --site SITE --map-id MAP
```

`om_ros` alone supplies only what the ROS detector publishes (currently ladders); it does not replace the
team's other catalog detections. `yolo+om_ros` retains team YOLO detections and adds Om ladder detections;
when Om evidence is unavailable it keeps the team results and counts `om_ros_unavailable`. This combination
requires the team detector and its approved local weights; it has not yet been validated on the real bag.

The relay and detector must subscribe to the **same colour image and timestamp**. Their defaults differ:
the relay uses `/camera_depth/head/color/image_raw`, while the namespaced Om detector defaults to
`/ultron/sim/sensors/cam_head/color/image_raw` in simulation. Configure the relay's `--color` (and matching
camera-info/depth topics), or remap the detector, to the actual same camera. The detector also needs the
latched `perception/ladder_detector/status` from the same node; missing, unavailable or ambiguous provenance
is rejected, even for an empty array. Status and detections are separate ROS messages, so provenance is not
atomic during publisher changes.

A frame is matched by **exact** colour stamp by default; `,tolerance=S` permits different stamps and should
only be used with a separately verified source. The detector waits up to 0.3 s and rejects missing or unusable
arrays rather than reporting them as negative detections. Detector/relay rate differences can therefore
leave frames unmatched. Pixel boxes become thousandths. Oracle observations are simulation ground truth,
not perception, and require `,oracle=1` on an `/ultron/sim/` topic. Use the stack's domain: live 0, sim 71,
replay 72. The robot launcher sources the workspace for Om localization, not for the pipeline subprocess;
selecting `om_ros` through `PIPELINE_EXTRA` alone does not ensure the ROS messages are importable.

## 4. Close-up views: `--navigator om_view`

```bash
ROS_DOMAIN_ID=71 ROS_LOCALHOST_ONLY=1 python -m ultron.pipeline inspect \
    --navigator om_view --map MAPDIR --om-view-action /ultron/sim/nav/navigate_to_view ...
```

Each `ViewRequest` becomes an `ultron.navigation_goal/v1` goal (map id and version from `MAPDIR/map_meta.json`,
`asset_id` = object id) sent to `nav_contract_server`. That server rejects goals for another map and runs its
pre-checks and localization gate. The client also checks the saved-map footprint. The view counts as reached
only for a matching goal with an acknowledged stop and a settled in-tolerance pose. Uncertain results or
cancellation latch the session unsafe. The sender only accepts domain 71, localhost-only settings and
unremapped `/ultron/sim/...` actions; it sends goals, never velocity.

This adapter does **not** call `CaptureViews`, guarantee a fresh frame after settling, or guarantee a stop on
every cancellation failure. Pipeline keyframes may therefore predate the reached view. It is not approved for
real motion or integrated deployment.

## 5. Label reading: `--objectmap`

```bash
python -m ultron.labels --objectmap runs/sites/SITE/MAP-ID --max-photos 1 --out outputs/labels
```

The reader uses ladders from `objects.json`, excluding `REJECTED` and `MOVED`. For each, it sends the best
keyframe of each side, then the next best, up to `--max-photos` (default 3; use 1 to minimize calls).
Each photo costs one vision-model call to locate the label. The model's own per-backend image cap
(cloud 6, Ollama 3) still applies to the read step. ObjectMap input defaults to Ollama; cloud or both
must be selected explicitly and require privacy/rights approval. Outputs are separate JSON/report artifacts
for human review, not ObjectMap inspection evidence or a safe-to-use verdict.

## 6. Open item: camera pose on `Frame` (pair with the pipeline owner)

The relay sends `Frame.pose` = TF `map→base_link` (x, y, yaw), and `lift.py` treats the camera as sitting at
that pose facing +x. Om's stack has a full `map→camera_optical` chain (candidate extrinsics). Proposal, not
implemented:
- add an optional `Frame.camera_pose` (camera position, yaw and pitch in the map frame), filled by the relay from
  TF when the chain exists;
- `lift.py` uses it when present and falls back to today's assumption otherwise;
- existing pipeline tests stay unchanged, and one new test lifts a box with a camera 0.3 m forward and 0.5 m up.

## Status and evidence

Unit tests and isolated ROS round trips cover `om_ros` with a simulated publisher and `om_view` with a stub
action server; `om_kiss` also publishes the team contract in simulation. They do not validate the actual
detector/relay path, camera pose, fresh close-up capture, label-evidence ingestion or real motion.
Replay has not established a comparable three-backend result or the combined detector's ObjectMap 5/5 result.
None of this is hardware evidence. Real motion needs explicit authorization, a responsible operator,
verified RC priority, an independently tested watchdog and a physical E-stop.
