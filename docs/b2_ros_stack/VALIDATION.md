# B2 ROS 2 stack — validation record

Actual results only (PASS / FAIL / UNRUN with command, revision, config,
data provenance, artifact path). Simulation results are not hardware evidence.
Each agent edits only its own section. The M6 format follows
`docs/SIM_TO_HARDWARE.md`.

## Agent A — Foundation
Revision: branch `om/b2-ros-stack-a` (results below measured at `4801856`; docs commit follows).
Environment: x86_64 host without ROS; everything ROS ran in `ultron-b2-dev:humble`
(`ros2_ws/docker/Dockerfile.dev`, base `ros:humble-ros-base`) via `ros2_ws/scripts/dev.sh`
(uid-mapped, private bridge network, `ROS_LOCALHOST_ONLY=1`, domains 71–74, never 0).
No hardware, robot network, bag or live launch touched. Simulation/stub results only.

| Check | Command | Result |
|---|---|---|
| Dev image builds; required apt set installed | `docker build -f ros2_ws/docker/Dockerfile.dev -t ultron-b2-dev:humble ros2_ws/docker` | PASS (navigation2 1.1.20, slam_toolbox 2.6.10, foxglove_bridge 3.6.3, domain_bridge 0.5.0, twist_mux 4.3.0, rosbag2_storage_mcap 0.15.17) |
| Optional binaries (`/opt/ultron/apt_optional.txt`) | `docker run --rm ultron-b2-dev:humble cat /opt/ultron/apt_optional.txt` | mola 3.6.0, mola_lidar_odometry 3.6.0, mola_state_estimation 3.4.0, mp2p_icp 3.2.1, robot_localization 3.5.5, spatio_temporal_voxel_layer 2.3.4, realsense2_camera_msgs 4.59.2 INSTALLED; **ros-humble-kiss-icp, ros-humble-rslidar-msg UNAVAILABLE** (pip `kiss-icp==1.2.3` installed; rslidar_msg built from source) |
| Pinned sources import + unitree msgs build | `scripts/import_deps.sh && colcon build --symlink-install` | PASS: unitree_api, unitree_go, unitree_hg (unitree_ros2 `668d1ec`), rslidar_msg (`fe8a95c`). No B2-specific unitree msg package exists upstream; B2 uses `unitree_go`/`unitree_api` |
| Workspace build (16 packages) | `ros2_ws/scripts/dev.sh bash -lc "colcon build --symlink-install"` | PASS, 0 errors, no build stderr |
| `ci.sh` from a clean clone | `git clone -b om/b2-ros-stack-a … && ros2_ws/scripts/dev.sh scripts/ci.sh` | PASS (deps import, `rosdep check`, build, 94 ROS tests, repo suite) |
| colcon test (interfaces, description, bringup) | `colcon test --packages-select-regex '^ultron_b2_' && colcon test-result --verbose` | PASS 94 tests, 0 failures |
| Interface converter round trips | `ultron_b2_interfaces/test/test_json_roundtrip.py` | PASS 38 (LocalizationState ↔ `ultron.localization_state/v1`, NavigationGoal/Result ↔ NavigateToView, generic round trip of every msg/srv/action) |
| Description | `ultron_b2_description/test/test_description.py` | PASS 9 (frames, lidar mount `[0.342, 0, 0.18]`, real.yaml all `TO_VERIFY`, footprint) |
| Preflight unit tests | `ultron_b2_bringup/test/test_preflight.py` | PASS 26 (wrong domain → refuse; live + hardware_enable without/expired/invalid token → refuse; replay never launches control) |
| `sim.launch.py mode:=mapping` starts stubs under `/ultron/sim` | `test_sim_launch.py` (+ manual `ros2 node list`) | PASS: 11 nodes all under `/ultron/sim`, no `[ERROR]`, clean SIGINT shutdown |
| Replay excludes nav/control/mission | `test_sim_launch.py::test_replay_starts_no_control_nodes` | PASS |
| Wrong domain / namespace / hardware_enable / odom_source refused | `test_sim_launch.py` | PASS (nothing under `/ultron/` started) |
| `tf_authority_check`: two publishers of `odom→base_link` | `test_tf_authority.py` (domain 73) | PASS (exit 1, `MULTIPLE_PUBLISHERS`); single authority → exit 0; ground-truth frame, two parents, static/dynamic conflict → exit 1 |
| Compose sim smoke | `docker compose -f ros2_ws/docker/compose.sim.yaml up` (25 s) | PASS (preflight PASS, 9 stubs + RSP + tf check started) |
| Compose replay | `docker compose … compose.replay.yaml config` | config validated only; run UNRUN (no bag) |
| Repo fast suite | `PYTHONPATH=src python3 -m unittest discover -s tests` | PASS in container (411, skipped 22) and with the team `.venv` on host (411, skipped 22). Host system python3 lacks mujoco/fastapi → 2 import errors (environment only) |
| Orin image | `ros2_ws/docker/Dockerfile.orin` | **UNRUN** (arm64; `BASE_IMAGE` TO_VERIFY against the Orin JetPack) |
| GitHub workflow | `ros2_ws/ci/github-workflow.ros2_ws.yml` | UNRUN, inactive template pending user approval (AGENT_A.md: script only) |

Known limitations / notes:
- `ros2 launch` creates a DDS participant before the in-launch preflight refuses; use
  `ros2_ws/scripts/ultron_launch.sh` (env check first). Verified: domain 74 → exit 2 before launch.
- Cyclone on loopback has no multicast; `cyclonedds_localhost.xml` raises
  `MaxAutoParticipantIndex` to 120 (default 9 refused the 12th participant). Required for the stack.
- Graph tests are pytest subprocess tests rather than `launch_testing` test descriptions.
- Sim TF: `robot_state_publisher` owns `base_link → sensors`; legacy `sim_bridge` also publishes a
  static `base_link → lidar_link`, which `tf_authority_check` will flag until Agent F's wrapper
  disables one.

## Agent B — Ingestion, replay, preprocessing

Revision: branch `om/b2-ros-stack-b` (base `fb9f092`). Container `ultron-b2-dev:humble` via
`ros2_ws/scripts/dev.sh` (bridge network, `ROS_LOCALHOST_ONLY=1`, Cyclone localhost profile,
`--memory 6g --cpus 6`), WSL2 kernel 6.6, host `net.core.rmem_max` 212,992 B. Real bag
`/home/azut25r/workspace/bags/rosbag2_2026_11_28-00_48_42/` mounted **read-only** with
`ULTRON_BAG_DIR`; never copied or committed. Artifacts (local, ignored): `ros2_ws/runs/agent_b/`
(`replay6.*` = run reported below, `voxel_eval.json`). Replay script: `runs/agent_b/replay_probe.sh`
(launch + `stream_probe` 25 s + `tf2_echo`), i.e.

```bash
BAG=/home/azut25r/workspace/bags/rosbag2_2026_11_28-00_48_42
ULTRON_MODE=replay ULTRON_BAG_DIR=$BAG ULTRON_DEV_ARGS="--memory 6g --cpus 6" ros2_ws/scripts/dev.sh bash -lc \
  "source install/setup.bash && (scripts/ultron_launch.sh replay mode:=mapping bag:=$BAG &) && sleep 6 && \
   ros2 run ultron_b2_tools stream_probe --namespace /ultron/replay --duration 25 --topics sensors/lidar/points \
   sensors/lidar/points_filtered sensors/scan sensors/imu/data sensors/cam_head/color/image_raw \
   sensors/cam_head/depth/image_rect_raw sensors/cam_head/color/camera_info /clock \
   --proc cloud_filter pointcloud_to_laserscan 'ros2 bag play' --json runs/agent_b/<name>.json"
```

| Check | Result | Command / evidence |
|---|---|---|
| Build (`ultron_b2_{interfaces,description,preprocess,bringup,tools}`) | PASS | `colcon build --symlink-install --parallel-workers 4 --packages-up-to ultron_b2_bringup ultron_b2_tools` |
| colcon tests (preprocess 19 incl. node pub/sub, bringup replay table 5 + sim/replay launch 4 + tf authority 5, description 9+1, lint) | PASS — 80 tests, 0 failures | `colcon test --packages-select ultron_b2_preprocess ultron_b2_bringup ultron_b2_description ultron_b2_tools && colcon test-result --all` |
| Replay graph | PASS — `/rosbag2_player` (root ns) + `cloud_filter`, `pointcloud_to_laserscan`, `robot_state_publisher`, `tf_authority_check`, stubs (state_estimation, slam, viz, record); **no nav/control/mission**, no `cmd_vel` or `/api/*` topic | `ros2 node list`, `ros2 topic list` (`replay6.{nodes,topics}.txt`) |
| `sensors/lidar/points` | PASS — 10.04 Hz recv / 10.00 Hz stamp (bag 10.00), median 38,962 pts, ~1.0 MB, `lidar_link` | `replay6.json` |
| `sensors/lidar/points_filtered` | PASS — 10.0 Hz, median 8,154 pts (6,612–9,607), ~196 kB, `lidar_link`; voxel 0.10 m | `replay6.json` |
| `sensors/scan` | PASS — 10.0 Hz, `base_footprint`, 1,800 beams ±π, median 755 finite beams, median range 5.4 m (4.8–6.9), max ≤ 12 m | `replay6.json` |
| `sensors/imu/data` | PASS — 99.9 Hz recv / 99.8 Hz stamp (bag 99.81), `imu_link` | `replay6.json` |
| Camera topics | PASS — color image 29.5 Hz, depth 29.6 Hz, color camera_info 30.0 Hz (bag 29.99/29.82); frames `head_{color,depth}_optical_frame` | `replay6.json` |
| `/clock` | PASS — 99.7 Hz (`--clock 100`), nodes `use_sim_time:=true` | `replay6.json` |
| CPU / memory (dev PC, 1 core = 100 %) | `cloud_filter` 10.3 % (57–60 MB RSS; 3.9–5.0 ms/frame mean, ≤ 11 ms max from its stats log), `pointcloud_to_laserscan` 1.9 %, `ros2 bag play` 12–18 % (~400 MB RSS) | `replay6.json`, `replay5.launch.log` |
| TF authority | PASS — no `TF_AUTHORITY_VIOLATION`, launch stayed up; `tf2_echo base_footprint lidar_link` = (0.342, 0, 0.750); `base_link → head_color_optical_frame` resolves through `cam_head_link → head_link` (RSP) + bag `/tf_static` | `replay6.{launch.log,tf_echo.txt}` |
| Self box on the real bag (offline, all 364 scans, filter_core) | PASS — box removes median 71 pts/scan (0.18 %); near-body residue (range < 0.8 m, above floor) after filtering median 1, max 13 pts/scan at voxel 0.10 (< 0.04 %, < 1 % criterion) | `.venv/bin/python <session>/voxel_eval.py` → `runs/agent_b/voxel_eval.json` |
| Voxel choice (offline) | voxel 0: 35.9k pts; 0.05 m: 14.0k; **0.10 m: 8.1k (chosen, PROPOSED)**; filter core 4.5–5 ms/scan | `voxel_eval.json` |
| QoS finding | FAIL→fixed — with best-effort readers, ~all ~1 MB clouds and images from the reliable bag writer were lost (1 of 250 clouds delivered; IMU/camera_info fine). Lost UDP fragments are not retransmitted to best-effort readers and the host `rmem_max` (208 KiB, not settable per container, no root) overflows. Larger Cyclone fragments (`MaxMessageSize` 65500 B) did **not** help. Fix: `cloud_filter` subscribes reliable (`input_reliability` param), `stream_probe` matches the publisher's reliability → full rates above with the unchanged DDS profile | runs `replay1`–`replay6`, `runs/agent_b/qos_probe.py` |
| Repo suite (system python) | 414 tests: same 2 **pre-existing** errors as base (`test_model_safety…fails_fast_before_model_load`, `test_patrol_dashboard_integration…` — missing `reportlab`/model deps); bag tests skipped (no `rosbags`) | `PYTHONPATH=src python3 -m unittest discover -s tests` |
| Bag tools after move to `ultron_b2_tools` (shim at `ros2_ws/tools/bag_inspect.py`) | PASS (3) | `PYTHONPATH=src /home/azut25r/workspace/bags/.venv/bin/python -m unittest tests.test_bag_tools` |
| Foxglove/RViz screenshot of `sensors/scan` | UNRUN — no display here; numeric scan check above instead | — |
| Live drivers (`rslidar_helios32.yaml`, `xsens_mti.yaml`, `realsense_d457_head.yaml`, live branch of `drivers.launch.py`) | UNRUN — written only; driver packages not installed; no hardware connection; parameter names TO_VERIFY against the pinned driver versions | — |
| Deskew on real data | UNRUN — implemented and unit-tested (synthetic), off by default (downstream LO deskews from `time`) | — |
| Orin timing | UNRUN — no Orin | — |

Known caveats: lidar/IMU/head-camera to body extrinsics are TO_VERIFY (`lidar_link` z 0.10 m above
`base_link` from the 0.75 m floor estimate); the IMU 31 ms stamp lead is not compensated by default;
the replay scan band (0.45–1.00 m above `base_footprint`) assumes that floor estimate. Any consumer of
raw clouds/images in replay (Foxglove bridge, SLAM, perception) must subscribe **reliable** on this
host. These are replay results from one 36.6 s recording, not hardware validation.

## Agent B (bag) — recovery and characterization of the real B2 recording

Revision: branch `om/b2-ros-stack-bag` (base `4488d20`). Data: local
`rosbag2_2026_11_28-00_48_42.zip` (1,987,480,517 B), extracted outside any
repository to `/home/azut25r/workspace/bags/rosbag2_2026_11_28-00_48_42/`; never
committed or uploaded. Reports: `/home/azut25r/workspace/bags/inspect/…` and
`/home/azut25r/workspace/bags/recovery_report.json` (local). Findings:
[BAG_FACTS.md](BAG_FACTS.md). Environment: Python 3.10 venv
`/home/azut25r/workspace/bags/.venv` with `pip install rosbags numpy kiss-icp`
(rosbags 0.11.11); sqlite3 3.37.2 CLI unpacked locally via `apt download sqlite3`
(no root, not installed system-wide). No ROS, no hardware, no network to robots.

| Check | Result | Command / evidence |
|---|---|---|
| Zip diagnosis | PASS — zip complete and valid (EOCD, zip64 extra, data descriptors); same size as completed browser download, no partial download | signature scan + `unzip -l` + `zipfile` |
| Extraction + salvage | PASS — CRC verified, `integrity_check` ok, 71,375/71,375 messages (100 % per topic) | `python3 ros2_ws/tools/recover_bag_zip.py <zip> --out /home/azut25r/workspace/bags --sqlite3-cli <local sqlite3>` |
| Page-scan fallback on the real 4.3 GB db3 | PASS — rebuilt DB has identical per-topic counts and identical sampled rows | `recover_by_page_scan()` vs original (local check) |
| Bag characterization | PASS — topics, TF, lidar, IMU, camera facts in BAG_FACTS.md | `.venv/bin/python ros2_ws/tools/bag_inspect.py <bag_dir> --out …/inspect/<name> --cloud-every 3 --image-every 10` (≈5 s) |
| Motion estimate | PASS (estimate, unvalidated) — ≈19.4 m KISS-ICP path, 365° yaw range | local ad-hoc KISS-ICP script (not committed) |
| Unit tests (synthetic bag, complete + truncated zip) | PASS (3 tests) | `PYTHONPATH=src /home/azut25r/workspace/bags/.venv/bin/python -m unittest tests.test_bag_tools -v` |
| Fast suite (system python, rosbags absent → bag tests skipped) | 411+3 tests: 2 errors, both **pre-existing on base** (`test_model_safety…fails_fast_before_model_load`, `test_patrol_dashboard_integration…`) | `PYTHONPATH=src python3 -m unittest discover -s tests` |
| `/scan_cloud` re-decode from `/rslidar_packets` | UNRUN — not viable for this bag (58 % of MSOP packets recorded) | — |
| Replay launch, driver configs, cloud filter, calibration yaml (rest of AGENT_B.md) | see "Agent B — Ingestion, replay, preprocessing" above | — |

Hand-back: works — `recover_bag_zip.py`, `bag_inspect.py` (standalone, no ROS).
Blocked/open — lidar/IMU/head-camera to body extrinsics (measure on robot,
owner: operator + B), depth scale and Helios variant (device check), B2
odometry topic (C). Next: Agent B second half (replay launch with remaps from
BAG_FACTS.md).

## Agent C — State estimation, mapping, localization

Branch `om/b2-ros-stack-c` (from fb9f092). Package `ultron_b2_localization` (see its README).
Bringup `state_estimation` and `slam` sub-launches are filled in. Every number below comes from
**simulation or bag replay on the dev PC** (20 cores, 15 GB, shared with other agents). None of
it is hardware, walking or real-perception validation. Thresholds are PROPOSED. Run artifacts and
maps live in ignored `runs/b2_stack/c/` and are not committed.

**Tests**
- `ultron_b2_localization`: 21 passed. Coverage:
  - map store: versioning, hashes, `free_thresh` fix, tamper refusal, directory refs;
  - monitor: VALID path, blackout/STALE and recovery, kidnap (jump) → DEGRADED → LOST, stale
    pose, parity with `src/ultron/autonomy/localization_state.py`;
  - odometry: KISS cloud parsing/deskew times, KISS-ICP tracking synthetic motion, B2 adapter on mocks (planarization, rejects
    non-finite data), planarizer.
- `ultron_b2_bringup`: 41 passed. Expected node sets were updated: slam_toolbox, `localization_monitor`
  and `map_manager` in sim/nav, plus `mola_lidar_odometry` and `mola_odom_planarizer` in replay.
- Repo suite (`PYTHONPATH=src python3 -m unittest discover -s tests`, host): 414 run, 74 skipped,
  2 errors (`reportlab` missing). This matches the base branch, so there is no regression.

**Simulation ATE vs ground truth** (`tools/eval_sim.sh`)
- Setup: the validated `sim_bridge` hall survey loop (100 s, 30.75 m), domain 71, slam_toolbox
  mapping.
- Estimates are compared with ground truth interpolated at each estimate stamp and anchored at the
  start pose. There is no best-fit alignment.
- The bridge's leg odometry and its TF are moved off the stack topics for mola/kiss, so the lidar
  odometry under test is the only `odom → base_link` authority.

| odom_source | seed | SLAM ATE RMSE / max (m) | SLAM yaw RMSE / max (°) | odometry-only ATE RMSE / max (m) | map precision / wall recall |
|---|---|---|---|---|---|
| sim (leg-odom model) | 7 | 0.069 / 0.160 | 1.15 / 2.3 | 1.25 / 2.02 | 0.98 / 0.95 |
| mola | 7 | **0.040** / 0.155 | 0.83 / 2.8 | 0.031 / 0.120 | 1.00 / 0.93 |
| mola | 21 | **0.043** / 0.166 | 0.80 / 2.6 | 0.030 / 0.120 | 1.00 / 0.98 |
| mola | 99 | **0.045** / 0.172 | 0.81 / 2.5 | 0.031 / 0.119 | 1.00 / 0.96 |
| kiss | 7 | **0.063** / 0.214 | 1.53 / 6.5 | 0.101 / 0.240 | 1.00 / 0.95 |
| kiss | 21 | **0.055** / 0.221 | 1.65 / 7.6 | 0.100 / 0.258 | 1.00 / 0.96 |
| kiss | 99 | **0.058** / 0.184 | 1.65 / 11.1 | 0.102 / 0.272 | 1.00 / 0.95 |

- All runs are within the PROPOSED limits: ATE RMSE ≤ 0.10 m, max ≤ 0.25 m, yaw RMSE ≤ 2°.
- KISS's yaw max (6.5–11°) is a transient and is not checked against any limit.
- Sim latency (cloud stamp → `state/odom`), median / p95: MOLA 16 / 107 ms, KISS 10 / 18 ms, both
  with the bridge sharing the CPU.

**Real bag replay** (`tools/eval_bag.sh`)
- Bag: `rosbag2_2026_11_28-00_48_42`, mounted read-only, domain 72, rate 1.0. Only `/scan_cloud`
  is played, remapped to `/ultron/replay/sensors/lidar/points_filtered`.
- Scans come from the eval converter `tools/cloud_to_scan.py` (364/364 delivered). The B2's
  `pointcloud_to_laserscan` (best effort) delivered only 0.3–79 % of the 1.5 MB clouds, and in one
  run slam_toolbox diverged as a result.
- There is no ground truth. The start/end gap only bounds loop error if the operator really
  returned to the start pose, which is unverified.

| run | odom path (m) | odom start/end gap (m) / yaw (°) | SLAM start/end gap (m) / yaw (°) | latency median / p95 / max (ms) | monitor |
|---|---|---|---|---|---|
| MOLA mapping 1 | 15.81 | 0.407 / 41.0 | 0.431 / 41.4 | 18.1 / 26.9 / 216 | live map: VALID 52 % |
| MOLA mapping 2 | 15.78 | 0.405 / 41.0 | 0.474 / 41.0 | 18.0 / 29.8 / 124 | live map: VALID 50 % |
| KISS mapping 1 | 18.05 | 0.406 / 41.3 | 0.382 / 42.9 | 17.9 / 32.4 / 123 | live map: VALID 37 % |
| KISS mapping 2 | 19.45 | 0.398 / 41.1 | 0.351 / 44.6 | 17.6 / 32.1 / 42 | live map: VALID 49 % |
| MOLA localization on saved `bag-mola` v2 | 15.78 | 0.405 / 41.0 | 0.468 / 41.3 | 15.5 / 22.3 / 120 | **VALID 75 %**, DEGRADED 82, no LOST/STALE |
| KISS localization on saved `bag-kiss` v2 | 17.88 | 0.390 / 41.1 | 0.339 / 44.1 | 18.7 / 35.3 / 124 | VALID 69 %, LOST 3 (last state LOST: DEGRADED > 3 s) |

- **Loop closure (bag).** The trajectory ends about 0.35–0.47 m and +41° from its start.
  - The yaw change matches the bag's IMU yaw change (−49° → −8°, BAG_FACTS), so this is probably
    the operator's real end pose, not drift.
  - The earlier unvalidated KISS estimate of "0.27 m from start" (BAG_FACTS) was not reproduced
    with the stack configuration.
  - Path length differs by estimator: MOLA 15.8 m (consistent across runs), KISS 17.9–19.5 m
    (varies run to run).
- **Save/reload.**
  - `map/save` wrote v1/v2 per map_id: `map.pgm`/`yaml`/`posegraph`/`data`, and for MOLA also
    `map3d.mm`/`.simplemap`. `map_meta.json` records the sha256 hashes.
  - The localization launch verified the hashes and reloaded the pose graph.
  - Bug found and fixed: the launch passed the version directory as `initial_map`, which crashed
    map_manager.
- **Mapping-mode monitor.** In mapping mode the monitor scores against the growing map. These
  numbers are a consistency check only and are not localization validity.
- **Resources on this PC.** The figures below are CPU % of one core (mean / p95) and RSS. They come
  from replaying the bag; sim figures were lower.
  - MOLA-LO: 59–78 % / 99–138 %, 215–224 MB. It drops about 0.8 % of frames ("worker busy").
  - KISS-ICP (Python wrapper): 123–139 % / 264–293 %, 113–115 MB. Processing per frame takes
    17–18 ms median and up to 40 ms.
  - slam_toolbox: 2–7 %, 47–62 MB.
  - monitor: about 6 %, 60 MB.
  - map_manager: about 4 %, 59 MB.
  - eval scan converter: about 8 %, 60 MB.

**Bugs found and fixed during evaluation**
- MOLA's `MOLA_NAVSTATE_ENFORCE_PLANAR_MOTION` does not constrain the published ICP pose. On the
  bag, |z| reached 0.11 m and roll/pitch 2.6°.
  - MOLA's `/tf` and pose output are now remapped to private `mola/tf_raw` and `mola/odom_raw`.
  - `mola_odom_planarizer` is the `odom → base_link` authority.
- The monitor's scan QoS changed from RELIABLE to BEST_EFFORT, because it was incompatible with
  sensor-data publishers.

**Recommendation.** Make **MOLA-LO** the default `odom_source`.
- In sim it has lower ATE (0.040–0.045 m vs 0.055–0.063 m) and odometry-only ATE about 3× lower.
- On the bag its path length is more stable, it uses about half of KISS's CPU, it gives the best
  reload VALID fraction, and it can save a 3D map.
- KISS-ICP (MIT) stays the permissively licensed fallback, with identical outputs.

**UNRUN / open**
- B2 adapter against a real `/sportmodestate`. It is mock-tested only; the message variant and
  topic must be confirmed on the robot.
- Bringup end-to-end with Agent B's preprocessing (`sensors/scan` from B). B's scan must be
  reliable and complete; see the converter finding above.
- Bringup sim with Agent F's `ultron_b2_sim`. The eval harness used the bridge directly and
  without `robot_state_publisher`.
- IMU fusion.
- Kidnap and blackout on live ROS. These are covered by unit tests only.
- Bag playback at rates other than 1.0.
- Real-profile override of slam_toolbox `min_laser_range` (0.3 < scan range_min 1.0 m; it logs a
  harmless warning).


## Agent D — Navigation, safety chain, control

Branch `om/b2-ros-stack-d`. Dev image `ultron-b2-dev:humble`, localhost only, domains 71 (sim), 80/81 (graph/bridge
tests); never domain 0. **Simulation and mock only: no hardware was contacted and the bridge has only run against
`mock_sport_server`. None of this is walking, perception or hardware evidence.** Run artefacts (`runs/b2_stack/d/`)
are local and not committed.

Chain verified: Nav2 → `nav/cmd_vel_raw` → velocity_smoother → `control/in/autonomy`; teleop → `control/in/teleop`;
`ops/hold` lock → twist_mux → `control/cmd_vel_muxed` → collision_monitor → `control/cmd_vel_safe` → motion_gate →
`cmd_vel` → sim_driver (`sim/cmd_vel`) | b2_sport_bridge (mock).

### Unit, graph and launch tests

`colcon test --parallel-workers 4 --packages-select ultron_b2_bringup ultron_b2_navigation ultron_b2_control
ultron_b2_interfaces ultron_b2_description` → **155 tests, 0 failures**. A later
`pytest src/ultron_b2_control/test` run gave **36 passed**; it includes the operator-enable graph test added afterwards.
Repo fast suite `python3 -m unittest discover -s tests` → **414 tests OK (22 skipped)**, no regression.

| Acceptance item | Result | Evidence |
|---|---|---|
| motion_gate conditions: HOLD, operator heartbeat ≤ 1.0 s, command age ≤ 0.3 s, non-finite, over-limit → zero (not clamped), no map, localization VALID/fresh/map match | PASS | `ultron_b2_navigation/test/test_gate_logic.py` |
| teleop_requires_localization defaults true; relaxed only when false | PASS | unit test + graph `test_teleop_requires_localization_by_default` |
| Unknown or stale active source ⇒ strictest (autonomy) | PASS | `test_unknown_source_is_strictest`, `test_stale_source_is_strictest`, graph `test_stale_command_and_no_source_stop` |
| Single `cmd_vel` publisher (`motion_gate`); only sim_driver subscribes; no `/api/sport/request` publisher in the sim chain | PASS | `test_chain_graph.py::test_single_cmd_vel_publisher` |
| Mux priority teleop > autonomy; `control/active_source` consistent | PASS | `test_mux_teleop_over_autonomy`, `sport_logic` `test_select_source_priority_and_hold` |
| HOLD zeroes `cmd_vel` within one control period (0.05 s) | PASS | measured 1.1 ms (earlier runs 0.6–1.3 ms). twist_mux does not publish on lock; the gate ticks on HOLD itself |
| Teleop with the gate closed (operator disabled, or heartbeat stopped) ⇒ zero | PASS | `test_teleop_zero_without_operator_enable[False/None]` |
| Stale command ⇒ zero | PASS | `test_stale_command_and_no_source_stop` |
| collision_monitor stops **both** autonomy and teleop (obstacle 0.4 m ahead) | PASS | `test_collision_monitor_stops_every_source[autonomy/teleop]`; mux output unchanged, safe/`cmd_vel` zero |
| Bridge `hardware_enable=false` ⇒ silent, Arm refused | PASS | `test_bridge_mock.py::test_hardware_enable_false_is_silent` |
| Bridge disarmed ⇒ 0 requests; armed + stream ⇒ Move at rate | PASS | 45 Move at 19.6 Hz (20 Hz configured) |
| Stream stops ⇒ exactly one StopMove ≤ watchdog + 0.05 s | PASS | 1 StopMove, 307 ms after the last `cmd_vel` (limit 350 ms) |
| Clamps / acceleration limits | PASS | `test_sport_logic.py::test_clamp_and_accel` and the mock stream check |
| Non-finite ⇒ single StopMove + latched fault | PASS | `test_nonfinite_latches_fault_single_stop` |
| Wrong domain ⇒ refuse; `target:=robot` off domain 0 ⇒ refuse | PASS | exit code 2, no requests |
| API ids from pinned `unitree_ros2` @668d1ec (Move 1008, StopMove 1003, B2 sport client header) | PASS | read by hand from the pinned checkout (`deps.repos` @668d1ec5, `example/src/include/common/ros2_b2_sport_client.h`, cited in `sport_logic.py`); `test_api_ids_pinned` freezes the constants and the Move JSON |

### Simulation, full chain (N1/N2)

Runner: `sim_nav_cases` (NavigateToView client on `/ultron/sim/nav/navigate_to_view`). The thresholds are the
pre-registered `run_navigation.ACCEPT` values. Ground truth is used for scoring only. Map: `runs/b2_stack/d/map_seed7`
(map_id `ultron-hall-af1db9bbd8d9` v1). **TEMPORARY glue** until F/C deliver:
- the legacy `sim_bridge` with its cmd_vel input on `sim/cmd_vel`;
- slam_toolbox localization and `localization_monitor`;
- `sim_glue`, which relays scan → `sensors/scan`, odom → `state/odom`, and JSON → `state/localization` msg.

`odom_source:=sim` only. The `odom_source:=mola` repeat is **UNRUN** (waiting for C).

Full run `runs/b2_stack/d/nav_all2` (12 cases, one stack instance): **11 PASS, 1 FAIL**.

| Case | Result | Measured |
|---|---|---|
| reach_near (2.5, 5.5, 0) | PASS | REACHED, settled; true error 0.164 m / 0.014 rad |
| reach_far (9.6, 4.5, −π/2) | PASS | REACHED, settled; 0.187 m / 0.024 rad |
| reject_occupied | PASS | REJECTED `TARGET_FOOTPRINT_OCCUPIED`; 0.0 m motion |
| reject_outside | PASS | REJECTED `TARGET_OUTSIDE_MAP`; 0.0 m motion |
| unreachable (obstacle on target) | PASS | TIMEOUT at 60.6 s, backend confirmed cancel; no motion after |
| new_obstacle 1.6 m ahead | PASS | replanned, REACHED; 0 collisions |
| cancel | PASS | CANCELLED; last motion 0.70 s after cancel |
| operator_inhibit | PASS | gate `OPERATOR_DISABLED` 0.06 s; CANCELLED; stopped 0.66 s |
| localization_loss (3 s lidar blackout) | PASS | gate `LOCALIZATION: STALE` 0.48 s; CANCELLED; 0.0 m motion while invalid; last motion 1.26 s after blackout start (legacy 1.2 s; not a pre-registered check) |
| teleop_hold (extra) | PASS | teleop turned 1.09 rad through the full chain; HOLD → gate 0.06 s, still 0.38 s later |
| teleop_no_localization (extra) | PASS | blackout ⇒ gate `LOCALIZATION…`, 0.0 rad turned under teleop |
| teleop_collision (extra) | **FAIL** | see below |

teleop_collision in `nav_all2`:
- **What happened:** after 11 earlier cases, placing the test obstacle 1.8 m ahead dropped the legacy scan/map match
  score from about 0.99 to 0.67, and stayed low after the obstacle was removed (pose shifted by about 0.26 m). The gate
  inhibited teleop (DEGRADED → LOST) before collision_monitor engaged, so the check "collision_monitor limited teleop"
  could not be shown.
- **Safety:** the system failed closed with 0 collisions.
- **Isolated reruns:** `nav_tc1` and `nav_tc2` (teleop_hold + teleop_collision): **2/2 PASS**. collision_monitor limited
  a 0.3 m/s teleop command to 0.04 m/s, and the robot halted 1.02 m centre-to-centre from the obstacle with 0
  collisions. The final hold came from the gate (localization DEGRADED near the unmapped box), which is recorded in
  the case output.
- **Coverage:** the deterministic hard zero for teleop is covered by the graph test above.
- **Open:** localization robustness to close unmapped obstacles is open for Agent C.

Findings fixed during this work (raw runs kept locally):
1. **`nav_all1`, `nav_retry1/2`: slowdown zone throttled rotation.** With a Humble *slowdown* rectangle, a new obstacle
   inside it also scaled in-place rotation. RPP and the rotation shim accel-limit against *measured* odometry, so the
   replanning turn converged to about 0.05 rad/s. The unmapped obstacle then eroded the scan-match score, localization
   went DEGRADED, and the gate cancelled (new_obstacle FAIL). Replaced by a footprint **APPROACH** circle (r 0.6 m,
   1.5 s), which does not throttle rotation in place.
2. **`nav_retry3`: stop zone blocked the turn away.** A 0.75 m stop rectangle was entered while the velocity smoother
   decelerated. Humble stop zones also block turning away, so the run deadlocked until Nav2 FAILED. The stop zone was
   shrunk to 0.65 × ±0.45 m (last resort inside the approach layer). Then new_obstacle REACHED (`nav_retry4`, `nav_all2`).
3. **Nav2 startup without TF.** Nav2 Humble logged errors on SIGINT when it was stuck activating without TF. Lifecycle
   autostart is now off; `nav_contract_server` requests STARTUP once `/clock` > 0 and `map → base_link` exist.

Limitations / TO_VERIFY:
- Collision polygons, limits, watchdog and the footprint are PROPOSED from the sim circle (r 0.55 m); the real B2 +
  payload footprint is TO_VERIFY.
- In Humble, collision_monitor skips a source older than `source_timeout` (not fail-closed). Scan freshness is enforced
  upstream through localization STALE for autonomy and for teleop with the default flag. The later opt-in sim mapping
  override adds its own proposed scan-freshness gate; it is not evidence of full obstacle coverage or hardware safety.
- A Humble stop zone blocks all motion, including turning away; recovery is clearing the obstacle or a human action.
- One map and one hall; static scene apart from test obstacles.
- `nav2_real.yaml` was not run (no real sensors); spin/backup are not loaded for real.
- `state/map_info` is assumed to be Agent C's topic name. Without it, the map comes from `map_meta`.
- STVL (`use_stvl:=true`) is UNRUN.
- Teleop launch (joy/keyboard) was not exercised with devices (no input devices in the container).

## Agent E — Mission, exploration, ladder search
Revision: branch `om/b2-ros-stack-e`, code at `22b2ca7` (base `fb9f092`; C/D/F not landed).
Environment: host without ROS; ROS tests in `ultron-b2-dev:humble` via `ros2_ws/scripts/dev.sh` (domain 71,
`ROS_LOCALHOST_ONLY=1`). No hardware, robot network or bag touched. **Simulation/mock results only. Oracle
detections are simulation ground truth (labelled ORACLE), not perception evidence. No verdicts produced;
`AUTOMATED_PASS` policy unchanged (pre-screening only).**

| Check | Command | Result |
|---|---|---|
| Build | `colcon build --symlink-install --parallel-workers 4 --packages-up-to ultron_b2_mission ultron_b2_perception ultron_b2_bringup` | PASS |
| colcon test (perception, mission, bringup) | `colcon test --packages-select ultron_b2_perception ultron_b2_mission ultron_b2_bringup && colcon test-result --all` | PASS 125 tests, 0 failures, 1 skipped (full-sim e2e, UNRUN) |
| State machine: inhibit (mission hold, `ops/hold`, operator enable lost/stale, localization lost/stale, map mismatch) in PATROL/EXPLORE/DETECT/APPROACH/SETTLE/CAPTURE/RETURN_BASE ⇒ goal cancelled, no goals sent, late results ignored, resume with reason; loc loss timeout ⇒ AWAIT_OPERATOR; hold timeout; resume refused while causes active; abort | `ultron_b2_mission/test/test_mission_core.py` | PASS 48 (pure Python, fake nav/capture) |
| Unreachable view poses ⇒ ladder `LADDER_UNREACHABLE` (not inspected); walled-in ladder; return-base failure ⇒ AWAIT_OPERATOR | `test_mission_core.py` | PASS |
| Frontiers bounded by zone/keepout; unreachable frontiers reported separately; coverage gaps (explorable unknown vs unreachable, ladder gaps); view-planner rejection reasons; line of sight | `ultron_b2_mission/test/test_planning.py` | PASS 9 |
| Tracker: stationary keeps ID, NEW, AMBIGUOUS not merged, MISSING | `ultron_b2_perception/test/test_tracker.py` | PASS 7 |
| Stale TF at image stamp dropped (real `tf2_ros.Buffer`); oracle projection/occlusion labelled ORACLE; yolo/owlv2 without weights ⇒ UNAVAILABLE | `ultron_b2_perception/test/test_detection_localization.py` | PASS 7 |
| Mission e2e vs **mock** NavigateToView server (real `mission_manager` + `capture_coordinator` processes, fake map/localization/candidates/images): operator-enable drop during an INSPECT_VIEW goal cancels it, HOLD + `ops/hold` true, no new goals; re-enable resumes; 2 ladders captured, evidence + `events.jsonl` + registry rows written; no Twist publishers | `ultron_b2_mission/test/test_mission_e2e_mock.py` | PASS (mock nav teleports; not navigation evidence) |
| `mission.launch.py`: placeholder outside `mode:=mission`; sim ⇒ oracle_sim detector; live ⇒ never oracle; `sim.launch.py mode:=mission` graph starts the 5 nodes under `/ultron/sim`, no `[ERROR]`/Traceback | `ultron_b2_bringup/test/test_mission_launch.py` | PASS 6 |
| Existing bringup launch tests (`mode:=mapping` stubs, replay excludes mission) | `test_sim_launch.py`, `test_launch_structure.py`, `test_preflight.py`, `test_tf_authority.py` | PASS (no regression) |
| Repo fast suite | `PYTHONPATH=src python3 -m unittest discover -s tests` (host) | 414 run, 74 skipped, 2 errors — identical to base `fb9f092` (host lacks `reportlab`/dashboard deps) |
| **Full-sim mission e2e** (C localization+map, D nav server + twist_mux, F RGB-D sim) | `ULTRON_E2E_SIM=1 python3 -m pytest ros2_ws/src/ultron_b2_mission/test/test_mission_sim_e2e.py` | **UNRUN** — C/D/F not landed |
| Learned detector (yolo/owlv2) | — | **UNRUN** — no weights in repo |

## Agent F — Sim parity, visualization, integration

### Part 1: sim wrapper, viz, recording (2026-11-28, branch `om/b2-ros-stack-f`)

Environment: dev container `ultron-b2-dev:humble` (unchanged; it already has mujoco 3.x, Pillow,
websockets, foxglove_bridge, domain_bridge, rosbag2 mcap and rviz2). Domain 71, loopback, no
hardware. All results are SIMULATION: kinematic base plus MuJoCo raycast/render. This is not
walking, real perception or hardware evidence. Artifacts are in `runs/agent_f/` (git-ignored).

| Check | Result |
|---|---|
| `colcon test` interfaces, description, sim, viz, bringup | 108 tests, 0 failures |
| Repo suite `PYTHONPATH=src python3 -m unittest discover -s tests` | 414 run, OK (22 skipped) |
| `sim.launch.py mode:=mapping viz:=both record:=minimal`: contract rates (`topic_probe`, 20 s) | `/clock` 50.2, `sensors/lidar/points` 10.05, `sensors/scan` 10.0, `sensors/imu/data` 50.0, `state/odom` 50.0, `sim/ground_truth/base_pose` 50.0, cam_head color/depth `image_raw`/`image_rect_raw` 10.05/10.0, both `camera_info` 10.0, `sim/oracle/cam_head/ladder_labels` 10.1 Hz |
| `tf_authority_check` (10 s, during the run above) | 8 frames, 0 violations. `base_link→sensor` frames come only from robot_state_publisher; sim_bridge static TF is disabled |
| Camera (MuJoCo EGL, 640×360) | 516 frames, 4 skipped while busy; render mean 52 ms, first-frame max 486 ms. Centre depth matched `mj_ray` within 1 mm |
| cmd_vel reaction (`test_sim_bridge_graph.py`) | 0.3 m/s Twist published **directly** on `/ultron/sim/cmd_vel` for 3 s: moved 0.84 m, twist vx 0.318, stopped after the 0.5 s timeout. Agent D's motion_gate is not merged, so the gated path is UNTESTED here |
| Scenario service `sim/scenario` | `ladder_hide` applied (ground truth updated); unknown command rejected |
| Foxglove whitelist (`foxglove_probe`, WebSocket, subscribed to all) | 15 channels advertised, all whitelisted (`viz/*`, scan, odom, map, diagnostics, status, `/tf`, `/tf_static`). No raw lidar, raw images, ground truth, oracle or cmd_vel. 0 services. 2.53 Mbit/s total |
| viz_throttle | points 6.99 MB/s → 0.20 MB/s (2 Hz, voxel 0.10 m); image 6.64 MB/s → 0.074 MB/s (4.4 Hz JPEG) |
| domain_bridge 71 → 42 (`topic_probe` in domain 42) | Only `/ultron/viz/*`, `/tf`, `/tf_static` (plus ROS-internal `/rosout`, `/parameter_events`). 2.59 Mbit/s total vs 172.8 Mbit/s in domain 71 |
| Record (mcap + zstd) | minimal: 1.2 MiB / 52 s, 7 topics. debug: 0.74 MiB / 23 s, 13 topics. full: 143 MiB / 23 s incl. raw lidar and images. `ros2 bag info` reads all three |

Findings:
- **Best-effort readers lose large samples on loopback.** Raw clouds (~0.78 MB) and images (~0.69 MB)
  were never delivered to a `SensorDataQoS` (best-effort) subscriber with the host's default
  `rmem_max` of 212 KB. RELIABLE readers receive them at full rate. `viz_throttle` now reads RELIABLE
  by default. **Other agents' sensor subscribers in sim (e.g. B's preprocess) should use RELIABLE
  depth-1, or the integration should raise the socket buffers.** Not fixed in the shared DDS profile.
- Stop launches with SIGINT. From a non-interactive script, background jobs ignore SIGINT unless you
  use `set -m`. A SIGTERM'd recorder leaves no `metadata.yaml`.

UNRUN: zenoh-bridge-ros2dds (not installed; configs generated only), Isaac launcher (stub), live
domain-0 bridge, laptop-side RViz display check (no display), Orin, and the full-system acceptance
(part 2).

## Sensor bringup and registration guard checkpoint

At local `om/b2-ros-stack` HEAD `6a7a6bf` plus uncommitted registration-guard
changes, in the existing Humble dev image with a private Docker bridge, domain
71 and localhost-only DDS, the perception package and mission launch tests
passed: **28 passed**. This includes a ROS graph check that a localizer with
the default unregistered-depth setting counts `DEPTH_NOT_REGISTERED` and emits
no observations. The launch tests check that only the simulated mission
enables the co-located-camera assumption. This does not test a real registered
depth stream.

An isolated `sim mode:=mapping odom_source:=sim` sensor probe counted, over
10 wall seconds: clock 499, lidar 100, scan 99, IMU 500, color images 95,
depth images 96, color camera-info 96 and simulated odometry 500. These are
delivery counts, not accuracy or full-mission evidence. The test container
was explicitly stopped after the probe because the background launch did not
exit on SIGINT; the wrapper exited 143, so this run does not demonstrate clean
shutdown. No hardware or robot network was contacted.

With the subsequent uncommitted simulation-only oracle pixel-mask change, the
perception and mission launch suite passed **30 tests** on rerun; an initial
run failed on a localizer shutdown traceback. A graph regression verified that
a one-nanosecond-mismatched depth frame is not used and that a matching frame
excludes nearer non-ladder pixels. A deterministic 80-pose-attempt rendered
diagnostic (`ultron_b2_perception/tools/eval_oracle_depth.py`, seed 42) produced
133 paired estimates and 5 rejections. Compared with simulator ladder centers,
box-only depth had median/max error 0.313/6.544 m and 39 errors over 0.65 m;
the oracle-mask path had 0.388/0.708 m and 1 error over 0.65 m. This comparison
includes only cases accepted by both paths, uses privileged labels and ground
truth, and measures surface-to-center offset, not physical accuracy. It does
not prove that identity proliferation, navigation or the full mission is fixed.

The localizer also suppresses absence checks if any detection in that frame
cannot be localized; a ROS graph regression reproduced the prior false
`VIEW_CHECK` and passed after the change. The focused perception and registration
tests passed 26/26, including refusal of oracle masks outside simulation and rejection
of a nonfinite camera matrix after an earlier valid one.

An explicit `sim_teleop_without_localization:=true` option was added for
simulation mapping only; it leaves the default unchanged and does not apply to
live or mission mode. On an isolated domain-71 graph, an enabled simulated
heartbeat and teleop command moved the kinematic odometry by over 0.06 m, loss
of the heartbeat inhibited the gate with zero output, and a 2D map and pose
graph were saved to a temporary directory. The scope/graph suite passed 4/4.
This tests neither physical motion nor mapping completeness. These checks ran
while a separate full-mission diagnostic and another dev container were active;
resource contention is a confounder for that mission run.

On the later uncommitted revision, the focused gate, perception and mission-launch
suite passed **50 tests**. The rebuilt bringup package's registered simulation
mapping test passed **5 cases**, including a simulated lidar blackout causing
`SCAN_MISSING_OR_STALE` with zero gated velocity, recovery when scans resumed,
and zero output on operator-heartbeat loss. An earlier run failed because the
new scan guard incorrectly expected `base_link`; the actual scan is in
`base_footprint`, and the rerun used the corrected frame. The scan guard checks
freshness and at least one valid return, not sensor coverage, free space or
real-world safety.

The final combined localization, control, gate, perception and bringup
regressions passed **88 tests**. An earlier combined run failed on an
`active_source_monitor` rclpy conversion exception during shutdown; the
monitor now suppresses that specific exception only when the ROS context is
already shut down, with a regression ensuring live-context and unrelated errors
still propagate. This does not resolve every shutdown traceback seen in the
full mission diagnostic.

The subsequent full mission diagnostic (`runs/oracle_mask_e2e_20261128/`,
private domain 71) **failed**, not an acceptance pass. It reached a moving
inspection goal; the injected HOLD produced 54 zero-output samples. It captured
13 simulated views and handed off six simulated assessments for human review,
but after localization degraded and became LOST it entered `AWAIT_OPERATOR`
at 599.7 simulated seconds instead of returning a mission result. The last
bridge status reported 16,082 rejected simulated collision attempts; the
registry contained 12 candidate assets in the seven-ladder hall scenario.
These are not physical collisions or physical inspection results. The localizer
process in this diagnostic started before the later absence-check and invalid
calibration fixes, and concurrent development containers add a resource-contention
confounder. Shutdown tracebacks were also observed. Do not extrapolate this
diagnostic to the final code or treat HOLD behavior alone as M6 acceptance.
The localization log also showed buffered scan timestamps preceding a STALE
transition being processed during revalidation. A later uncommitted monitor
change rejects such scans until post-STALE data arrives; its focused localization
and replay-clock tests passed (11 unit tests plus one isolated ROS clock test).
This change was not in the diagnostic above and has not been shown to fix the
mission's localization loss or collision attempts.

The monitor now also drops scans outside the configured scan/pose freshness
limits before they can refresh receipt time or be scored, in sim, replay and
live modes. This prevents a backlog or far-future timestamp from briefly
revalidating stale localization; it does not relax the existing limits. Focused
monitor and replay-clock tests passed (14 cases, including the isolated ROS
clock graph).

The next diagnostic (`runs/final_e2e_20261128/`, private domain 71) also
**failed**: it entered `AWAIT_OPERATOR` at 783.6 simulated seconds after
localization degraded and became LOST. The HOLD observation contained 54
zero-output samples. The last bridge status reported 1,404 rejected
simulated collision attempts. Evaluation-only ground-truth samples placed
all recorded collision increments at approximately (5.559, 8.550) m,
facing 2.252 rad; a separate geometry check identified the blocking
simulated footprint as `ladder_04`. The current localization node acquired
additional duplicate/out-of-order scan safeguards after this diagnostic
started, so this is not a test of the final code.

A targeted sim-only teleop graph reproduced this episode: after placing the
kinematic base 0.25 m before that pose and sending 0.1 m/s, the original
configuration reported 140 rejected simulated collision attempts. A scan
projection at the contact pose showed no points inside the rectangular stop
zone and three within 0.75 m in the existing 0.45–1.00 m height band. This
does not establish why every obstacle case fails, nor does it validate a
physical lidar. The simulated driver's conservative ladder footprint and its
visible geometry are not identical.

The common collision-monitor configuration is unchanged for non-simulation
drivers. For `driver:=sim` only, an override sets the proposed circular
approach radius to 0.85 m instead of 0.60 m. In the targeted replay of that
pose, the gated command first moved and then slowed, with no reported rejected
collision attempts through the sampled motion interval. This is a conservative
simulation-specific mitigation of one pose, not proof of obstacle coverage,
walking stability, real B2 clearance or full-mission acceptance. The combined
localization, control, navigation, perception, snapshot and bringup tests
passed **106 cases**; a separate isolated replay-clock graph passed.

With the sim-only 0.85 m margin and the newer scan ordering guard, a further
full mission run (`runs/margin_e2e_20261128/`, private domain 71,
`odom_source:=sim`) also **failed**: localization became LOST and the mission
entered `AWAIT_OPERATOR` at 94.0 simulated seconds. The last bridge status
reported zero collision attempts through 94.06 seconds, and the HOLD window
had 54 zero-output samples. The test stopped far earlier than the previous
collision episode and did not complete exploration or return to base; zero
collision attempts here is not acceptance evidence. The run repeatedly
observed scan/pose freshness failures and a scan/map score below 0.70.

A repeat using the same saved map with its MOLA odometry source
(`runs/mola_margin_e2e_20261128/`, private domain 71) also **failed**, before a
moving inspection goal or HOLD injection. At the final bridge status, simulation
time was 159.06 s, simulated odometry distance was zero and collision attempts
were zero. The mission entered `AWAIT_OPERATOR` after repeated scan/TF
freshness failures. Nav2 logged transform extrapolation errors followed by
backend goal success at a pose away from the goal; the navigation contract
must independently verify localized pose, and the affected first goal was
cancelled during a localization inhibit. MOLA reported worker-busy scan drops.
This run does not establish that the map/odometry pairing is the root cause or
that either odometry choice meets mission acceptance.

With the final freshness guard, `runs/fresh_final_e2e_20261128/`
(`odom_source:=sim`) also **failed**: the mission entered `AWAIT_OPERATOR` at
189.5 simulated seconds after a scan/map score of 0.69, followed by DEGRADED
and LOST states. Its last bridge status reported 4.781 m simulated odometry
and zero collision attempts, but the run ended before the previously observed
ladder-edge collision. The injected moving HOLD had 54 zero-output samples;
the events recorded four simulated capture results and two assessment
requests. These are partial simulation observations, not mission acceptance,
real perception or inspection results.

For a low-score scan from `runs/loc_probe_e2e_20261128/`, the saved pose
scored 0.670 against the map; an **offline evaluation-only** grid search found
a nearby pose (approximately +0.10 m x, +0.10 m y, -0.10 rad) with score 1.0.
This indicates alignment sensitivity for that scan, not a proven correct pose
or an automatic recovery method. No ground truth or searched pose was fed to
localization or control. The older MOLA evaluation map was built with a
different 2D scan projection from the integrated bringup.

A new SLAM Toolbox map was built using the actual bringup scan pipeline and
simulated odometry (`runs/bringup_map_probe_20261128/`). Its scripted survey
was **simulation-only**, bypassed the normal gated teleop command chain, and
reported zero rejected collision attempts; it is not a safety validation.
The map uses sensor/odometry estimates, not ground truth. With that map,
`runs/matched_map_e2e_20261128/` still entered `AWAIT_OPERATOR` at 96.6 sim s
after repeated stale scans and low scan/map score; its final status reported
2.756 m odometry, zero collision attempts and 54 zero-output HOLD samples.
Denser experimental SLAM scan matching (0.05 m, 0.05 rad, 0.1 s) was verified
on the running sim node but also failed at 104.2 sim s
(`runs/dense_slam_e2e_20261128/`). That experimental setting was removed.
Neither run reached the former ladder-edge collision, so the zero counts do not
establish full-route obstacle safety. The matching map and denser matching do
not, on their own, resolve mission localization.

With the same-pipeline map, MOLA odometry and a slower simulation rate of 0.5,
`runs/slow_mola_e2e_20261128/` remained active longer, but was interrupted at
873.08 simulated seconds with no mission result. Its last status showed zero
rejected collision attempts and 9.907 m simulated odometry; the distance had
not increased between sampled statuses at 379 and 839 simulated seconds near
the previous ladder-edge region. Multiple inspection goals timed out or
failed. The moving HOLD contained 36 zero-output samples. This is an interrupted
diagnostic, not acceptance. It ran before the later planning-clearance change.
Nav2 and mission planning now use a proposed **simulation-only** 0.90 m
clearance, exceeding the simulated collision-monitor approach radius of 0.85 m,
to reduce planning into the monitor's stopping envelope. The physical simulated
footprint remains 0.55 m; the real profile is unchanged. This may reject more
views and routes and does not prove general collision avoidance.

With the 0.90 m simulated planning clearance, the shorter
`runs/clearance_e2e_20261128/` diagnostic reached its deliberately limited
wall-time observation deadline at 373.06 simulated seconds without a mission
result. It reported 19.185 m simulated odometry, zero collision attempts,
12 simulated capture results, six assessment requests and 36 zero-output HOLD
samples. No exploration goal was sent. An offline check of this map found two
reachable frontiers with 0.55 m clearance, but none within the original 1.5 m
goal-search radius with 0.90 m clearance; increasing the search radius to
2.0 m found one. The sim mission now uses that proposed wider frontier search,
without reducing clearance or treating unobserved space as covered. Frontier
goals are also explicitly restricted to the patrol-zone mask, including its
keep-outs. These bounded findings are not full mission acceptance or physical
inspection evidence.

The subsequent `runs/fair_frontier_e2e_20261128/` full-acceptance attempt
with the wider search and MOLA at 0.6x failed: it reached `AWAIT_OPERATOR`
at 284.0 simulated seconds when navigation did not acknowledge a stop.
Repeated localization degradations and controller map-to-odom TF errors
preceded this. Its last bridge status at 285.06 simulated seconds reported
5.972 m simulated odometry and zero rejected collision attempts; four
simulated captures and two assessment requests occurred. It sent no
exploration goal and did not return to base. The asserted HOLD had 40
zero-output samples. The frontier change therefore has not passed the full
mission gate, and the zero collision count is only evidence for this partial run.

The `runs/fair_frontier_slow_e2e_20261128/` attempt used 0.5x simulation.
After three simulated assessment handoffs it sent a frontier goal and
reported that goal reached and settled. It then entered `AWAIT_OPERATOR`
at 195.7 simulated seconds: after localization briefly degraded, the
cancelled navigation goal did not obtain a stillness acknowledgment.
There was no mission result or return-to-base goal. The last bridge status
reported 11.027 m simulated odometry and zero rejected collision attempts;
36 observed HOLD output samples were zero. There were no recorded persistent
`Transform data too old` messages in this run. This confirms a frontier
goal in one run, not full acceptance, stable localization, or hardware safety.

Another 0.5x attempt, `runs/stop_diag_e2e_20261128/`, reached
`AWAIT_OPERATOR` at 469.6 simulated seconds after a cancellation without a
stillness acknowledgment. It recorded 12 simulated captures, six assessment
requests, two failed frontier goals and no return to base. Last bridge status
reported 24.437 m simulated odometry and zero rejected collision attempts.
Around the final stop the recorded gated output was zero, while finite-difference
MOLA odometry fluctuated around the stillness limits. The independent recorder
saw one sample within both limits between the cancel event and the
`AWAIT_OPERATOR` event and three in the following second; it does not establish
which samples the navigation server observed before its timeout. This does not
establish physical stopping.

The navigation stop acknowledgment now requires an odometry sample both
received and sensor-stamped after the stillness wait begins, in addition to
the existing freshness and speed checks. This closes a pre-wait-sample race;
neither the stop timeout nor the stillness limits were relaxed. The 59 focused
navigation, control-chain and mock-mission tests passed after this change.

The MOLA planarizer now waits for an ordered pose pair before publishing a
zero-input-twist estimate, rejects duplicate/out-of-order and excessively
future-stamped poses, and clears its differentiation history on clock
discontinuities. This avoids turning a non-increasing timestamp into a
fabricated zero speed; its proposed 0.5 s future allowance is not a hardware
calibration. A ROS replay-clock graph confirmed backward and large forward
jumps clear the history, and focused odometry/navigation tests passed. These
checks do not prove the derived velocity is accurate enough to confirm real
stopping or establish full mission acceptance.

The subsequent `runs/ordered_odom_e2e_20261128/` attempt exercised the
stricter acknowledgment and ordered MOLA odometry. It reached
`AWAIT_OPERATOR` at 523.9 simulated seconds when a cancelled view goal did
not obtain stop acknowledgment. The navigation server recorded 37 fresh
post-wait odometry checks and a last speed of 0.0222 m/s, above the 0.02 m/s
limit; this is not evidence of physical movement or a reason to raise the
limit. The run had eight simulated capture results, four assessment requests,
one frontier goal that did not settle, no return, and no mission result.
The last bridge status reported 30.748 m simulated odometry and zero
rejected collision attempts. Full mission acceptance remains failed.

The `runs/kiss_mission_e2e_20261128/` comparison used the existing KISS-ICP
odometry option and the same map at 0.5x. It entered `AWAIT_OPERATOR` at
38.0 simulated seconds when a view goal lacked stop acknowledgment; the server
logged 36 fresh post-wait odometry checks and last speed 0.0464 m/s. The last
bridge status at 39.04 simulated seconds reported 1.097 m simulated odometry
and zero rejected collision attempts. There was no capture or completed mission.
This result does not establish a general comparison of the two estimators.

After that comparison, KISS-ICP was also changed to reject non-increasing
and excessively future-stamped clouds and to wait for an ordered pose pair
before publishing derived twist. On a backward or large forward ROS-clock
jump after it has started, the stateful KISS estimator stops publishing and
requires a node restart; it must not silently reuse the old ICP map. Focused
tests and a replay-clock graph cover these behaviors. The KISS mission
comparison above predates these changes.

With the ordered KISS changes, `runs/kiss_ordered_e2e_20261128/` likewise
entered `AWAIT_OPERATOR` at 76.1 simulated seconds after a stop was not
acknowledged. The last bridge status reported 3.427 m simulated odometry
and zero rejected collision attempts; no capture or completed mission was
recorded. The server reported 31 fresh post-wait odometry checks and a last
speed of 0.1995 m/s. This partial run is not an acceptance pass.

The simulated Nav2 yaw-goal tolerance was subsequently tightened from 0.25
to 0.18 rad, so it is no looser than the mission's 0.20 rad requirement.
The XY tolerance already met that relation. The real Nav2 profile is
unchanged. This addresses a configuration mismatch, but does not establish
why prior goals failed to settle or solve the stop-acknowledgment failures.
The combined launch, odometry and stop regression tests passed; the full
mission has not been rerun with the yaw change.

Separately, the isolated replay-clock graph passed. The registered
mapping-teleop graph also passed, while the registered mission launch graph
initially failed on a shutdown-only rclpy conversion traceback in
`cloud_to_scan`. The known conversion exception is now suppressed only after
ROS shutdown, as already done for `cloud_filter`; both live-context and
unrelated errors still propagate. The focused regression and registered mission
launch graph passed on rerun. The workspace-wide `colcon test-result` also
reported older external vendor-package lint results; those were not changed.

`sim_snapshot` now saves one color PNG and a SHA-256/provenance sidecar from
the fixed simulation topic without sending velocity. Its output does not
authenticate the publisher or assert settling, label readability, inspection
completeness or a checklist verdict. The mapping graph produced a nonuniform
simulated PNG and the standalone utility tests passed. No generated capture
is hardware evidence.

## M6 — Full-system simulation acceptance
_Not assembled. Reviewer decision: pending (human)._

### Integration checkpoint (not accepted)

- Simulation branch `om/b2-ros-stack`, revision `f7182d1`: scan buffering reduced observed
  SLAM filter overflows from 20 to zero in the measured run, but the permanent TF freeze's
  root cause is unproven. Navigation passed 8/12 cases; the full mission failed after a
  `GOAL_ALREADY_ACTIVE` cancellation race and captured no ladders. The final simulation-only
  launch scoping passed 13 tests but has not been rerun in the integrated stack. Localization
  and gate tests passed 48. Artifacts remain local and uncommitted in
  `ros2_ws/sim_tf_blocker_20261128/`.
  The mission core cleared its active goal when requesting cancellation and could send a replacement
  on HOLD release before the navigation server finished the prior goal. The mission manager now
  defers replacement goals until the previous result, drops invalidated deferred goals, and enters
  AWAIT_OPERATOR if a cancelled goal does not acknowledge a stop. A delayed-cancel mock regression
  passed both acknowledged and unconfirmed-stop cases; the mission package reported 63 passed and
  one skipped.
- Post-merge integrated mission attempt at `bac1bf7`, using the saved MOLA map and
  isolated simulation: **failed** before a moving inspection goal could be observed, so
  the moving-HOLD and full mission assertions did not run. The controller's map-to-base TF
  lookup stayed at approximately 22.85 s as simulation time advanced; Nav2 logged goal
  success despite that TF error, while the navigation contract rejected distant inspection
  goals as not settled. One localization-stale HOLD triggered cancellation; the log shows
  the next Nav2 goal was sent after the preceding result, with no `GOAL_ALREADY_ACTIVE`
  observed. This is partial evidence, not full validation of the cancellation fix. The
  mission ended with gaps and no inspection capture; the freeze's cause remains unproven.
  Artifacts are local under `ros2_ws/runs/sim_integrated_result_bac1bf7/`.
  The dev image has Nav2 1.1.20, tf2 0.25.23 and tf2_ros 0.25.24. The upstream
  [geometry2 issue 995](https://github.com/ros2/geometry2/issues/995) reports a
  similar persistent TF-listener stall and a suspected lock inversion for Humble tf2
  0.25.23. An isolated comparison with source-built tf2/tf2_ros 0.25.20
  (`518e0801d419ba1bcb24cfbe039a99903fd2d710`) reached two inspection views and captured
  two simulated frames after a moving HOLD; its 54 post-allowance HOLD command samples were
  zero. It still failed in AWAIT_OPERATOR after a cancelled goal returned without a stop
  acknowledgment. Artifacts: `ros2_ws/runs/sim_tf2_02520_result/`. This single mixed-ABI
  comparison supports further investigation but does not establish a root cause or validate
  a downgrade. Hardware use remains NO-GO.
- A subsequent experimental-overlay mission with the cancellation-during-settling fix
  moved, stopped during HOLD (54 sampled commands zero after the allowance), resumed and
  captured one simulated view. It did not complete within the test's 450 s result window,
  which was shorter than the mission's 900 s budget. Localization STALE/DEGRADED holds,
  Nav2 failures and goal timeouts persisted; no full mission acceptance is claimed.
  Artifacts: `ros2_ws/runs/sim_cancel_fix_result/`. The navigation fix has focused tests;
  that run did not demonstrate cancellation specifically during settling.
  The mission manager now also requires a stop acknowledgment for non-rejected navigation
  results, even if cancellation originated at the gate rather than the mission. A busy-goal
  rejection or an unconfirmed stop routes to operator review. An unsettled view is never captured;
  another view may be tried only after a fresh-odometry stop acknowledgment. These behaviors are
  mock-tested, not full-system acceptance.
- A full-budget attempt with the experimental overlay and mission safety guards stopped in
  AWAIT_OPERATOR after two simulated view captures: the next view was reported REACHED but not
  settled and lacked stop acknowledgment. The moving-HOLD probe recorded 54 zero-output samples.
  The subsequent independent stop check on settle expiry has not yet been validated in this
  full simulation. Artifacts: `ros2_ws/runs/sim_full_budget_result/`.
- The subsequent full-budget experimental-overlay attempt completed `DONE_WITH_GAPS` after
  exceeding its 900 s mission budget and reached the return-base goal settled at 952.9 s.
  The acceptance test **failed** because no exploration goal was sent or reached: all 69
  non-base goals were inspection views. Of 47 view results, 24 were settled REACHED, 18 were
  unsettled REACHED, four were rejected and one was cancelled; other goals were cancelled and
  had late results ignored. HOLD cancelled the selected goal, resumed, and all 54 sampled
  post-allowance gated commands were zero. The test stopped at the exploration assertion, so
  its later publisher-authority assertion did not run.
  The summary reported 116.03 m² observed, remaining unknown and unreachable areas, and
  incomplete coverage. It listed 52 known ladder IDs and 12 captured IDs, while the hall
  scene contains seven simulated ladders: these IDs and captures do not establish 12 distinct
  ladders or successful search. Candidate association/localization needs investigation;
  its cause is not yet established. The bridge's final status also reported 28 simulated
  collision-stop events; these represent rejected simulated motions, not physical collisions,
  and require investigation before acceptance. The run used ORACLE detections and the unvalidated mixed-ABI
  tf2 0.25.20 diagnostic overlay, not a supported hardware configuration. Artifacts remain local
  under `ros2_ws/runs/sim_stop_ack_result/` and `ros2_ws/runs/sim_stop_ack_home/`.
- Two independent perception defects found while reviewing this run are fixed locally:
  missing-depth pixels no longer count as unoccluded absence checks, and an ambiguous detection
  no longer counts as absence evidence against any of its possible matches. These changes do not
  establish the cause of the excess ladder identities or resolve the full simulation failure.
  The perception package's 19 tests pass, including focused regressions for both defects.
  Projection-oracle detections in this run were configured without a depth-occlusion topic;
  projected boxes can therefore include occluded ladders. This is a plausible contributor to
  false candidates, not a proven explanation of the reported identities. The simulation default
  now uses rendered instance-label boxes paired with the exact color frame instead; an isolated
  simulator graph test verified matching labels and ORACLE provenance. This is still privileged
  simulation truth, not learned perception, and does not by itself validate localization or
  identity association. The end-to-end test now also requires bridge status through mission
  completion and zero simulated collision stops. A subsequent experimental 0.25.20-overlay
  run with the segmentation oracle failed at 210 s in `AWAIT_OPERATOR`: Nav2 aborted a view
  and the navigation server did not acknowledge a stop. It captured five simulated frames,
  saw 54 zero-output HOLD samples, and its last bridge status reported zero collision stops.
  The local registry already contained 29 IDs in the seven-ladder scene, so switching the
  oracle alone did not resolve identity proliferation. Repeated localization stale/degraded
  inhibits also occurred. Other validation and a TF source build overlapped this run, so CPU
  contention is a confounder and the run is not a controlled comparison. Artifacts:
  `ros2_ws/runs/sim_segmentation_result/` and
  `ros2_ws/runs/sim_segmentation_home/`.
- Upstream geometry2 tag 0.25.24 (`404b7224d623d614f18fa9738dbf1716403d857e`)
  explicitly includes the backported ABBA-deadlock fix in tf2; this image has tf2 0.25.23
  despite tf2_ros 0.25.24. A separate local source-built tf2/tf2_ros 0.25.24 overlay passed
  all 11 upstream `test_buffer` tests, including the deadlock regression, and `ldd -r`
  reported no undefined controller symbols. This is a stronger diagnostic candidate, not proof
  of local root cause, full ABI compatibility or hardware readiness. Building tf2 tests was
  blocked by the missing benchmark package; the main tf2 library was built with its tests off.
  Official ROS package retrieval failed TLS hostname verification, which was not bypassed.
- A full-budget diagnostic run using the source-built 0.25.24 overlay and rendered-label oracle
  **failed** after approximately 952 s in `AWAIT_OPERATOR`: the time-budget return-base goal
  was cancelled by the localization-stale gate. No exploration goal was sent, and the registry
  contained 42 IDs in the seven-ladder scene; the 24 simulated capture results cannot be counted
  as 24 distinct ladders. HOLD samples were zero and the last bridge status reported zero
  collision stops, but the test stopped before its final acceptance assertions. TF extrapolation
  and localization stale/degraded events persisted; the controller's reported latest TF time
  advanced near the end, unlike the earlier permanent freeze. This is diagnostic evidence only,
  not a controlled proof of the TF root cause or an accepted configuration. Artifacts:
  `ros2_ws/runs/sim_tf2_02524_result/` and `ros2_ws/runs/sim_tf2_02524_home/`.
- A separate rendered-scene probe sampled free simulator poses and localized visible-label
  bounding boxes using the current depth estimator and assumed camera geometry. Of 88 estimates,
  24 were more than the proposed 0.65 m association radius from the corresponding simulated
  ladder centre; the largest discrepancy was 6.62 m. Surface-to-centre offsets are expected,
  and this is not a calibrated accuracy benchmark, but large errors expose the bounding-box
  depth ambiguity: other objects or background inside a box can be selected as foreground.
  Instance-label boxes alone do not provide pixel masks to the depth localizer. Avoid increasing
  the association radius or interpreting these candidate IDs as distinct assets without a
  validated depth/segmentation and association approach.
- An opt-in scheduler limit now interleaves a reachable frontier after a configured number of
  completed inspection attempts in EXPLORE mode; zero keeps the prior inspection-first behavior.
  The sim mission launch proposes three attempts, while live/replay default to zero. A failed
  frontier remains blacklisted and reported as a coverage gap; no safety gate is bypassed.
  Core/mock regressions passed, but this scheduling change has not passed full simulation
  acceptance. The saved map has three reachable frontiers from the initial pose under the
  proposed search settings; this is not evidence that they remain reachable throughout a mission.
- A bounded fairness probe with the source-built 0.25.24 diagnostic overlay sent frontier
  requests after three inspection attempts and six simulated captures, but the first two
  frontiers were rejected as `TARGET_FOOTPRINT_OCCUPIED` and `TARGET_OUTSIDE_MAP`. It ended
  without demonstrating a settled exploration. Its final bridge status reported zero simulated
  collision stops, and the registry contained 25 candidate IDs. Artifacts:
  `ros2_ws/runs/sim_fairness_probe/` and `ros2_ws/runs/sim_fairness_home/`.
  The mission planner subsequently treats space outside its occupancy grid as blocked when
  inflating clearance, and simulation mission clearance is at least the proposed 0.55 m
  navigation precheck and configured simulated footprint. These changes do not reconcile
  potentially different live and saved maps, establish a physical footprint, or bypass
  navigation checks. Focused planner tests and the mission launch suite passed; one initial
  launch-suite run failed on a shutdown-only `rclpy` KeyboardInterrupt traceback, then passed
  when rerun in isolation.
- In a follow-up bounded clearance probe, three inspection attempts produced six simulated
  captures and frontier requests began, but already-pending ladder candidates immediately
  preempted each frontier; seven requests were cancelled and no settled exploration was
  demonstrated. The final bridge status reported zero simulated collision stops. Artifacts:
  `ros2_ws/runs/sim_clearance_probe/` and `ros2_ws/runs/sim_clearance_home/`.
  The scheduler now snapshots pending candidate IDs when issuing a survey goal and preempts
  only for a newly pending candidate; safety inhibits and motion checks remain unchanged.
  Focused core and planner regressions pass. Candidate ID proliferation can still cause
  repeated preemption and remains unresolved.
- A further bounded probe after that scheduler change still did not reach a frontier: six
  frontier requests were preempted by newly pending candidates, and the next was cancelled
  when the probe ended. Localization also went stale during a view goal. The simulator's
  final bridge status reported **1,298 collision-stop events**, i.e. rejected simulated motions,
  not physical collisions. The elevated count and repeated candidate preemption require
  investigation; this is a failed diagnostic, not full-system acceptance. Artifacts:
  `ros2_ws/runs/sim_preemption_probe/` and `ros2_ws/runs/sim_preemption_home/`.
- A default-image mission acceptance attempt using the saved MOLA map entered
  `AWAIT_OPERATOR` after localization remained `INITIALIZING` for 30 simulated seconds.
  No inspection goal or HOLD test was reached; the last bridge status reported zero
  simulated collision stops and zero odometry distance. Separate mapping and saved-map
  localization-only smoke checks reported `VALID`; they do not establish why mission
  initialization failed or demonstrate end-to-end acceptance. The mission/perception
  focused tests passed (90), and the launch suite passed on rerun (7) after an initial
  shutdown traceback. Artifacts: `ros2_ws/runs/manual_e2e_20261128_124209/` and
  `ros2_ws/runs/manual_localization_probe_20261128_124431/`.
- Replay checkpoint `7d7444f` from `om/b2-ros-stack-replay-accept` is integrated.
  Its 32 tests passed; the replay clock guard reports stale
  localization when the clock stops, and measured queue-overflow drops fell to zero. One
  startup scan lacked TF; MOLA worker-busy drops, looping, and LOST/DEGRADED states remain
  unresolved. See `docs/b2_ros_stack/REPLAY_ACCEPTANCE.md` for evidence. The merged launch,
  localization and mission package tests pass. A 0.7x post-merge real-bag replay observed
  364 scans and 364 odometry messages, saved a map, and ended STALE when playback stopped;
  273 VALID and 82 DEGRADED monitor messages were observed. One initial scan was earlier
  than the available TF cache. These are replay observations, not accuracy or hardware evidence;
  local artifacts are in `ros2_ws/runs/replay_integrated_bac1bf7/`.
- Complete integration, repeat end-to-end acceptance and investigate the above failures before
  considering M6. Simulation uses kinematic motion and ORACLE detections; neither establishes
  physical walking, real perception, or hardware readiness. Real motion remains NO-GO without
  the independently verified safety prerequisites and explicit authorization.

### Yaw-aligned full mission retry

FAIL — `test_full_sim_mission_hall`, MOLA, requested/achieved 0.5x simulation,
workspace based on `6a7a6bf` with the uncommitted changes recorded in this section.
After a HOLD intervention with 36 sampled zero outputs, four simulated captures
and two assessment requests, it entered `AWAIT_OPERATOR` without a mission
result. Localization briefly degraded and recovered; navigation did not acknowledge
a stop. The stop check recorded 37 fresh odometry checks and last speed
0.02985 m/s against the 0.02 m/s limit. The final bridge status recorded
7.264 m simulated odometry and zero simulated collision stops. Four earlier
view results reported `NOT_SETTLED`. Artifacts are local and unshared under
`ros2_ws/runs/yaw_aligned_e2e_20261128/`. This is not mission acceptance or
evidence of physical robot behavior.

### Sensor ingestion and mission follow-up

- The opt-in MOLA IMU configuration and forwarding tests, preprocessing
  core/ROS-node tests and launch/preflight checks passed in the Humble dev
  container. The isolated simulation smoke started MOLA with IMU mode,
  observed its IMU subscription and an odometry message, including through
  the full simulation bringup, **before** the freshness relay was added.
  It did not prove IMU contribution, sensor-loss handling or localization
  accuracy. Live bringup refuses the new IMU mode before starting the stack.
- A later synthetic vendor-runtime probe showed the MOLA gravity reference
  changing with the supplied synthetic accelerometer vector; it did not
  demonstrate deskew or a changed odometry trajectory. See
  `ros2_ws/src/ultron_b2_tools/MOLA_IMU_PROBE.md`. A subsequently added IMU
  freshness relay passed isolated graph tests. Subsequent timing probes found
  aligned IMU and clock readings and intermittent delayed LiDAR odometry; the
  relay now matches odometry against bounded IMU history while independently
  requiring a fresh latest IMU. A moving simulation sustained gated odometry,
  but a loaded-map run later inhibited on stale odometry and localization
  became STALE. A separate loaded-map, zero-command simulation injected an
  unavailable gyro sample: guarded odometry stopped, localization became
  STALE, the autonomy gate inhibited, and explicit re-arm was needed for
  recovery. Artifacts: `runs/imu_gate_full_sim_20261128T185634Z/`. This
  bounded fault test is not full-mission or hardware acceptance; the
  intermittent stale-odometry excursion remains unresolved.
- The preprocessing core and ROS-node tests passed (33) in the Humble dev
  container after PointCloud2 layout, non-finite time/IMU and malformed-scan
  handling changes. These tests do not establish clock synchronization,
  calibration or real-world sensor accuracy.
- A read-only replay of the known bag, cameras off, MOLA lidar-only, 0.7x,
  private network namespace, 4 CPU and 8 GiB limits passed the script's
  **limited replay checks**: `scripts/accept/replay_mapping.sh
  runs/replay_sensor_changes_20261128_a <bag> mola` with `EXTRA_ARGS` setting
  `replay_cameras:=false replay_delay:=12 replay_rate:=0.7`. It recorded 363
  scans and 361 odometry messages for a 364-cloud bag; MOLA reported
  worker-busy drops. The localization monitor recorded 260 VALID, 92 DEGRADED,
  30 INITIALIZING and 5 STALE messages, ending STALE on replay clock stop.
  Counts are observations, not accuracy or time-weighted coverage. Local
  artifacts remain private in `ros2_ws/runs/replay_sensor_changes_20261128_a/`.
- A separate bounded mission retry had the Nav2 controller's TF buffer stall at
  16.65 s while another listener observed newer TF. Four isolated follow-up
  probes did not reproduce a persistent stall; its cause is not established.
  No safety limits were relaxed and no full mission acceptance was achieved.
  Diagnostic artifacts remain local under
  `ros2_ws/runs/controller_tf_probe_20261128_1805/`.
