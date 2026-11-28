# ultron_b2_localization

**Owner: Agent C** (see `docs/b2_ros_stack/AGENT_C.md`, PLAN.md §4). This package covers state
estimation, 2D SLAM and localization, LocalizationState monitoring and versioned maps for the
ULTRON B2 stack. Every topic name is relative; the bringup applies the mode namespace
(`/ultron/sim`, `/ultron/replay`, ...). The integration points are
`ultron_b2_bringup/launch/sub/{state_estimation,slam}.launch.py`.

## Outputs (consumed by navigation and mission)

| Interface | Type | Producer |
|---|---|---|
| TF `odom → base_link` (planar: z = roll = pitch = 0) | tf2 | exactly one node, chosen by `odom_source` (below) |
| `state/odom` | nav_msgs/Odometry (frame `odom`, child `base_link`) | same node as the TF |
| TF `map → odom` | tf2 | slam_toolbox (mapping, or localization when a map is loaded) |
| `map` | nav_msgs/OccupancyGrid (latched) | slam_toolbox |
| `state/localization` | ultron_b2_interfaces/LocalizationState (latched, 0.5 s heartbeat) | `localization_monitor` |
| `map/info` | ultron_b2_interfaces/MapInfo (latched) | `map_manager` |
| `map/save`, `map/load` | ultron_b2_interfaces/SaveMap, LoadMap | `map_manager` |

Inputs: `sensors/lidar/points_filtered` (PointCloud2 in `lidar_link`, used by MOLA and KISS) and
`sensors/scan` (LaserScan for slam_toolbox and the monitor). Agent B's preprocessing provides
both. Static TF `base_link → lidar_link` comes from `robot_state_publisher`.

## `odom_source` (`launch/odometry.launch.py`)

| value | `odom → base_link` + `state/odom` | notes |
|---|---|---|
| `sim` | the simulation driver | this package starts nothing |
| `mola` (default) | `mola_lidar_odometry` (MOLA-LO, GPLv3, a separate process, apt `ros-humble-mola-lidar-odometry`) → `mola_odom_planarizer` | MOLA's own `/tf` and pose are remapped to private `mola/tf_raw` and `mola/odom_raw`. The planarizer republishes x, y, yaw only, because MOLA's planar option does not constrain the published ICP pose (\|z\| ≤ 0.11 m and roll/pitch ≤ 2.6° were measured on the bag). |
| `kiss` | `kiss_icp_odometry` (pip kiss-icp 1.2.3, MIT; a Python ROS wrapper in this package) | latest-only worker thread; it de-skews with per-point `timestamp`/`time` when present |
| `b2` | `b2_odom_adapter`: `/sportmodestate` (unitree_go/SportModeState) → Odometry | fallback; **mock-tested only** and never run against a robot |

## SLAM and localization (`launch/slam.launch.py`)

- `mode:=mapping` runs slam_toolbox online-async (config ported from `config/autonomy`). The
  monitor scores scans against the *live* map, so this is a consistency check only.
- `mode:=localization|nav|mission map:=<map_id>[:<version>]|<dir>|<map.yaml>` checks the map's
  sha256 hashes and then starts slam_toolbox localization on its pose graph. The monitor scores
  against the announced map. Without `map:=`, no backend starts and the state stays INITIALIZING.
- `localization_monitor` is a port of `ultron.autonomy.localization_state`, and a parity test
  covers it. States are VALID, DEGRADED, LOST, STALE and INITIALIZING. A scan gap over 0.5 s or a
  stale `map → base_link` gives STALE. A pose jump (> 0.5 m or 0.35 rad between scans, as in a
  kidnap) counts as a failed match: the state drops to DEGRADED and reaches LOST after 5 bad scans
  or 3 s. Thresholds are the simulation-validated set and are PROPOSED for the robot.
- `map_manager` writes `<map_root>/<map_id>/v<N>/` (`map.pgm`/`.yaml`, slam_toolbox
  `map.posegraph`/`.data`, and with `save_3d` and MOLA also `map3d.mm`/`.simplemap`). It also
  writes `map_meta.json` with sha256 hashes, provenance and version. Versions are never
  overwritten. `map.yaml`'s `free_thresh` is rewritten from 0.25 to 0.196, so unknown cells do not load as
  free (the ported SAHIL fix). The map root is `map_root:=`,
  else `$ULTRON_MAP_ROOT`, else `$ROS_HOME/ultron_maps`. Maps are run artifacts: never commit them.

## Caveats

- The default is lidar-only; optional MOLA IMU-assisted deskew is described below. KISS-ICP remains
  lidar-only. MOLA's `/initialpose` subscription is absolute (not namespaced) and unused.
- MOLA-LO is pinned to 3.6.0 (`deps.repos`, commit `8e5158d`). That version accepts a
  `sensor_msgs/Imu` topic through `MOLA_IMU_TOPIC`; selecting
  `MOLA_DESKEW_METHOD=MotionCompensationMethod::IMU` enables IMU-assisted scan deskew, and its
  default GICP pipeline also applies accelerometer gravity correction when IMU observations are
  available. This is scan-matching odometry with inertial assistance, **not** standalone inertial
  navigation or a fused IMU pose/velocity output. KISS-ICP and the B2 adapter remain unchanged.
- The odometry launch keeps MOLA lidar-only by default. `imu_mode:=imu_lio` is opt-in and fails
  closed unless given a finite six-value `imu_extrinsic:=x,y,z,yaw_deg,pitch_deg,roll_deg`, an
  `imu_calibration_id` (`sim:<source>` for simulation or `measured:<record-id>` for real), and
  `imu_timebase_verified:=true`. MOLA uses that explicit base-to-IMU pose rather than TF and
  subscribes to `sensors/imu/data` with best-effort requested QoS (compatible with the bag's
  reliable offer). These declarations identify evidence but cannot validate the calibration or
  prove clock alignment.
- The top-level sim/replay launches forward `imu_mode`, `imu_extrinsic`, `imu_calibration_id`, and
  `imu_timebase_verified` through the state-estimation sublaunch. Defaults remain lidar-only.
  Experimental `imu_lio` is accepted only with `run_mode:=sim|replay` and `use_sim_time:=true`;
  live and unspecified run modes are refused.
- The experimental path inserts an independent `mola_imu_freshness_gate` between MOLA raw odometry
  and the planarizer. Startup never forwards raw MOLA odometry until at least five strictly ordered,
  fresh, valid `imu_link` samples arrive; gyro and acceleration covariance flag `-1` is rejected, while
  unavailable orientation and unknown all-zero covariances are allowed. The gate checks ROS-clock
  and steady-receipt age, ordered IMU timestamps, raw odometry order/validity, and the closest
  timestamp in a bounded IMU history at MOLA's odometry acquisition/reference time. It also
  requires the newest IMU sample to remain fresh. Missing, stale, invalid, wrong-frame or
  discontinuous input latches inhibition; recovery requires a fresh ordered sample window and an
  explicit `imu_gate/arm` service call. `state/imu_freshness` publishes gate state. There is no
  forwarding path when the monitor node is absent.
- Proposed sim/replay defaults keep IMU age and IMU-to-odometry skew at 0.15 s; odometry age is
  separately bounded at 0.5 s to match the existing 0.5 s navigation odometry-age and localization
  pose-staleness limits. The bounded history retains up to 0.65 s of ordered IMU timestamps for
  delayed scan-matching outputs. Future tolerance is 0.05 s, clock stall/jump 0.5 s, and recovery
  requires five samples. The IMU limits cannot be relaxed above 0.15 s and the odometry age cannot
  exceed 0.5 s. These are simulation/replay proposals, not hardware thresholds and do not change
  downstream limits. The gate verifies temporal plausibility and receipt, not that MOLA consumed
  each IMU message, that the fixed extrinsic is correct, or that scan matching is accurate. The
  values can be overridden on the localization
  `odometry.launch.py`; the current shared state-estimation launch does not forward these
  `imu_gate_*` arguments, so top-level sim/replay currently use the bounded defaults. The IMU gate
  itself is not a motion gate.
- Timestamp investigation: simultaneous full-sim measurements (preserved under
  `runs/imu_timebase_probe_20261128T175825Z_679233/`,
  `runs/imu_timebase_probe_20261128T180028Z_690272/`, and
  `runs/imu_timebase_probe_20261128T180158Z_698591/`) found exactly one `/clock` publisher.
  Node-local ROS time tracked that source clock (median offset 0 ms; maximum observed 80 ms), and
  IMU headers matched it (median offset 0 ms; maximum observed age 60 ms). In the raw-point run,
  raw cloud headers were current at receipt (median age 0 ms); filtered clouds lagged by a median
  60 ms (maximum 280 ms), and MOLA raw odometry by a median 50 ms (maximum 250 ms). After startup,
  the bridge achieved roughly real-time factor 0.94–1.00. MOLA 3.6.0 publishes using its
  `scan_ref_time` acquisition reference (`publish_in_sim_time=true`), with its configured
  `MiddleIsZero` timestamp adjustment. The simulator stamps each lidar sweep at sweep end but its
  per-point `time` values are offsets from sweep start; this convention mismatch can shift the
  reference stamp (observed MOLA stamps were about 50 ms after nearby cloud stamps) and must not be
  hidden with a guessed correction. In the preserved full-sim worker logs, queue length peaked at 3,
  queue wait at 10.6 ms, `onLidar` averaged 16.2 ms and
  peaked at 37.4 ms, and reported dropped frames were 0.78%. Those figures do not explain every
  250 ms output age as MOLA processing time; scan cadence, filtered-cloud delivery and timestamp
  convention remain candidate contributors, with exact per-scan attribution unresolved.
- Moving simulation: `runs/imu_timebase_probe_followup_20261128T181655Z/` adds a 35 s full-stack
  moving-mapping run. It again found one `/clock` publisher (node-local/source offset median 0 ms,
  max 60 ms), and IMU header age median 0/max 60 ms. Raw-cloud age was median 0/max 220 ms,
  filtered-cloud age median
  60/max 260 ms, and MOLA odometry age median 50/max 230 ms. Nearest-stamp matching found raw and
  filtered cloud stamps identical; MOLA output stamps were +49.97 ms median relative to filtered
  cloud stamps. The paired DDS observer receipt difference was +49.3 ms median (range -58.5 to
  +137.7 ms); raw-to-filtered observer receipts ranged -186 to +218 ms. These are independent
  subscriber callback times and nearest-stamp pairs, not pure one-way transport or processing
  latency. MOLA's log showed 274 `onLidar` calls (mean 16.7 ms, max 55.5 ms), internal queue wait
  max 11 ms and queue length max 3; no worker-busy warning appeared in that run. The counters and
  probe windows differ, so this does not prove zero frame loss. The mapping teleop test covered
  0.508 m simulated base travel: MOLA raw-odom net displacement was 0.488 m versus 0.493 m
  simulation ground truth, so the estimate was not stuck for this motion. Raw odometry path length
  was 0.708 m versus 0.493 m truth, which is not an accuracy/locomotion validation. The gate
  remained ARMED and forwarded 266 raw messages to the guarded topic and 265 to `state/odom` during
  this window.
- A separate saved-map `mode:=mission` simulation (`runs/imu_localization_sim_followup_20261128T181945Z/`)
  reached `VALID` against `sim-mola-s7` (score 0.97), later became `STALE` on >0.5 s scan gaps,
  recovered, and became `STALE` again. The IMU gate auto-armed from its startup window, then
  latched `ODOMETRY_TIMESTAMP_OUT_OF_RANGE` later in the longer run; it did not automatically
  re-arm. The probe window had a maximum observed MOLA age of about 430 ms. No motion command was
  issued in this mission-mode run; despite stationary ground truth, the raw MOLA pose path moved
  0.253 m over 21.6 s, showing drift rather than a stuck node and not validating pose accuracy.
  This confirms downstream localization can become STALE and that the IMU gate fails closed, but
  leaves the late odometry-age excursion and its exact per-message cause unresolved. A 0.5 s
  odometry-age cap matches existing navigation/localization limits; it is not permission to
  increase those limits. The latest-IMU freshness and historical association
  skew remain capped at 0.15 s.
- Focused unit/isolated-ROS-graph tests cover wrong IMU frame, unavailable gyro/acceleration,
  historical IMU association, odometry older than 0.5 s, IMU dropout, inhibition and explicit
  recovery. An isolated saved-map simulation injected an unavailable gyro sample and observed
  inhibited odometry, STALE localization, an inhibited autonomy gate and recovery only after
  explicit re-arm. This test used zero motion commands; it is not full-mission or hardware
  acceptance. Local evidence: `runs/imu_gate_full_sim_20261128T185634Z/`. Keep live disabled;
  the intermittent loaded-map odometry-age excursion remains unresolved. Preserve the explicit
  mapping-teleop exception: it may operate without localization
  only in simulation with its operator heartbeat and fresh scan. Do not synthesize a timestamp
  offset or treat this IMU odometry gate as a universal motion-safety gate.
- When IMU loss stops planarized odometry/TF, slam_toolbox can no longer provide a current
  `map→base_link` pose. The localization monitor continues its heartbeat and ages the missing pose
  to `STALE`; the final motion gate independently rejects stale/non-VALID localization for
  autonomous commands. This is a layered response, not a universal safety guarantee. The explicit
  simulation-mapping teleop override may permit teleop without localization; it remains a
  simulation-only path requiring its operator heartbeat and fresh scan, and the final motion gate,
  mux and collision monitor still apply. Do not infer this IMU odometry gate is sufficient for
  motion safety.
- The real bag's IMU is `imu_link`, about 100 Hz, with zero covariance and a roughly 31 ms lead
  against receive time. The bag has no `base_link`↔`imu_link` transform, and its point/IMU clock
  alignment is not established. Therefore the real bag must remain lidar-only until an operator
  measures the extrinsic and verifies a shared aligned timebase; the new checks do not establish
  either. No time offset is silently applied. The synthetic simulation IMU and its assumed
  extrinsics are not real-sensor evidence.
- The scan must arrive reliably and completely. `pointcloud_to_laserscan` (best effort) delivered
  only 0.3–79 % of the bag's 1.5 MB clouds and broke slam_toolbox. The eval tool
  `tools/cloud_to_scan.py` (reliable QoS) delivered 364/364; at integration it was replaced by the
  installed `ultron_b2_preprocess` `cloud_to_scan` node (RELIABLE), the only `sensors/scan` publisher.
- slam_toolbox warns that `min_laser_range` 0.3 is below the scan's `range_min` (1.0 m on the
  real profile). The warning is harmless.
- No result here is hardware or real-perception validation. See VALIDATION.md (Agent C).

## Experimental simulation IMU mode

From the project root, after building the workspace:

```bash
ULTRON_DEV_NET=none ros2_ws/scripts/dev.sh bash -lc \
  'source install/setup.bash && scripts/ultron_launch.sh sim mode:=mapping odom_source:=mola imu_mode:=imu_lio imu_extrinsic:=0,-0.02341,0.04927,0,0,0 imu_calibration_id:=sim:ultron_b2_description/calibration/sim.yaml imu_timebase_verified:=true'
```

These are simulated IMU pose values only. This starts the isolated simulation
graph; it is not evidence that real IMU timing, calibration or fusion works.
The MOLA IMU gate starts inhibited and forwards only after its ordered fresh
startup sample window has completed. The service below is needed only after
the gate has latched an inhibit:

```bash
ros2 service call /ultron/sim/imu_gate/arm std_srvs/srv/Trigger '{}'
```

For replay, provide separately measured values and verified timing before
opting in, keep the bag outside the repository and mounted read-only, and
use an isolated replay domain. After any inhibit, inspect
`/ultron/replay/state/imu_freshness`; recovery is not automatic and requires
five fresh ordered samples followed by another explicit service call.

## Dev tools (`tools/`, not installed)

- `eval_bag.sh <mola|kiss> <out> [mapping|localization] [map_ref]` replays the real bag in
  container domain 72. It is driven by `replay_eval.py` and needs the bag mounted read-only at
  `/bag` through `ULTRON_DEV_ARGS`.
- `eval_sim.sh <sim|mola|kiss> <out> [seed]` evaluates against simulation ground truth in domain
  71. It uses `eval_sim_bridge.py`, `eval_sim.launch.py` and `sim_ate.py`, which reuse
  `src/ultron/autonomy/{sim_bridge,eval_slam}.py`.

Tests: `python3 -m pytest -q src/ultron_b2_localization/test`.
