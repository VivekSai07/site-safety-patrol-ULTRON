# Depth points of a detected object, measured on the real B2 recordings

`src/ultron/pipeline/depth_points.py` turns one detection (outline or box) plus the aligned
RealSense D455 depth image into a clean 3D point set of that object. lift.py builds on it, and the
object-level voxel map consumes its output. Everything below was measured on the two real
recordings that have a lidar, with the lidar as the reference. Simulation was not used.

## Interface

```python
from ultron.pipeline.depth_points import object_points, apply_camera_config, load_camera_mount

apply_camera_config(calibration, "config/robot/camera_mount.json")  # ONCE, for real D455 depth
found = object_points(depth, outline, calibration, kind="ladder", floor="auto")
found.points    # (N, 3) float32, colour camera optical frame (x right, y down, z forward), metres
found.weights   # (N,) float32 in (0, 1]: depth noise at that range x neighbour support
found.range     # median depth of the points (m), or None
found.reason    # "" = measured and clean; else "no outline", "no depth", "too far",
                # "no depth off the floor", "too few points", "box only", "no floor plane",
                # "lying: points on the floor plane, not measured"
found.lying     # flat on the floor: the points are floor-plane rays (low weights), not measurements
found.rows, found.columns  # the depth pixels the points came from

T_base_cam = load_camera_mount("config/robot/camera_mount.json")  # 4x4, optical -> robot base
```

- **Real depth needs the camera config.** It sets `calibration.range_bias` (the D455's long
  reading on thin bars, below) and `calibration.mount`. Real sources load it **by default**:
  `bag.calibration`, the cameras on `bag.frames` and the `relay` source wrap their `Calibration` in
  `depth_points.robot_camera`, which applies `config/robot/camera_mount.json`
  (`ULTRON_CAMERA_CONFIG=FILE` points elsewhere, `ULTRON_CAMERA_CONFIG=none` turns it off).
  Simulated sources (`sim:`) are never touched. A `Calibration` built by hand carries neither,
  so call `apply_camera_config` yourself. Without it the points come out *uncorrected*: 13 cm long
  at 4-5 m and 25 cm long at 5-6 m (the "uncorrected" rows below). The correction applies only to
  `THIN_KINDS` (ladder).
- `outline` takes what `Detection.outline` holds: `[[x, y], ...]` in thousandths of the image.
  A box `[x0, y0, x1, y1]` also works, and then `reason` says "box only".
- `floor` takes a cached plane from `floor_plane(depth, calibration)`. lift.py fits the plane
  once per frame.
- The function uses numpy and PIL only; cv2 is missing from the system Python the test suite runs
  on. It takes **2.1 ms median per detection** (p90 3.7 ms, single thread, Ryzen 9950X; 3.1 ms
  median under load). The floor plane adds 1.1 ms once per frame. A Jetson Orin core is roughly
  3-4 times slower.
- Pipeline: real sources (`bag:`, `relay`) get the config by default (above). `--camera-mount FILE`
  uses another file, and also applies to a `--calibration` file or a simulated source.
  `--camera-mount none` turns it off. lift then places depth points through the mount
  (`lift._cells`) instead of a level camera at the pose.

## Algorithm

1. Rasterise the outline over its bounding box only. Drop unmeasured pixels, pixels beyond 10 m
   (MAD 40 cm there) and floor pixels (8 cm or less above the RANSAC floor plane of the frame).
2. Drop **flying pixels**: a pixel with both a nearer and a farther neighbour, beyond
   max(5 cm, 3 % of range). A 1-pixel rail or rung has farther neighbours but no nearer one, so it
   stays. Isolated pixels, with no agreeing neighbour, are dropped.
3. Pick the **object's depth peak**. This is the nearest log-depth histogram peak that holds at
   least 5 % of the pixels and reaches at least half as many rows and columns as the
   widest-reaching peak. Background seen through the rungs reaches across the outline too, but it
   lies behind.
4. Keep pixels within the kind's extent of that range, and within 25 cm of their image column's
   nearest pixel. Background seen through the gaps is further back.
5. **Join columns**: keep a column only if its nearest pixel connects to the object's peak
   through neighbouring columns (gaps of up to 3 columns, steps of up to max(15 cm, 5 %)). This
   drops columns where the mask spills past the object and sees only wall.
6. **Range bias** (thin kinds, when the calibration carries `range_bias` = 0.0013 m⁻²): points
   are scaled along their ray by 1 - k·z², which subtracts k·z³ from the range.
7. A kind that may lie and whose outline holds nothing high over the floor is **lying**. Its
   points are the outline's rays cut 5 cm above the floor, scaled to the measured depth. This is
   lift's existing logic, moved here. Weights are 0.3 (0.6 where the depth agrees), and `reason`
   says the points are not measurements.
8. Weights are 1/(1+(σ(z)/5 cm)²) with σ(z) = 0.8 cm·z^1.7 (measured, below): 0.98 at 1 m,
   0.5 at 2.9 m, 0.2 at 4.5 m, 0.1 at 5.7 m. They are reduced to 0.75 or 0.5 for pixels with one
   or no agreeing neighbour.

lift.py and depth_points share one implementation. lift's footprint cells, its lying sightings
and its range come from `object_points`. `doubt` (the glass and sill guard) keeps the old
outline-range rule. All lift tests pass, but lift's behaviour did change in four ways:

- `distance`, which feeds the box height and zband, is now the median of the object's points
  rather than the median of the nearest peak.
- Outlines whose depth all lies past 10 m fall back to the box rule.
- The peak thresholds are lower (5 % share, half the span, against 15 % and 0.7).
- The flying-pixel and column filters thin the footprint.

## Data and labelled set

| recording | what | ladder detections (YOLOE-11l-seg, imgsz 640, every 2nd frame) |
|---|---|---|
| `b2_real/rosbag2_2026_11_28-00_48_42` (36 s, hall) | two passes around ladder A (combination ladder opened as an A-frame); ladder B (A-frame in front of a blue door, 4-6 m, close to the wall) | 344 (A 187, B 157) |
| `neighbor_ladderWithSticker` (18 s, glass hall, shiny floor) | ladder S6 with the inspection sticker (2-3 m); step ladder S3 (3.5-6 m, often cut by the image edge) | 107 (S6 43, S3 64) |

The labelled set is `docs/depth_eval_labels.csv`: 451 detections with frame, box, track, physical
ladder, standing or lying, lidar range and lidar point counts. Every label is a **standing**
ladder seen at 0.9-6.0 m. **Neither lidar recording contains a lying ladder. The lying path is
validated only on synthetic depth** (`tests/test_pipeline_hardening.py`,
`tests/test_depth_points.py`). On the real labels `object_points` never answered "lying" and
never lacked a floor plane: every `reason` was "".

### Lidar reference (no depth camera involved)

- **Extrinsic.** The recordings carry no camera-lidar transform. `depth_eval.py extrinsic` fits
  T_lidar_cam by point-to-plane ICP. Deskewed `/scan_cloud` sweeps are matched against the
  registered depth of whole frames (walls, floor), using only frames where the robot turns slower
  than 0.3 rad/s and with the **ladder outlines masked out**. The fit uses the depth camera's
  walls, so the reference is not fully independent of it, but the fit never sees the ladders.
- **Odometry.** The repo's `bag.LidarOdometry` (KISS-ICP, 0.3 m voxels, no deskew) moved
  ladder A by **0.31 m** between the two passes. With per-point deskew and 0.2 m voxels the shift
  is **0.06 m**. The eval uses the deskewed odometry and leaves `bag.py` unchanged; the offline
  pipeline would gain from the same change.
- **Per detection**, the ladder's lidar points come from the scans within ±1.5 s, moved to the
  frame time and projected into the camera. They are the points that fall inside the detector's
  outline, lie above the levelled floor, sit inside a generous per-ladder box (which keeps far
  walls out despite drift) and form the nearest range cluster (gaps above 40 cm split clusters).
  Every label sheet was checked by eye. This caught track 11, which is ladder B seen through A.
- The lidar sees up to +15° elevation, so ladder tops are often out of its view. Depth points
  there count as "unchecked", not as wrong.

### Metrics

- **along-ray error**: per depth point, its range minus the nearest lidar ladder range in the same
  4-pixel cell (0.36°). The metric's own offset is measured per detection by running it on the
  lidar's current-sweep points (+1 to +5 cm, from taking the minimum over several scans) and is
  subtracted. The table gives the median per detection and the share of points within 10 cm.
- **on ladder / other / nothing**: share of the depth points (inside the lidar's view) within
  10 cm of the ladder's lidar points, else within 10 cm of any other lidar structure (wall,
  floor, people, the other ladder), else near nothing (flying or phantom points). These are the
  points that create duplicate objects and wrong evidence in the voxel map. This metric does not
  use the cell minimum.
- **lidar covered**: share of the ladder's current-sweep lidar points with a depth point within
  10 cm, a rough measure of completeness.
- **range error**: `range` minus the lidar median over all visible ladder points. Treat this with
  care for A-frames. The lidar median includes the far legs seen through the gaps, while the
  depth points are mostly the near legs (the column band). That accounts for most of the −0.2 m
  at 1-3 m.

## Results

`depth_eval.py eval` over all 451 detections, on HEAD. object_points uses the camera config, and
"uncorrected" is the same code with `range_bias = 0`.

| method | along-ray err median abs / bias | along-ray within 10 cm | on ladder | other structure | nothing | lidar covered | range err median abs / bias |
|---|---|---|---|---|---|---|---|
| **object_points** (outline) | **4.5 / −3.3 cm** | **61 %** | **95.6 %** | 2.8 % | 1.7 % | 64 % | 0.16 / −0.15 m |
| object_points, box only | 4.8 / −4.1 cm | 58 % | 88.4 % | 9.3 % | 2.3 % | 59 % | 0.18 / −0.18 m |
| object_points, uncorrected | 5.8 / +0.2 cm | 52 % | 92.2 % | 3.3 % | 4.5 % | 59 % | 0.17 / −0.13 m |
| lift.py before (outline range + footprint pixels) | 5.8 / +0.2 cm | 52 % | 92.1 % | 3.3 % | 4.6 % | 60 % | 0.15 / +0.02 m |
| teammate `foreground_depth` (box, 35th percentile) | 5.5 / 0.0 cm | 50 % | 65.2 % | 28.8 % | 5.9 % | 62 % | 0.20 / −0.13 m |
| `protocol/lidar.py` rule on depth (box core, 25th pct) | 6.0 / −1.9 cm | 49 % | 86.6 % | 8.2 % | 5.3 % | 37 % | 0.20 / +0.04 m |

The overall along-ray bias hides opposite errors at near and far range; see the next table.

### By distance (object_points, outline)

| lidar range | n | along-ray err abs / bias | within 10 cm | on ladder | other | nothing | uncorrected: bias / on ladder / nothing |
|---|---|---|---|---|---|---|---|
| 1-2 m | 51 | 4.9 / −4.9 cm | 71 % | 99.9 % | 0.1 % | 0.0 % | −4.4 cm / 99.9 % / 0.0 % |
| 2-3 m | 143 | 5.5 / −5.5 cm | 67 % | 99.4 % | 0.3 % | 0.3 % | −4.2 cm / 99.4 % / 0.2 % |
| 3-4 m | 106 | 3.8 / −1.9 cm | 63 % | 96.6 % | 0.5 % | 2.9 % | +3.8 cm / 94.6 % / 4.8 % |
| 4-5 m | 110 | 2.3 / −0.8 cm | 50 % | 87.4 % | 10.1 % | 2.4 % | +13.0 cm / 82.1 % / 6.6 % |
| 5-6 m | 39 | 3.6 / +1.9 cm | 46 % | 95.6 % | 0.9 % | 3.5 % | +24.6 cm / 77.0 % / 19.2 % |

**By ladder**:

- A: 99.6 % on ladder.
- B: 90.8 %, with 7.3 % on the wall and door right behind it at 4-5 m.
- S6: 99.8 %.
- S3: 92.6 %, with 6.4 % "nothing": scattered points in the gaps of a ladder cut by the image
  edge.

**Standing vs lying**: every real label is standing (see above).

The −4 to −5 cm at 1-3 m is present with or without the correction, which adds at most 3.5 mm
there. It is within the extrinsic's forward uncertainty (±2 cm) plus the reference's own offset
estimate.

**The range-bias coefficient** was chosen on the hall recording using the metrics that do not use
the cell minimum (on-ladder and nothing shares) together with the offset-corrected along-ray
error. The sweep:

| k (m⁻²) | 0 | 0.0009 | 0.0013 | 0.00175 | 0.0022 |
|---|---|---|---|---|---|
| hall on ladder / nothing | 93.1 / 2.8 % | 95.3 / 1.2 % | **95.6 / 1.0 %** | 95.1 / 1.4 % | 93.0 / 3.5 % |
| sticker (held out) on ladder / nothing | 89.2 / 9.9 % | 94.6 / 4.7 % | **95.5 / 3.9 %** | 95.9 / 3.4 % | 95.6 / 3.8 % |
| sticker along-ray err median abs | 6.8 cm | 5.8 cm | **4.6 cm** | 5.0 cm | 6.6 cm |

### D455 depth noise and bias

Over whole frames against the lidar (walls, floor, everything), the depth MAD is 1.7 cm at 1-2 m,
3.7 cm at 2-3 m, 6-7 cm at 3-5 m, 15 cm at 5-6 m, 24 cm at 6-8 m and 40 cm at 8-12 m, roughly
0.8 cm·z^1.7. It reads long by 1-2 % past 3 m. **On the ladders it reads much longer: +4 cm at
3-4 m, +13 cm at 4-5 m and +25 cm at 5-6 m along the same ray, on both recordings and all four
ladders.** The likely cause is that stereo matching on a rail one or two pixels wide takes in the
background behind it. Past about 4 m a single depth pixel is coarser than a 10 cm voxel.

### Camera mount

`config/robot/camera_mount.json`, from `depth_eval.py extrinsic` and `mount`:

- The camera optical centre is at **(+2.0, +1.1, +4.1) cm from lidar_link**. Bootstrap sd is
  0.6 / 0.9 / 0.1 cm. Fitting depth up to 5 m instead of 3 m moves it 4 cm backwards (the range
  bias), so expect ±2 cm forward.
- The camera is **0.765 m above the floor**. The depth image's own floor plane agrees at
  0.770 ± 0.013 m.
- Orientation relative to the level base: roll +0.3°, **pitch −0.7°** (looking very slightly
  up), yaw −0.2°. Bootstrap sd is under 0.15°. The camera's own floor plane agrees to within
  0.6 ± 0.3°.
- The lidar is 0.725 m above the floor and tilted 1.1° in pitch and 0.55° in roll. Walking adds
  0.3° sd.
- **Nominal (`ros2_ws/src/ultron_b2_description/calibration/real.yaml`, TO_VERIFY)**: camera
  10.8 cm ahead of and 3 cm above the lidar, pitched up 12.7°. That value comes from the MuJoCo
  scene and is wrong for this robot.
- The neighbour's sticker recording fits (+1.1, −8.1, +4.7) cm, with sd up to 4.8 cm (glass hall,
  fewer frames). It may be a different mount, so the fits are kept per bag.

**Acceptance: ladder A on both passes** (`runs/depth_eval/mount_check.json`). Points are placed
with a level (x, y, yaw) pose plus the measured mount. The **xy shift that best lines up pass 2's
depth points with pass 1's is 2.7 cm**. For comparison:

| placement | fitted pass 2 → pass 1 shift |
|---|---|
| level pose + measured mount | 2.7 cm |
| 6-DoF pose | 4.7 cm |
| lidar ladder points across the passes (odometry drift) | 5.1 cm |
| no mount (camera level at the pose) | 2.5 cm |
| nominal real.yaml mount | 9.5 cm, and 11 cm from the lidar in the same frame |

Plain nearest-neighbour distances are reported too: same frame 1.8 cm (99 % within 10 cm), pass 2
to pass 1 1.5-2.0 cm. They are forgiving. Moving pass 2 by a known 10 cm only raises them to
3.5-4.8 cm, which is why acceptance rests on the fitted shift. On this robot the camera sits
almost at the lidar, so the mount matters mainly for pitch and height. Without it, lift still
places points about right.

## End to end: the hall replay against origin/main

`python -m ultron.pipeline survey --source bag:B1,rate=8 --calibration bag:B1 --detector yolo:WEIGHTS
--interval 0 --no-verify`, YOLOE at imgsz 640. The branch was merged with origin/main 37fc3ca first.

| | origin/main | branch, config off | branch, default (config on) |
|---|---|---|---|
| objects | FEX-001, LAD-001, LAD-002, ALM-001, HYD-001 | same | same |
| sightings | 19 / 53 / 91 / 28 / 32 | same | same |
| LAD-001 (ladder B) footprint cells | 252 | 229 | 190 |
| LAD-002 (ladder A) footprint cells | 196 | 180 | 169 |
| LAD-001 position | (-4.40, -1.95) | (-4.40, -1.95) | (-4.24, -1.95) |
| FEX-001 position | (-1.49, -5.13) | (-1.49, -5.13) | (-1.54, -5.19) |
| footprint cells off lidar structure (all objects) | 12 | 1 | 1 |

Association is unchanged: the same objects, each with the same number of sightings. The ladder
footprints get thinner. Nearly every cell of every footprint lies on or next to a 10 cm cell that
the lidar sees as structure (0.55-1.8 m high, whole bag, KISS-ICP poses). On main, LAD-002 has 10
cells off structure (95 %); on the branch it has 1 (99 %). The default run is identical to an
explicit `--camera-mount config/robot/camera_mount.json`.

What the replay shows and what it does not:

- The cleaner footprints come from the new depth logic: config off already has 1 cell off
  structure.
- The config cannot be told apart at this level: on and off both have 1 cell off structure.
- The footprint check is coarse. Its tolerance is ±15 cm, and pipeline odometry and lidar poses
  drift apart by up to 0.3 m.
- With the config, LAD-001 (5-7 m away) moves 16 cm towards where the robot stood. That matches the
  13-25 cm the uncorrected depth reads long at that range.
- The config's benefit is measured per detection against the lidar (Results: on ladder 92.2 % to
  95.6 %, the far-range bias removed).
- The mount alone hardly moves 2D placement on this robot: the two-pass shift is 2.7 cm with it and
  2.5 cm without. It is on by default because it comes in the same file as the range bias, and
  map3d needs it for height and pitch. To turn off the mount but keep the bias, use a config file
  whose `T_base_cam` is the legacy level camera.

Full suite after the merge: `python3 -m unittest discover -s tests` runs 694 tests with 3 errors and
119 skipped. The 3 errors (test_model_safety, test_patrol_assessment,
test_patrol_dashboard_integration: mujoco, fastapi and pydantic are missing) are identical on
origin/main, which runs 677 tests.

## Failure modes left

1. **A ladder in front crossing the outline.** On the hall recording, ladder B seen behind
   ladder A has A's leg running through B's outline. The nearest spanning peak is A's leg, so B's
   points are A's (frames 00262-00280 and 00406, orange in the worst-case pictures). Testing
   whether a peak's depth carries on across the outline border did not separate the cases on
   real masks: YOLOE outlines are slightly undersized, so the object's own depth also carries on.
   That attempt was removed. Next step: exclude pixels that another detection in the same frame
   claims at its own range, or let the voxel map refuse a sighting whose points already belong to
   a nearer object.
2. **Ladders 4-6 m away next to a wall** (B). 7-10 % of the points land on the wall or door
   behind, where the mask spills over and the depth of the thin legs smears into the background.
   Weights there are about 0.2.
3. **Ladders cut by the image edge** (S3). Scattered points in the gaps, up to 6 % "nothing".
4. **Box only**, without an outline: 9 % of the points land on other structure. Prefer outlines.
5. **Range of an A-frame.** `range` is the median of the visible points, mostly the near legs. It
   is 0.1-0.25 m nearer than the ladder's centre for close views.
6. **Lying ladders** are not validated on real data; no real recording has one.
7. **The range-bias correction is an empirical fit** (k·z³) for this D455 on aluminium ladders.
   It is limited to `THIN_KINDS` and lives in the camera config, not in code. Solid objects read
   only +5 to +9 cm long at 4-6 m and stay uncorrected.
8. **One config for every real recording.** The mount was fitted on the hall recording (B2 with
   its lidar). The ladderWithSticker recording fits 8 cm further left (sd 3.6 cm). Default loading
   applies the hall mount to every bag and to the relay. A remounted camera needs a new
   `depth_eval.py extrinsic` + `mount` run. Only `bag:` and `relay` are wrapped; `ros2`,
   `unitree` and a hand-built `Calibration` get no default and need `apply_camera_config`.
   Through the relay the pose is TF `map <- base_link`, but the mount is relative to a level frame
   under `lidar_link`. That is no worse than before, but the relay path itself was not replayed
   with the config. A simulated recording read with `bag:` would be corrected too; pass
   `--camera-mount none`.
9. **bag.LidarOdometry drifts** 0.31 m between the hall's two passes; deskewed KISS-ICP drifts
   0.06 m. The eval uses KISS-ICP; the pipeline's odometry is unchanged.

Pictures under `runs/depth_eval/` (not committed):

- `worst_rosbag2_2026_object_points.jpg` and `worst_ladderWithSt_object_points.jpg` show the worst
  detections by range error and by wrong points. Cyan rings are the lidar ladder points. Depth
  points are coloured green (ladder), orange (other structure), red (nothing) and grey (outside
  the lidar's view).
- `pictures --labels` draws every label.

## Reproduce

Use a Python with rosbags, kiss-icp and ultralytics; here that is `~/ultron-work/.venv`. Run
every heavy step under a memory cap, for example
`systemd-run --user --scope -p MemoryMax=10G -p MemorySwapMax=0`.

```bash
B1=~/data/b2_real/rosbag2_2026_11_28-00_48_42; B2=~/data/neighbor_ladderWithSticker/ladderWithSticker
PYTHONPATH=src python scripts/depth_eval.py scan --every 2 $B1 $B2       # detector, frames to runs/depth_eval/cache
PYTHONPATH=src python scripts/depth_eval.py lidar $B1 $B2                # deskewed odometry, sweeps, lidar map
PYTHONPATH=src python scripts/depth_eval.py extrinsic --max-depth 3 --tag _d3 $B1 $B2   # and --max-depth 5 --tag _d5
cp runs/depth_eval/cache/rosbag2_2026_11_28-00_48_42/extrinsic{_d3,}.json; cp runs/depth_eval/cache/ladderWithSticker/extrinsic{_d5,}.json
PYTHONPATH=src python scripts/depth_eval.py label $B1 $B2                # lidar reference (scripts/depth_eval_ladders.json)
PYTHONPATH=src python scripts/depth_eval.py mount                        # config/robot/camera_mount.json + two-pass check
PYTHONPATH=src python scripts/depth_eval.py eval rosbag2_2026_11_28-00_48_42 ladderWithSticker   # --bias K to sweep
PYTHONPATH=src python scripts/depth_eval.py summary --detail object_points legacy_lift
PYTHONPATH=src python scripts/depth_eval.py pictures rosbag2_2026_11_28-00_48_42 ladderWithSticker
```

Every stage streams the bags with small buffers, so the peak memory is about 2 GB (extrinsic) or
less.
