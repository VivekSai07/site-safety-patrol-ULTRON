# Depth points of a detected object, measured on the real B2 recordings

`src/ultron/pipeline/depth_points.py` turns one detection (outline or box) plus the aligned
RealSense D455 depth image into a clean 3D point set of that object. lift.py now builds on it,
and the object-level voxel map consumes its output. Everything below was measured on the two real
recordings that have a lidar. The lidar is the reference. Simulation was not used.

## Interface

```python
from ultron.pipeline.depth_points import object_points, load_camera_mount, apply_camera_config

found = object_points(depth, outline, calibration, kind="ladder", floor="auto")
found.points    # (N, 3) float32, colour camera optical frame (x right, y down, z forward), metres
found.weights   # (N,) float32 in (0, 1]: depth noise at that range x neighbour support
found.range     # median depth of the points (m), or None
found.reason    # "" = measured and clean; else "no outline", "no depth", "too far",
                # "no depth off the floor", "too few points", "box only", "no floor plane",
                # "lying: points on the floor plane, not measured"
found.lying     # flat on the floor: the points are floor-plane rays (low weights), not measurements
found.rows, found.columns  # the depth pixels the points came from

T_base_cam = load_camera_mount("config/robot/camera_mount.json")  # 4x4, optical -> base
apply_camera_config(calibration, "config/robot/camera_mount.json")  # sets .mount and .range_bias
```

- `outline` takes what `Detection.outline` holds: `[[x, y], ...]` in thousandths of the image.
  It also accepts a box `[x0, y0, x1, y1]`, and then `reason` says "box only".
- `floor` takes a cached plane from `floor_plane(depth, calibration)`. lift.py fits the plane
  once per frame and passes it.
- The function uses numpy and PIL only, because cv2 is missing from the system Python the test
  suite runs on. It takes **3.1 ms median per detection** (p90 5.2 ms, single thread, Ryzen 9950X).
  The floor plane adds 1.8 ms once per frame. A Jetson Orin core is roughly 3-4 times slower.
- With `--camera-mount config/robot/camera_mount.json`, the pipeline places depth points through
  the measured mount (`lift._cells`) and corrects the depth bias below. Without the flag, lift
  behaves as before: the camera sits level at the pose and nothing is corrected. Simulated depth
  must stay uncorrected.

## Algorithm

1. Rasterise the outline over its bounding box only. Drop unmeasured pixels, pixels beyond 10 m
   (MAD 40 cm there) and floor pixels (8 cm or less above the RANSAC floor plane of the frame).
2. Drop **flying pixels**: a pixel with both a nearer and a farther neighbour, beyond
   max(5 cm, 3 % of range). A 1-pixel rail or rung keeps its farther neighbours on both sides but
   has no nearer one, so it stays. Isolated pixels, with no neighbour that agrees, are dropped too.
3. Pick the **object's depth peak**. This is the nearest peak of the log-depth histogram that
   holds at least 5 % of the pixels and reaches at least half as many rows and columns as the
   widest-reaching peak. Background seen through the rungs reaches across the outline as well, but
   it lies behind.
4. Keep pixels within the kind's extent of that range, and within 25 cm of their image column's
   nearest pixel. Background seen through the gaps lies further back.
5. **Join columns**: keep a column only if its nearest pixel connects to the object's peak
   through neighbouring columns, allowing gaps of up to 3 columns and depth steps of up to
   max(15 cm, 5 %). Columns where the mask spills past the object and sees only wall are dropped.
6. **Range bias**: if the calibration carries `range_bias` (0.00175 m⁻² on the robot's D455),
   points are scaled along their ray by 1 - k·z², which subtracts k·z³ from the range. See the
   measurements below.
7. A kind that may lie (ladder) and whose outline holds nothing high over the floor is **lying**.
   Its points are where the outline's rays meet a plane 5 cm above the floor, scaled to the
   measured depth. This is lift's existing lying-ladder logic, moved here. The weights are 0.3
   (0.6 where depth agrees), and `reason` says the points are not measurements.
8. Weights are 1/(1+(σ(z)/5 cm)²) with σ(z) = 0.8 cm·z^1.7 (measured, below). They are reduced
   to 0.75 or 0.5 for pixels with one or no agreeing neighbour.

lift.py and depth_points share one implementation. lift's footprint cells, its lying sightings
and its range come from `object_points`. `doubt` (the glass and sill guard) still uses the outline
range rule with the old thresholds. lift's public behaviour is unchanged, and all lift tests pass.

## Data and labelled set

| recording | what | ladder detections (YOLOE-11l-seg, imgsz 640, every 2nd frame) |
|---|---|---|
| `b2_real/rosbag2_2026_11_28-00_48_42` (36 s, hall) | two passes around ladder A (combination ladder opened as an A-frame); ladder B (A-frame in front of a blue door, 4-6 m, close to the wall) | 344 (A 187, B 157) |
| `neighbor_ladderWithSticker` (18 s, glass hall) | ladder S6 with the inspection sticker (2-3 m); step ladder S3 (3.5-6 m, often cut by the image edge) | 107 (S6 43, S3 64) |

The labelled set is `docs/depth_eval_labels.csv`: 451 detections with frame, box, track, physical
ladder, standing or lying, lidar range and lidar point counts. Every label is a **standing**
ladder with a lidar range from 0.9 to 6.0 m. **Neither lidar recording contains a lying ladder.
The lying path is validated only on synthetic depth** (`tests/test_pipeline_hardening.py`,
`tests/test_depth_points.py`). The RC-drive bag has no lidar and was not restored.

### Lidar reference (no depth camera involved)

- **Extrinsic.** The recordings carry no camera-lidar transform. `depth_eval.py extrinsic` fits
  T_lidar_cam by point-to-plane ICP: deskewed `/scan_cloud` sweeps against the registered depth
  of whole frames (walls and floor), using frames where the robot turns slower than 0.3 rad/s and
  with the **ladder outlines masked out of the fit**. The fit is not fully independent of the
  depth camera (it uses its walls), but it never sees the evaluated ladders.
- **Odometry.** The repo's `bag.LidarOdometry` (KISS-ICP, 0.3 m voxels, no deskew) moved ladder A
  by **0.31 m** between the two passes. With per-point deskew and 0.2 m voxels the shift is
  **0.06 m**, and the lidar ladder points of the two passes lie 2 cm apart (median). The eval uses
  the deskewed odometry. `bag.py` is unchanged. Changing it is worth doing for the offline
  pipeline.
- **Per detection**, the ladder's lidar points come from the scans within ±1.5 s, moved to the
  frame time and projected into the camera. They are the points that fall inside the detector's
  outline, lie above the levelled floor, sit inside a generous per-ladder box (which keeps far
  walls out despite drift) and form the nearest range cluster (gaps above 40 cm split clusters).
  Labels were checked by eye on contact sheets. This caught track 11, which is ladder B seen
  through A.
- The lidar sees up to +15° elevation, so ladder tops are often out of its view. Depth points
  there count as "unchecked", not as wrong.

### Metrics

- **along-ray error**: per depth point, its range minus the nearest lidar ladder range in the same
  4-pixel cell (0.36°). The table gives the per-detection median and the share of points within
  10 cm. This is the accuracy measure.
- **on ladder / other / nothing**: share of the depth points (inside the lidar's view) within
  10 cm of the ladder's lidar points, else within 10 cm of any other lidar structure (wall,
  floor, people, the other ladder), else near nothing (flying or phantom points). These are the
  wrong points that would create duplicate objects in the voxel map.
- **lidar points covered**: share of the ladder's current-sweep lidar points that have a depth
  point within 10 cm, a rough measure of completeness.
- **range error**: `range` minus the lidar median over all visible ladder points. Treat this with
  care for A-frames. The lidar median includes the far legs seen through the gaps, while the
  depth points are mostly the near legs (the column band). This accounts for −0.2 m at 1-3 m,
  even though the per-point along-ray bias there is −1 to −3 cm.

## Results

Command: `depth_eval.py eval` over all 451 detections. object_points uses the range-bias
correction, and `object_points_uncorrected` is the same method without it.

| method | along-ray err median abs / bias | along-ray within 10 cm | on ladder | other structure | nothing | lidar covered | range err median abs / bias | ms |
|---|---|---|---|---|---|---|---|---|
| **object_points** (outline) | **3.3 cm / −1.1 cm** | **63 %** | **95.3 %** | 2.8 % | 1.9 % | 63 % | 0.17 / −0.17 m | 3.1 |
| object_points, box only | 3.7 cm / −1.5 cm | 60 % | 88.2 % | 9.2 % | 2.6 % | 58 % | 0.19 / −0.19 m | 4.6 |
| object_points, no bias correction | 7.7 cm / +5.4 cm | 48 % | 92.2 % | 3.3 % | 4.5 % | 59 % | 0.17 / −0.13 m | 3.7 |
| lift.py before (outline range + footprint pixels) | 7.8 cm / +5.4 cm | 48 % | 92.1 % | 3.3 % | 4.6 % | 60 % | 0.15 / +0.02 m | 6.2 |
| teammate `foreground_depth` (box, 35th percentile) | 7.9 cm / +6.0 cm | 45 % | 65.2 % | 28.8 % | 5.9 % | 62 % | 0.20 / −0.13 m | 0.7 |
| `protocol/lidar.py` rule on depth (box core, 25th pct) | 7.1 cm / +3.7 cm | 45 % | 86.6 % | 8.2 % | 5.3 % | 37 % | 0.20 / +0.04 m | 0.3 |

### By distance (object_points, outline)

| lidar range | n | along-ray err abs / bias | within 10 cm | on ladder | other | nothing | points |
|---|---|---|---|---|---|---|---|
| 1-2 m | 51 | 3.6 / −3.2 cm | 73 % | 99.9 % | 0.1 % | 0.0 % | 8958 |
| 2-3 m | 143 | 3.3 / −1.4 cm | 73 % | 99.4 % | 0.3 % | 0.3 % | 9361 |
| 3-4 m | 106 | 3.4 / +0.7 cm | 63 % | 96.8 % | 0.5 % | 2.7 % | 3568 |
| 4-5 m | 110 | 3.3 / −0.8 cm | 52 % | 87.3 % | 10.1 % | 2.6 % | 1874 |
| 5-6 m | 39 | 3.0 / −0.2 cm | 50 % | 92.4 % | 1.2 % | 6.3 % | 1333 |

Without the correction, the along-ray bias is +8.5 cm at 3-4 m, +18 cm at 4-5 m and +30 cm at
5-6 m, and the on-ladder shares are 94.6 / 82.1 / 77.0 %. **Standing vs lying**: every real label
is standing (see above). **By ladder**: A 99.5 % on ladder; B 89.8 % (7.4 % on the wall and door
right behind it, at 4-5 m); S6 99.7 %; S3 93.4 % (5.6 % "nothing": scattered points in the gaps
of a ladder cut by the image edge).

The correction was fitted on the hall recording. On the held-out sticker recording it lowers the
median along-ray error from 8.0 to 4.6 cm.

### D455 depth noise and bias

Over whole frames against the lidar (walls, floor, everything), the depth MAD is 1.7 cm at 1-2 m,
3.7 cm at 2-3 m, 6-7 cm at 3-5 m, 15 cm at 5-6 m, 24 cm at 6-8 m and 40 cm at 8-12 m, roughly
0.8 cm·z^1.7. The depth reads long by 1-2 % past 3 m. **On the ladders it reads much longer:
along the same ray it is about 0 at 1-3 m, +8 cm at 3-4 m, +17 cm at 4-5 m and +30 cm at 5-6 m,
on both recordings and all four ladders.** The likely cause is that stereo matching on a rail one
or two pixels wide takes in the background behind it. The bias follows about 1.75 mm·z³, and
that is the correction. Past about 4 m a single depth pixel is coarser than a 10 cm voxel. The
weights fall to 0.5 at about 2.9 m, 0.2 at 4.5 m and 0.1 at 5.7 m.

### Camera mount

`config/robot/camera_mount.json`, from `depth_eval.py extrinsic` and `mount`:

- The camera optical centre is at **(+2.0, +1.1, +4.1) cm from lidar_link**. Bootstrap sd is
  0.6 / 0.9 / 0.1 cm. Fitting depth up to 5 m instead of 3 m moves it 4 cm backwards (the range
  bias), so expect ±2 cm forward.
- The camera is **0.765 m above the floor**. The floor plane fitted in the depth image agrees at
  0.770 ± 0.013 m.
- Orientation relative to the level base: roll +0.3°, **pitch −0.7°** (looking very slightly up),
  yaw −0.2°. Bootstrap sd is under 0.15°. The camera's own floor plane agrees to within
  0.6 ± 0.3°.
- The lidar is 0.725 m above the floor and tilted 1.1° in pitch and 0.55° in roll. Body motion
  while walking changes this by 0.3° sd.
- **Nominal (`ros2_ws/.../calibration/real.yaml`, TO_VERIFY)**: camera 10.8 cm ahead of and 3 cm
  above the lidar, pitched up 12.7°. That value comes from the MuJoCo scene and is wrong for this
  robot.
- The neighbour's sticker recording fits (+1.1, −8.1, +4.7) cm from its lidar, with sd up to
  4.8 cm (glass hall, fewer frames). It may be a different mount, so the fits are kept per bag.

**Acceptance (ladder A on both passes, `runs/depth_eval/mount_check.json`).** Depth points of
pass 2 lie a median **1.9 cm** from those of pass 1, with 96 % within 10 cm. Against the ladder's
lidar points, the median distance is 1.8 cm in the same frame (98 % within 10 cm) and 1.6 cm
across passes (91 %). This holds with the robot pose reduced to level (x, y, yaw) plus the
measured mount, and the 6-DoF pose gives the same numbers. The nominal real.yaml mount gives
11 cm in the same frame (44 % within 10 cm) and 4.7 cm across passes. Because this camera sits
almost at the lidar, "no mount" is nearly as good here (2.3 cm).

## Failure modes left

1. **A ladder in front crossing the outline.** On the hall recording, ladder B seen behind ladder
   A has A's leg running diagonally through B's outline. The nearest spanning peak is then A's
   leg, so B's points are A's (frames 00262-00280 and 00406). In the worst-case pictures these
   are the orange points. Testing whether a peak's depth carries on across the outline border did
   not separate the cases on real masks (YOLOE outlines are slightly undersized). Next step:
   exclude pixels that another detection in the same frame claims at its own range, or let the
   voxel map refuse to give a sighting points that already belong to a nearer object.
2. **Ladders 4-6 m away next to a wall** (ladder B). 7-10 % of the points land on the wall or
   door behind, where the mask spills over and the depth of the thin legs smears into the
   background. Weights there are about 0.2.
3. **Ladders cut by the image edge** (S3). Scattered points in the gaps, up to 6 % "nothing".
4. **Box only**, without an outline: 9 % of the points land on other structure. Prefer outlines.
5. **Range of an A-frame.** `range` is the median of the visible points, mostly the near legs. It
   is 0.1-0.25 m nearer than the centre of the ladder for close views.
6. **Lying ladders** are not validated on real data, because no real recording has one.
7. The range-bias correction is an empirical fit for this D455 on aluminium ladders. Other
   objects, such as wooden ladders or extinguishers, are likely to need less. The fit is in the
   camera config, not in code, and it is off for simulated depth.

Pictures under `runs/depth_eval/` (not committed):

- `worst_rosbag2_2026_object_points.jpg` and `worst_ladderWithSt_object_points.jpg`: the worst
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
PYTHONPATH=src python scripts/depth_eval.py eval rosbag2_2026_11_28-00_48_42 ladderWithSticker
PYTHONPATH=src python scripts/depth_eval.py summary --detail object_points legacy_lift
PYTHONPATH=src python scripts/depth_eval.py pictures rosbag2_2026_11_28-00_48_42 ladderWithSticker
```

Every stage streams the bags and keeps only small buffers, so the peak memory is about 2 GB
(extrinsic) or less.
