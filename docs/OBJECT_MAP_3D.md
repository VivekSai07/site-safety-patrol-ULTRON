# Object identity in 3D (object-level voxel map)

Which object a ladder sighting belongs to is now decided by where its depth points lie in space:
each object keeps a sparse set of 10 cm voxels (`src/ultron/pipeline/voxels.py`) beside the 2D
floor footprint that the gate, dashboard and survey still read. Pure numpy, no new dependency, no
GPU. Simulation evidence only (Isaac demo room, plus a non-regression check on the hall recording).

## 1. The regression cases (before any change)

Data: `~/data/simdemo_room` (live runs `int1`, `main1`..`main4`; replays `rep640`, `rep1280`,
`lines640b`, `lines1280b` of the `main2` recording), ground truth for the 8 ladders in
`intcdc-construction-sim/sitegen-demoroom/results/lw/demoroom_v3/ladders_gt.json` (footprints,
lying flags). Two ladders make most of the trouble: the A-frames L02/L03 stand 0.3 m apart (the
"tight gap pair"), and the step ladder L07 stands 1.4 m from the step stand L05, 0.4 m from the
glass wall.

**Pose sources.** Replays (`sim:` source) use the simulator's true colour-camera pose (x, y, yaw;
the sim source already adds the head mount and the colour camera's offset). The live runs went
through `scripts/ros_relay.py`, which sends TF `map <- base_link` (newest, not at the image stamp),
with odometry = simulator truth and slam_toolbox's `map -> odom` correction under 0.1 m / 0.8 deg
(main4 bag). So drift is not the cause anywhere. But in the live runs `lift.py` placed depth
pixels as if the camera sat at `base_link`: the B2 head camera is 0.34 m ahead of it, so views from
opposite sides disagree by up to 0.7 m. That is visible in the data: replay reflections sit at the
glass plane (world y = 8.0), live ones 0.4 m short of it, and the live runs' duplicates are 0.67-1.2 m
apart (centre to centre), the replays' 0.35 m.

**What the earlier runs show** (judged against ground truth by projecting the GT ladders into each
keyframe with the true camera pose; objects with 3+ sightings):

| run | pose | ladders found | duplicates (centre gap) | objects mixing two ladders' photos |
|---|---|---|---|---|
| rep640, lines640b | sim truth | 6 (no L02, L07) | L05 x2 (0.35 m) | LAD-001 L02+L03; the L05 pair L05+L07 |
| rep1280, lines1280b | sim truth | 6 (no L06, L07) | - | LAD-001 L02+L03; LAD-003/006 L05+L07 |
| int1 | live, base pose | 8 | L01 x2 (1.41 m) | LAD-002 L02+L03 |
| main1 | live, base pose | 7 | - | LAD-001 L02+L03; LAD-007 L05+L07 |
| main2 | live, base pose | 7 | L01 x2 (1.01 m), L05 x2 (1.08 m) | LAD-001 L02+L03 |
| main3 | live, base pose | 5 | L01 x2 (0.67 m) | LAD-001 L02+L03 |
| main4 | live, base pose | 7 | L06 x2 (0.79 m), L05 x2 (1.2 m) | LAD-001 L02+L03; LAD-006 (lying L06) holds L02 photos |

Duplicates touch each other in 2D (edge gap 0.0 m in every case): the footprint rules merged too
little and too much at once. Some "duplicates" near L01/L05 are glass reflections (keyframes show
mirrored ladders), which association cannot remove; they are counted separately below.

**Why, sighting by sighting.** A replay harness feeds the recordings through the survey with the
detector's answers cached, so before/after see identical detections (`lines640b` is reproduced
exactly). Per sighting, the truth is where its depth points lie on the GT footprints. With the old
code, 52 of 57 (main2) and 364 of 366 (main4) sightings that went to the wrong ladder went there
by the detector's track id: `observe()` believes the tracker unless the object jumps more than
2.1 m (`TRACK_JUMP` x radius), and BoT-SORT keeps an id across neighbours 0.3-1.4 m apart.

## 2. Design

**Placement through the full camera pose.** `voxels.camera_matrix` builds T_map_optical:
- a source that knows the 6-DoF camera pose hands it as `frame.camera_matrix` (the sim source now
  does, from the body's roll/pitch and the head mount);
- otherwise T_map_base(planar frame.pose) @ T_base_camera, the mount that real sources attach as
  `calibration.mount` (`depth_points.robot_camera`, from `config/robot/camera_mount.json` by default,
  or `--camera-mount FILE|none`; the sim source never sets one);
- otherwise the pose is taken as the camera's (the old assumption), with tilt and height from the
  frame's floor plane (`lift.frame_floor`, fitted once per frame and shared with lift) when one is
  seen, else the median camera height seen so far.
Voxel z is height above the floor. Depth points come from `depth_points.object_points(depth,
outline, calibration, kind, floor=plane)`, the same module lift.py is built on, so the object
voxels and the 2D footprint use one set of points per detection.

**Per object** (`voxels.VoxelMap`, sidecar `voxels.npz` beside `objects.json`, written every 5 s and
on merges; `objects.json` keeps its schema): voxel counts (sightings covering each voxel, capped at
3000 voxels, weakest dropped) and the sighting chunks they were built from (voxels in int16 cm
relative to the planar pose the frame carried, its stamp, its odometry pose when the source sends
one; at most 400 voxels per chunk, 240 chunks per object, the two oldest folded beyond). The 2D
footprint (`cells`) of a sighting with voxels is the voxel columns, so footprint and voxels agree.

**Matching** (`ObjectMap._match3d`), per sighting, 1.8 ms mean (2.8 ms p95, main4):
1. score every same-kind object within 0.8 m: *strength* = share of the sighting's voxel weight
   within one voxel of the object's core voxels (seen at least twice and in 5 % of its
   sightings), each hit weighted by how often the object was seen there relative to its well-seen
   voxels (90th percentile, capped at 1); *close* = plain share within a coarse 0.3 m voxel.
   Count-weighting matters: an A-frame picks up the A-frame behind it through its own gaps now and
   then, and without it a sighting of the second ladder matched the first one (main4).
2. the tracker's id is believed only if the tracked object has strength >= 0.3 and at least half
   of the best object's (or, for a new face of it, close >= 0.2, nobody else claims it, and the two
   together are the size and height band of one object);
3. else the best object with strength >= 0.3 (ambiguous if an object seen in the same frame as it
   has 70 % of its strength: the sighting is dropped, as before);
4. else, for objects unseen for >= 5 s, a bounded alignment: the sighting turned by up to 6 deg
   about its middle and shifted up to 0.6 m in x and y (845 poses, vectorised, 200 voxels); a
   unique result with strength >= 0.5 and 0.2 more than unaligned wins. The sighting is stored
   lined up, and the same correction is applied to that object's next sightings and photos for
   10 s (one revisit drifts as a whole);
5. else a new face of the one object it is close to, if together they are one object's size
   (horizontal extent 3-97 % of voxels <= 1.5 x the kind's extent; 4 m for a flat lying ladder) and
   span the same heights (a lying ladder across a standing one's feet does not);
6. else a new object.
Sightings without depth points (lidar, assumed range) and objects without voxels (an old
`objects.json`) use the earlier footprint and radius rules.

**Merging** (`consolidate`): every 15 s during the survey (objects that are one in 3D only) and at
`tidy` (with the earlier fragment rule). Two objects not seen in one frame are one if they span the
same heights, the smaller lies within a coarse voxel of the other (>= 0.6) and either holds the
other's voxels a little (strength >= 0.12), or, if seen at different times (>= 5 s apart), after
alignment (>= 0.6). Objects seen in one frame merge only when one lies on the other (0.8 of its core
within two voxels): a second box on part of one ladder.

**Pose correction.** `ObjectMap.correct_poses(lookup)` re-places every chunk whose pose
`lookup(stamp, chunk)` corrects and rebuilds voxels, footprint and position; `voxels.PoseTable`
serves any stamped corrected trajectory. Live source of corrections (both off by default, unmeasured
live): `scripts/ros_relay.py --pose-at-stamp` sends, per frame, the pose at the image stamp (TF lookup
at the image time, newest as fallback; by default the newest pose goes with every image), and
`--odom-frame odom` adds the same moment's `odom <- base_link` pose. The survey watches
`map <- odom`; when it jumps (> 5 cm or 1 deg: slam_toolbox corrected its map, a loop closed) it
re-places every stored sighting with the newest correction. That is exact for sightings since the
last jump and approximate for older ones; slam_toolbox (Humble) does not publish stamped corrected
poses for past scans (its graph goes out as visualization markers without stamps, the full graph
only through `serialize_map`), so a per-node correction table would need a small node that pairs
graph vertices with scan stamps. `correct_poses` takes such a table unchanged. Not checked inside
the robot container.

**Evidence.** A keyframe is kept for an object only if the object's core voxels project into the
photo (the frame's camera, moved by the revisit's correction if any) and the depth image agrees with
their range there: per voxel, the nearest depth in a half-voxel window within 0.15 m + 3 % of range
counts as seen, nearer as hidden. At least 5 voxels and 25 % of the in-view weight seen, under 60 %
hidden. The keyframe keeps its camera pose and a 320 px float16 depth copy (`KF-*.npy`), so that
`tidy` re-checks every photo against the object's final voxels after merges. The check runs only
for frames good enough to keep. The keyframe's box (what `evidence.py` cuts part crops from) stays
the detector's box. Against each object's true ladder projected into its photos (sim, the main2 and
main4 replays, `tools/boxcheck.py`), the detector's box fits better by IoU (0.80 vs 0.73 mean on
main4, 0.84 vs 0.81 on main2; p10 0.66 vs 0.47 on main4). The voxel box covers more of the ladder at
the median (0.93 vs 0.87 of the GT box on main4, 0.95 vs 0.92 on main2) but much less in the tail
(p10 0.54 vs 0.73 on main4) and is wider when stray core voxels sit beside the ladder. Part crops
are clamped to the box, so the tail decides. Not measured on inspection verdicts. With
`--project-boxes` the box becomes the voxels' extent (the detector's kept as `detected`) and `tidy`
re-boxes it after merges. Attachment points: `Survey.feed` and
`Survey.apply_sweep` (the only callers of `KeyframeStore.offer`); `reassign` follows merges.

## 3. Results: origin/main vs this branch

Same cached detections on both sides (replay harness, simulator recordings `main2`, `main4` of the
demo room), judged against the 8 GT ladders. *Before* = origin/main 4aab4a8, *after* = this branch
(defaults: voxel map on, detector box on keyframes). Evidence purity: keyframes whose photo shows
the object's ladder, by sighting truth (depth points on the GT footprint) and by the GT box judge.
Sighting purity: share of sightings in the object their ladder's majority sits in.

| replay | side | ladders found | duplicates | objects with 2 ladders' photos | glass-reflection objects | evidence purity (truth / box) | sighting purity |
|---|---|---|---|---|---|---|---|
| main2 | main | 7 (no L02) | 0 | L02/L03 | 3 | 42/48 = 0.875 / 0.875 | 0.977 |
| main2 | branch | **8** | 0 | L02/L03 (4 L03 sightings in L02's object) | 3 | **49/50 = 0.98 / 0.98** | **0.997** |
| main4 | main | 8 | 1 (L05 x2) | L02/L03 | 2 | 75/86 = 0.872 / 0.872 | 0.959 |
| main4 | branch | 8 | **0** | L02/L03 (3 of 838 sightings) | 3 | **83/86 = 0.965 / 0.977** | **0.996** |
| main2 + drift | main | 7 | 0 | L02/L03 | 3 | 42/47 = 0.894 / 0.894 | 0.963 |
| main2 + drift | branch | **8** | 0 | L02/L03 | 3 | **48/50 = 0.96 / 0.96** | **0.997** |
| main4 + drift | main | 7 (no L02) | 2 (L03 x2, L05 x2) | 2 objects L02/L03 | 2 | 61/82 = 0.744 / 0.72 | 0.922 |
| main4 + drift | branch | **8** | **0** | **-** | 3 | **82/83 = 0.988 / 1.0** | **0.996** |
| main4, base pose + mount | main | 8 | 0 | L02/L03 | 3 | 70/78 = 0.897 / 0.897 | 0.962 |
| main4, base pose + mount | branch | 8 | 0 | **-** | 4 | **81/82 = 0.988 / 0.963** | **0.996** |

Drift: a 0.4 m / 0.3 m / 3 deg pose error ramping in between 100 and 150 s (the second pass sees
everything shifted). Base pose + mount: frames carry the base pose and the head camera mount as
`calibration.mount` (the live relay's situation), which main's lift also uses now.

**Hall recording** (real bag, lidar odometry, `config/robot/camera_mount.json` on both sides):
main 5 objects, branch 5 objects. The two ladders stay separate (2.95 m apart on main, 2.83 m on the
branch); the fire alarm and the hydrant on the wall, seen on two passes, stay one object each. Not
identical to main: the near ladder holds 95 sightings (main 54; a second-pass fragment was merged
into it), and the alarm and hydrant sit about 0.3 m from main's positions (hydrant footprint 62
cells, main 96). There is no ground truth for the hall, so which positions are right is open.

**Timings** (x86, machine shared with two other jobs; main4, 2027 sightings): per frame, survey
`feed` 72 ms mean (main: 76), p95 112 (main: 153). Per sighting, all of `ObjectMap.observe`: 5.9 ms
mean, 9.2 p95 (main: 3.8 / 6.0; main2: 4.7 / 6.8 vs 3.3 / 4.3), so the 3D layer adds about 2 ms and
the total sits at or just over the 5 ms budget. Of that, 3D association (`_match3d`) 1.8 ms mean, 2.8
p95, 26 max; voxel update 0.2 ms; turning lift's depth points into voxels 0.3 ms (they
are shared with lift, not recomputed); evidence check 0.8 ms per kept-quality frame; the merge pass
every 15 s at most 13-19 ms; `tidy` 0.07 s. Memory: at most 3000 voxels and 240 chunks of at most
400 voxels per object.

**Measured and left off.** The voxels' projected extent as the keyframe box (`--project-boxes`):
worse against GT than the detector's box (section 2, Evidence). Relay pose at the image stamp and
odometry-based re-placement (`--pose-at-stamp`, `--odom-frame`): not measurable without a live run.

**Remaining failures.**
- Glass reflections: the branch keeps them as their own objects on the glass plane (3-4 per run,
  main 2-3); main folds some into the real ladders beside them (main4: 25 reflection sightings in
  L01's object, 7 in L05's), which is where its purity goes.
  Association cannot tell a reflection from a ladder; a glass-plane check (lift's `doubt`) would.
- L02/L03 (0.3 m apart): L02 is now its own object in every run, but 4 L03 sightings still go to
  it in each (tracker id + new-face rule), so in main2 one of its photos shows L03.
- Base pose + mount run: one small L03 fragment (2 sightings at the end, 1 photo), below the
  judge's 3-sighting count.
- Pose correction is exact only for sightings since the last `map <- odom` jump; slam_toolbox gives
  no stamped corrected past poses (section 2). Unverified on the robot.
