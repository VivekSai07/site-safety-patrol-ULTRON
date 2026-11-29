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
- otherwise T_map_base(frame.pose) @ T_base_camera (`--camera-mount JSON`, loaded by
  `load_camera_mount`; identity keeps the old assumption that the pose is the camera's), with tilt
  and height taken from the frame's floor plane (`lift.floor_plane`, fitted once per frame) when
  one is seen, else from the mount, else the median camera height seen so far.
Voxel z is height above the floor. Depth points come from `object_points(depth, outline,
calibration, kind) -> DepthPoints` (`points` Nx3 camera optical frame, `weights`, `range`,
`reason`): `depth_points.py` when it lands (other branch), until then `points_adapter.py`, which
reuses lift.py's logic unchanged (floor removal, nearest dense peak, per-column band, and for
lying kinds the ray cut at a plane 5 cm over the floor). The adapter also has `load_camera_mount`
with the same signature.

**Per object** (`voxels.VoxelMap`, sidecar `voxels.npz` beside `objects.json`, written every 5 s and
on merges; `objects.json` keeps its schema): voxel counts (sightings covering each voxel, capped at
3000 voxels, weakest dropped) and the sighting chunks they were built from (voxels in int16 cm
relative to the planar pose the frame carried, its stamp, its odometry pose when the source sends
one; at most 400 voxels per chunk, 240 chunks per object, the two oldest folded beyond). The 2D
footprint (`cells`) of a sighting with voxels is the voxel columns, so footprint and voxels agree.

**Matching** (`ObjectMap._match3d`), per sighting, < 1 ms:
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
serves any stamped corrected trajectory. Live source of corrections: the relay now sends, per frame,
the pose at the image stamp (TF lookup at the image time, newest as fallback; before, the newest
pose was sent with every image) and the same moment's `odom <- base_link` pose. The survey watches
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
hidden. The keyframe's box becomes the seen voxels' extent in the photo (the detector's box is kept
as `detected`), and it keeps its camera pose and a 320 px float16 depth copy (`KF-*.npy`), so that
`tidy` re-checks every photo against the object's final voxels after merges (and re-boxes it). The
check runs only for frames good enough to keep. Attachment points: `Survey.feed` and
`Survey.apply_sweep` (the only callers of `KeyframeStore.offer`); `reassign` follows merges.
