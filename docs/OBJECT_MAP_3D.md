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

## 2. What changed

... (see the final section)
