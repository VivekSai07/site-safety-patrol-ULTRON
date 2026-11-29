# Live bag replay with background crop inspection: design

Approved by Vivek on 2026-11-29. Decisions taken in that conversation: direct bag reading at real-time pace (no ROS), a Python 3.11 conda env on the laptop, crops as bands from the detector's ladder box.

**Status 2026-11-29, later the same day:** real-time pacing (new part 1) is built. Parts 2 to 4 were not built: after
the team's main was pulled, `python -m ultron.pipeline online` already reads each ladder in a worker thread during
the patrol and has its own `--realtime`. What remains open from this design is feeding that reader crops instead of
whole keyframes.

## Goal

Replay `/home/vivek/all_20261128_214907` through the patrol stack as if the robot were walking it. The dashboard shows the live camera, pose and events. Each ladder the patrol finds is inspected in the background with the nine-stage component inspection, using crops made without a person drawing boxes, and its record appears on the dashboard while the replay continues.

## Flow

```
bag (direct, real-time pace) -> ultron.pipeline patrol: YOLOE -> map (depth + lidar odometry) -> keyframes per ladder
        |                                                            |
        +-> dashboard: live camera, pose, events                     +-> when a ladder's close pass is over:
                                                                          bands from keyframes -> 9 requests in a
                                                                          background thread -> record on dashboard
```

## Reused unchanged

- `ultron.pipeline`: detector, lifting, object map, keyframe store, events, dashboard publisher.
- `ultron.inspection_workflow`: stage requests, validation and policy, dashboard record, PDF.

## New parts

1. **Real-time pacing** for the `bag:` source (`pace=realtime`): each frame is released when the wall clock reaches its recorded offset. Lidar odometry is still computed over the whole bag before playback starts, as today; this is a replay, not online odometry.
2. **Automatic evidence** (`inspection_workflow/auto.py`). Input: one object's keyframes (JPEG, box in thousandths, range, side, sharpness). Output: an evidence manifest in the same shape `prepare` writes, so `freeze_plan` accepts it.
   - Views: the keyframe store's own selection, best of each side-and-range cell first, up to six.
   - Per view: the full frame as overview; the ladder box with 10 % margin, enlarged; three bands along the box's long side, each with 20 % overlap, enlarged. Enlargement follows the existing area rule.
   - Routing: feet and fittings get both end bands; rails, rungs, spreader and marking get the ladder crop and the middle band; accessories get overviews; master data and sticker get the ladder crops of the closest views. At most eight images per stage, as now.
   - Every view records its keyframe id, source box and scale.
3. **Background inspector** (`inspection_workflow/live.py`). One worker thread and a queue.
   - A ladder is queued when it has been announced by the survey, has at least two keyframes closer than 3.5 m, and was last seen more than 10 s of bag time ago; or when the stream ends, whatever it has.
   - One inspection per ladder per mission. A cap on inspected ladders per run (default 6, so at most 54 paid requests). No automatic retries; attempt markers before each request, as in the runner.
   - The worker freezes a one-asset plan under the run's data folder, runs the nine stages, uploads evidence and posts the record into the patrol's mission.
   - The per-asset part of `runner.run_workflow` is extracted so both the plan runner and the worker call it.
4. **Patrol switch** `--ladder-inspection component` (default stays the existing reader). With it, ladders go to the background inspector and the end-of-patrol inspection handles only other kinds.

## Honest labelling

- The record's workflow metadata carries `routing: AUTOMATIC_UNREVIEWED`; the dashboard and PDF show "automatische Ausschnitte, nicht geprüft". The send gate that requires a person's review applies to the plan runner only.
- No confirmed profile exists in a live run, so no row becomes "entfällt".
- The stage prompt says that bands are cut mechanically and may not contain the component, in which case coverage is NONE.
- Position is the object map's position in the odometry frame, labelled as such.

## Failure handling

- A failed, slow or invalid stage never blocks the frame loop: the worker records the stage state and still posts a record whose missing stages are named.
- If the dashboard is unreachable the patrol continues; the inspection result stays on disk.
- If the cap is reached, further ladders are announced as "not inspected: cap reached".

## Testing

- Unit tests: pacing with a fake clock; band geometry and routing for upright and lying boxes; trigger rule (too few close keyframes, still in view, out of view, stream end, cap); worker with an injected API and a fake dashboard, including a failing stage.
- Rehearsal: the real bag with fabricated answers through a local dashboard.
- The live paid run is started by Vivek; the credential file is not readable from the assistant session.

## Order of work

1. Conda env; bag folder pointing at the decompressed recording.
2. Survey-only replay, no paid calls: live feed works; which of the four ladders YOLOE finds; whether revisits stay one ladder. Report before continuing.
3. Automatic bands, checked on contact sheets.
4. Background inspector, rehearsed with fabricated answers.
5. Live run.

## Known limits

- Bands are looser than hand-drawn crops and do not know where a sticker or hinge is.
- A fragment inspected early and merged into another object later leaves a duplicate record.
- Whether YOLOE finds all four ladders in this recording is unknown until step 2; an earlier sample missed the small stepladder and the wooden ladder.
- Thresholds (3.5 m, 10 s, six views) are first guesses for this recording.
