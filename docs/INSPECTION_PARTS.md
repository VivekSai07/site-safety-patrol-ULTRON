# Ladder inspection: part views, part crops, frame quality, label reader

Simulation evidence only. Nothing here was run on the robot; camera height, pitch and offsets are the
ladderworld B2 rig's (`configs/rigs/b2_patrol_v1.yaml`), not measurements.

## What changed

| Stage | Before | Now |
|---|---|---|
| Views (`pipeline/parts.py`, `coverage.py`) | overview / close (1.4 m from the ladder's centre) / detail (0.4 m), three sides | the same, plus close-ups of the ladder's parts: feet, lower, middle, upper and top band, each from the range at which the band just fits the fixed camera's image (the most detail it can get), measured to the near face, base placed 0.34 m behind the camera. Broad sides first (footprint axis), 45 degrees off when blocked. At most 4 before the first read. Only for a ladder the robot can get near (a close view standable on some side). |
| Frames kept (`catalog.py`) | 0.5-0.8 m served no view: such frames were thrown away | new `near` view 0.5-0.8 m: frames kept (planned by `parts.py`, not requested by `coverage.py`) |
| Replan (`inspection.py`) | none | after the first read, the parts of rows still open and the parts the model named (`missing_parts`) get at most 3 more views (both faces); the model only names parts, the planner decides where to stand |
| Frame choice (`pipeline/evidence.py`) | keyframe store's best per cell, whole frames | sharpness (Laplacian variance inside the object's box, full resolution), exposure (mean, clipped share), range and viewing angle; frames below 35 % of the object's sharpest are dropped as motion blur |
| What the model sees (`protocol/crops.py`, `sections.py`) | up to 6 whole frames for every section | per section: one downscaled overview plus the native-resolution crops of that section's parts (rows from camera geometry at the frame's range, columns from the object's box), upscaled for the model only, numbered, each captioned with photo, range and pixels per metre |
| Prompts (`sections.py`) | state per criterion, "(judge it)/(too far)" | describe first (`observations`, with a concrete look-for per section), then judge; each criterion lists the images detailed enough for it; an OK needs an image and a box; boxes are mapped back to the photo; an OK from an image coarser than the row needs is refused (the crop's own px/m, not the upscaled one) |
| Label reader (`labels/inline.py`) | separate CLI on photo files | runs inside the form reader on the closest frames (locate, zoom, barcode if zxing-cpp is installed, read, fuse); its values stand, the model fills only what it could not read, disagreements are listed and flagged (`etikett_widerspruch`) |
| VLM client (`protocol/vlm.py`) | boxes any length, no token cap | boxes exactly 4 numbers; local hosts capped at 3000 tokens (qwen3-vl 8b wrote integers into a box until its 32k context ran out) |

## Geometric ceiling (fixed camera, `form.py` thresholds unchanged)

From 0.885 m up with a 58.5 degree vertical field, the floor enters the image only from about 1.7 m: feet
are never sharper than ~340 px/m, so foot wear (5.2, 800 px/m) cannot be judged. Burrs and sharp edges
(1.3, 2.3: 2000 px/m = 0.32 m) are closer than the depth camera's minimum range. A lying ladder only
gives shape rows (1.1, 2.1, 2.2, 5.1). Of the 130 visual rows of the eight demo-room ladders, 90 (69 %)
are reachable at all; the rest stay open by design. Pitching the body (B2 balance stand) would lift this,
but it is motion and was not touched.

## Evaluation

See the numbers and the method in the report section below (`scripts/inspect_eval/`).
