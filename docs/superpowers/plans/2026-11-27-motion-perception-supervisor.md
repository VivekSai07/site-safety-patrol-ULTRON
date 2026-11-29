# ULTRON v0.3 simulation extension

!!! note "Archive"
    Historical planning document; current behaviour is in [Architecture](../../ARCHITECTURE.md).


User-authorized scope: improve the existing simulation with SDK-shaped motion, candidate perception adapters, data export and mission intelligence; publish the source to the provided GitHub repository. Remain sim-only for this phase.

- [x] Verify official B2 SportClient, Ultralytics open-vocabulary APIs, Qwen3-VL model interfaces and model/category limitations.
- [x] Add bounded rest-to-rest body velocity/turn profiles and an isolated injected B2 SDK transport; never connect hardware in demo.
- [x] Add validated component evidence, unknown/conflict handling and strict human-review routing for uncalibrated model proposals.
- [x] Add optional YOLOE/YOLO-World and Qwen3-VL image adapters, preserving source data and raw responses.
- [x] Add candidate view filtering, target prioritization, world-object memory and explicit return-to-base decisions that retain coverage gaps.
- [x] Add synthetic detector labels, dataset export and real capture guidance; do not infer visible damage from hidden simulator truth.
- [x] Add Rerun follow behavior, including event polling when no new camera frame arrives.
- [x] Review and fix float-boundary collision behavior, YOLO auxiliary-download assumptions, dataset YAML resolution and end-of-stream event handling.
- [x] Prepare the reviewed publication snapshot with source and compact preview. Publication and remote-tree verification follow the local validation gate through the authorized GitHub connection.

Known runtime boundaries: no actual SDK robot operation, no installed YOLO/Qwen/Rerun/DimOS inference runtime, and no verified physical autonomy. MuJoCo workflow and core tests provide the executable evidence for this phase.
