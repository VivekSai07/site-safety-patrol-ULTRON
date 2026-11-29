# Fixed-camera B2 capture sweep

This is an **opt-in, local simulation experiment**, not a replacement for the
protected patrol. The B2 base is positioned and pitched kinematically; legs do
not perform a validated balancing action. Discovery and visible component
coverage use MuJoCo segmentation. The barcode is decoded from rendered pixels.
Fault findings are explicitly synthetic fixtures, not learned fault detection.
No DDS, hardware connection, policy training, API request or upload occurs.

## Launch in one window

From the team repository, use the existing environment and a fresh output path:

```bash
source .venv/bin/activate
# Only if dependencies are missing:
python -m pip install -e '.[sim,barcode]'
PYTHONPATH=src MUJOCO_GL=glfw OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 LP_NUM_THREADS=2 \
  python -m ultron evidence-sweep --viewer --zip --out runs/my-body-sweep
```

The desktop terminal must have a working `DISPLAY`. The window shows the
scene, latest **saved** camera image, capture thumbnails, barcode state and
coverage progress. Esc stops acquisition and retains partial evidence. For
headless capture, omit `--viewer` and set `MUJOCO_GL=egl`. While the window
is focused, press **Z** to zoom the displayed saved-image preview in and **X**
to zoom out (1×–3×). This only crops the on-screen preview; all original images
and capture poses remain unchanged.

The sequence is discovery, overview, feasible close label view, eight accessible
azimuth stops, overlapping pitch stations derived from FOV/height, neutral
return, and return to base. Frames are taken while stopped after a simulated
settle interval, not during translation or the pitch ramp. Raw bursts are
saved; decoding checks the top two sharp candidates. No hit permits only one
additional accessible front-side recovery pose. A confirmed synthetic fault
stops acquisition before the remaining sweep.

## Number of images and selection

**24 is a sampling grid, not a universal minimum.** A frame may show multiple
height bands at one azimuth. Eight viewing directions are finite samples of
360 degrees, not proof that every surface is visible. Label decoding and fine
damage have different pixel-resolution needs.

`selected-manifest.json` minimizes image count, then bytes, over the captured
quality-approved pool while preserving measured band/component coverage and
readable label evidence. Duplicate pixels are grouped only when their
coverage/provenance agree. Unique fault/conflict requirements remain pinned.
Missing evidence is reported, not removed from the required set. Exact search
reports `proven_for_captured_candidate_pool`; time/node exhaustion reports
`bounded_heuristic`. Neither claims a global optimum over all possible poses.

Measured component visibility uses synthetic pixels and extent thresholds;
it does **not** establish cracks, tightness, locking function or safe use.
The result always retains human review and `safe_to_use=false`.

## Files and ZIP

- `frames/`: every original lossless RGB capture, metric depth array and
  recovery metadata sidecar.
- `capture-manifest.json`: original IDs, hashes, shutter transforms, pitch,
  provenance and measured coverage.
- `selected-manifest.json`: processing subset, count, bytes and solver status.
- `sweep-report.json`: label result, coverage gaps, loop stop, return/neutral
  state and packaging measurements.
- `gallery.html`: all saved images with selected images marked.
- `live-preview.png`: own-window preview when the viewer is enabled.
- `selected-evidence.zip`: optional selected originals and manifest only.

ZIP uses **ZIP_STORED**: bundling without extra compression or image degradation.
Packaging runs on a separate bounded worker after acquisition, records bytes
and elapsed time, and is omitted on time/size failure. Already-compressed images
rarely benefit from DEFLATE. Nothing is transmitted; an inference endpoint would
usually need extracted images, not a ZIP directly.

## Guards and failure demonstrations

The simulated envelope is at most eight normal stops, six pitch stations per
stop, five frames per burst, 300 acquisition frames, one recovery and a
configurable monotonic deadline. Repeated stations, invalid configuration,
blocked paths, decoder limits and I/O backpressure cannot reset the budget.
Neutral cleanup and partial manifests are retained on failure.
Image writes and optional packaging use private, terminable worker processes;
shutdown does not wait indefinitely on a stalled worker. Viewer cancellation
cannot interrupt the simulation's neutral cleanup.
On packaging timeout, a `.zip.tmp` may be retained for later cleanup rather than
performing another potentially blocking filesystem operation on the capture path.

```bash
python -m ultron evidence-sweep --out runs/no-code --variant no-barcode
python -m ultron evidence-sweep --out runs/blocked-side --variant blocked
python -m ultron evidence-sweep --out runs/seeded-fault --variant fault
python -m ultron evidence-sweep --out runs/frame-limit --max-frames 3
python -m ultron evidence-sweep --out runs/time-limit --deadline 0.01
```

All output directories must be new. `--pitch-limit` may restrict the proposed
simulation envelope (maximum 35 degrees); that value is **not a B2 hardware
limit**. Insufficient pitch/visibility stays a coverage gap.

## No-training Unitree posture contract

The official [B2 C++ SportClient](https://github.com/unitreerobotics/unitree_sdk2/blob/5ea10f3230e41c6ab62aa79f49f84afa685d84aa/include/unitree/robot/b2/sport/sport_client.hpp)
and [ROS B2 helper](https://github.com/unitreerobotics/unitree_ros2/blob/bdb68620f3c98f60fa40a0c8f0a7205b62c6b0f5/example/src/include/common/ros2_b2_sport_client.h)
declare `Euler(roll,pitch,yaw)`. This is the future existing-controller interface,
not a new learned policy. The Python SDK's `FreeEuler(bool)` is not a numeric
pitch setter; Go2 interfaces and limits must not be substituted.

The sweep calls the in-process `SimulatedPosture.euler()` mock with angles in
radians. It checks pitch-only bounds and simulated motion state, then
interpolates the kinematic body pose; it is not a Unitree SDK or DDS service.
Translation is blocked while pitched. Capture and pitch are blocked while
simulated translation is active. The local adapter simulates stop,
pitch-only interpolation, settle, exposure and neutral return with fixed
camera extrinsics. Tune `--pitch-limit`, `--pitch-step` and
`--pitch-interval` only for this simulation; see [pitch notes](B2_PITCH_NOTES.md).
Actual B2 pitch limits,
firmware response, balance and independent stop behavior remain unverified.
Hardware adapter is **disabled**. See integrated Chapter 04 sections A.3-A.9
and [SIM_TO_HARDWARE.md](SIM_TO_HARDWARE.md).

RGB/depth serve capture evidence. LiDAR supports localization/costmaps only in
the separate ROS autonomy integration. This demo uses the known simulation grid;
`--nav auto` in the older patrol is not proof of integrated Nav2/LiDAR operation.

## Recorded local demonstration

`runs/body-pitch-demo-final` completed in the one-window viewer: 90 originals,
9 selected images, all declared synthetic angle/height/component requirements
covered, rendered `SIM-LAD-001` QR decoded, neutral and return to base confirmed.
RGB data was reduced from 7.21 MB to 0.703 MB without changing the originals.
The selected ZIP is about 0.731 MB; its worker completed in about 37 ms locally.
These are measured results for this fixture and annotated candidate pool, not a
universal minimum or hardware performance. Open that run's `gallery.html` for
saved images and `live-preview.png` for the captured viewer layout.
