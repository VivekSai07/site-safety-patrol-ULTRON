# MOLA IMU gravity-correction probe

This is a synthetic sensitivity experiment against the installed MOLA-LO
3.6.0 `mola-cli` runtime. It compares identical LiDAR wall scans while changing
only the synthetic accelerometer vector, then repeats the tilted-input case
with MOLA's IMU gravity correction disabled. The state estimator's separate
IMU propagation is disabled in all trials. The one-wall point cloud leaves a
roll degree of freedom deliberately underconstrained.

Run from the repository root:

```bash
bash ros2_ws/src/ultron_b2_tools/scripts/run_mola_imu_probe.sh
```

The script uses only the existing local `ultron-b2-dev:humble` image and does
not pull an image. It starts a `--network none`, read-only container, grants
write access only to a newly named run directory under the package's ignored
`runs/` tree, and uses ROS domain 71 with localhost-only discovery. No robot,
bag, external sensor data, or motion interface is involved. If the local image
does not contain `mola_lidar_odometry` 3.6.0, it fails rather than substituting
another version.

Each run records `summary.json`, per-trial `observations.json`, MOLA's
`mola.log`, and ROS logs. A completed run requires MOLA to discover both
synthetic publishers and produce at least three `lidar_odometry/pose`
observations per trial. The enabled zero-vector and enabled tilted-vector
cases hold the pipeline configuration fixed, while the disabled trial controls
for a gravity-correction effect. MOLA's own
`Map-origin verticality reference captured from the accelerometer` log line is
the direct internal observation: the parsed `pitch`, `roll`, and `tilt` in each
trial are stored in `observations.json`. A matching reference for the injected
zero and tilted vectors, with no reference logged when the correction is
disabled, establishes that those ROS IMU measurements reached and changed
MOLA's gravity-reference state.

Published odometry is also recorded, but unchanged pose output does not negate
the internal-reference evidence: this static, map-origin setup seeds its pose
at identity, and all three trials may publish the same trajectory. It does mean
this probe does not establish a changed registered trajectory or the magnitude
of a gravity correction in the output.

This probe does **not** claim inertial deskew: the synthetic clouds intentionally
have no per-point timestamps. It does not calibrate an IMU, establish gravity
accuracy, validate sensor extrinsics or clocks, model B2 dynamics, establish
real-sensor use, or validate physical performance. To show that the corrected
gravity reference changes the registered trajectory, the next experiment
needs a controlled roll-observable trajectory plus a vendor-observable
deskewed-cloud/ICP diagnostic or another independently measured pose output.
