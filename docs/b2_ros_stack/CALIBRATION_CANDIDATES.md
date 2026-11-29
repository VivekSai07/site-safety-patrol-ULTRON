# Candidate sensor calibration review

The user supplied `calibration.zip` separately from the repository. Its
contents are **candidates**, not evidence that the present robot has been
measured or calibrated. Do not copy the archive, bag or derived data into
Git or apply these values automatically. The archive describes the recording
`rosbag2_2026_11_28-00_48_42`, but does not include the referenced FAST-LIO
configuration or URDF source files. Device identity, source revision,
mounting, timing, transform direction and units still need independent
verification.

## Camera

The recorded `CameraInfo` was checked directly against the local bag:

| Stream | Size | fx, fy | cx, cy | Distortion |
|---|---|---|---|---|
| Color | 1280 x 720 | 643.6365, 642.9008 | 643.4974, 361.9570 | plumb_bob, nonzero |
| Rectified depth | 848 x 480 | 431.0545, 431.0545 | 425.9321, 241.0431 | plumb_bob, zeros |

These match this recording, not necessarily a replacement camera, another
resolution or current hardware. The archive calls the camera D455; the bag
alone does not establish D455 versus D457. Raw color projection must account
for its distortion or use correctly rectified imagery and corresponding
intrinsics. Depth scale remains unverified. Distinct image sizes and the
factory baseline mean raw depth is **not** registered to color.

**Important transform-direction issue:** the archive's `head_link ->
head_color_frame` TF is `T_head_color`: it maps points from the color body
frame into the head/depth body frame. Despite the archive's label, it is
not directly the transform for mapping depth optical points into color
optical points. Both optical rotations and the inverse must be applied.
The bag's separate `depth_to_color` message supplies the optical-convention
transform: translation approximately `[-0.05912939, 0.00008491,
0.00046115]` m, with a column-major rotation array. Inverting and changing
basis on the recorded TF chain reproduces that translation. Verify the
message and convention for the actual driver before using it. The bag
already publishes the internal RealSense static TF; do not duplicate it.

## LiDAR and IMU

The archive reports a FAST-LIO configuration with candidate
`T_imu_lidar` translation `[0.342, 0, 0.179]` m, identity rotation and
time-offset parameter `-0.117302` s. The actual referenced configuration is
not in the archive; neither calibration quality nor the sign and clock
convention of the offset have been established. A timestamp lead against
bag receipt time is not, by itself, the required LiDAR/IMU alignment.
Do **not** apply the offset or use this as a verified measurement.

Reported nominal URDFs disagree about `T_base_imu`: the xacro uses identity;
the SolidWorks model uses `[0, -0.02341, 0.04927]` m. The existing real
profile's IMU pose originates in a Unitree body-IMU model, not an independently
measured Xsens mounting. The reported LiDAR body mount is approximately
`[0.34218, 0, 0.17851]` m with identity rotation; the current real profile
uses an assumed z value of 0.10 m. These are conflicting assumptions, not
grounds to silently change `real.yaml` or `imu_calibration_id`.

The archive reports no measured IMU noise covariance and no measured
camera-to-LiDAR hand-eye transform. Factory internal sensor calibration
does not establish the robot's installed extrinsics or motion accuracy.

## Before using on another recording

1. Identify the actual devices and their active frame tree and stream profiles;
   verify which configured URDF, IMU and camera mounts are physically installed.
2. Measure the installed body-to-LiDAR, body-to-Xsens and body-to-camera poses,
   including axes and rotation; record uncertainty and calibration provenance.
   Measure/validate camera-to-LiDAR alignment when projection is needed.
3. Determine the LiDAR/IMU timebase relationship and offset **including
   sign and application point** from synchronized data; verify per-point
   timestamp semantics. Measure IMU noise if a consumer requires it.
4. First compare candidate configurations using isolated, read-only replay and
   independent reference data. Preserve uncertain/conflicting results.
   The calibration strings and timebase flag on the experimental MOLA launch
   are declarations, not verification, and live IMU mode remains disabled.

No robot connection or hardware motion is authorized by this review.
