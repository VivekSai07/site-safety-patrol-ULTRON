"""odom->base_link authority selected by ``odom_source`` (owner: Agent C).

- ``sim``  : nothing here; the simulation driver publishes odom->base_link and ``state/odom``.
- ``mola`` : MOLA-LO (``mola-cli``, separate GPLv3 process) on ``sensors/lidar/points_filtered``, flattened
             by ``odom_planarizer`` (MOLA's own TF is remapped to ``mola/tf_raw``).
- ``kiss`` : KISS-ICP node on the same input.
- ``b2``   : B2 sport-mode odometry adapter (live only; MOCK-TESTED ONLY).

All outputs: TF ``odom -> base_link`` (planar) + nav_msgs/Odometry ``state/odom`` (relative names;
the including launch pushes the namespace). Exactly one of them runs.
"""

import math
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch_ros.actions import Node

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration

PKG = "ultron_b2_localization"
SOURCES = ("sim", "mola", "kiss", "b2")


def _config(name):
    with open(os.path.join(get_package_share_directory(PKG), "config", name)) as f:
        return yaml.safe_load(f)


def mola_environment(profile, points_topic=""):
    cfg = _config("mola_lo.yaml")
    env = dict(cfg["common"])
    env.update(cfg["profiles"].get(profile) or {})
    share = get_package_share_directory("mola_lidar_odometry")
    for key in ("MOLA_STATE_ESTIMATOR_YAML", "MOLA_ODOMETRY_PIPELINE_YAML"):
        if not os.path.isabs(env[key]):
            env[key] = os.path.join(share, env[key])
    if points_topic:
        env["MOLA_LIDAR_TOPIC"] = points_topic
    return {k: str(v) for k, v in env.items()}


def mola_imu_settings(mode, profile, pose, calibration_id, timebase_verified):
    """Build MOLA's opt-in IMU settings from explicit calibration evidence."""
    if mode == "lidar_only":
        return {}
    if mode != "imu_lio":
        raise ValueError(f'imu_mode must be "lidar_only" or "imu_lio", not {mode!r}')
    if profile not in ("sim", "real"):
        raise ValueError(f'calibration_profile must be "sim" or "real", not {profile!r}')
    if timebase_verified != "true":
        raise ValueError("imu_lio requires imu_timebase_verified:=true")
    prefix = "sim:" if profile == "sim" else "measured:"
    calibration_id = calibration_id.strip()
    if not calibration_id.startswith(prefix) or not calibration_id[len(prefix) :].strip():
        requirement = "sim:<source>" if profile == "sim" else "measured:<record-id>"
        raise ValueError(f"imu_lio requires imu_calibration_id with prefix {requirement!r}")

    pose_error = "imu_extrinsic must be six comma-separated finite values: x,y,z,yaw_deg,pitch_deg,roll_deg"
    try:
        values = [float(value.strip()) for value in pose.split(",")]
    except (AttributeError, ValueError):
        raise ValueError(pose_error) from None
    if len(values) != 6 or not all(math.isfinite(value) for value in values):
        raise ValueError(pose_error)

    env = {
        "MOLA_IMU_TOPIC": "sensors/imu/data",
        "MOLA_IMU_QOS_RELIABILITY": "best_effort",
        "MOLA_DESKEW_METHOD": "MotionCompensationMethod::IMU",
        "MOLA_USE_FIXED_IMU_POSE": "true",
    }
    for key, value in zip(
        ("IMU_POSE_X", "IMU_POSE_Y", "IMU_POSE_Z", "IMU_POSE_YAW", "IMU_POSE_PITCH", "IMU_POSE_ROLL"), values
    ):
        env[key] = str(value)
    return env


def imu_gate_parameters(context):
    value = lambda name, default: LaunchConfiguration(name, default=default).perform(context)  # noqa: E731
    params = {
        "max_age_s": float(value("imu_gate_max_age_s", "0.15")),
        "max_sensor_skew_s": float(value("imu_gate_max_sensor_skew_s", "0.15")),
        "max_odom_age_s": float(value("imu_gate_max_odom_age_s", "0.5")),
        "future_tolerance_s": float(value("imu_gate_future_tolerance_s", "0.05")),
        "clock_stall_s": float(value("imu_gate_clock_stall_s", "0.5")),
        "clock_jump_s": float(value("imu_gate_clock_jump_s", "0.5")),
        "recovery_samples": int(value("imu_gate_recovery_samples", "5")),
    }
    from ultron_b2_localization.imu_freshness import ImuFreshnessGuard

    ImuFreshnessGuard(**params)
    return params


def kiss_parameters(profile, points_topic=""):
    cfg = _config("kiss_icp.yaml")
    params = dict(cfg["parameters"])
    params.update(cfg["profiles"].get(profile) or {})
    if points_topic:
        params["points_topic"] = points_topic
    return params


def _nodes(context):
    source = LaunchConfiguration("odom_source").perform(context)
    profile = LaunchConfiguration("calibration_profile").perform(context) or "sim"
    imu_mode = LaunchConfiguration("imu_mode").perform(context)
    run_mode = LaunchConfiguration("run_mode").perform(context)
    points = LaunchConfiguration("points_topic").perform(context)
    sim_time = {"use_sim_time": LaunchConfiguration("use_sim_time").perform(context).lower() == "true"}
    if source not in SOURCES:
        raise RuntimeError(f"odom_source must be one of {SOURCES}, not {source!r}")
    if source != "mola" and imu_mode != "lidar_only":
        raise RuntimeError("imu_mode:=imu_lio is supported only with odom_source:=mola")
    if imu_mode != "lidar_only":
        if run_mode not in ("sim", "replay"):
            raise RuntimeError("imu_mode:=imu_lio is enabled only for sim/replay; live remains disabled")
        if sim_time["use_sim_time"] is not True:
            raise RuntimeError(
                "imu_mode:=imu_lio requires use_sim_time:=true for clock discontinuity supervision"
            )
    if source == "sim":
        return [LogInfo(msg="[state_estimation] odom_source=sim: simulation driver owns odom->base_link")]
    if source == "mola":
        imu_settings = mola_imu_settings(
            imu_mode,
            profile,
            LaunchConfiguration("imu_extrinsic").perform(context),
            LaunchConfiguration("imu_calibration_id").perform(context),
            LaunchConfiguration("imu_timebase_verified").perform(context).lower(),
        )
        share = get_package_share_directory("mola_lidar_odometry")
        gate_params = imu_gate_parameters(context) if imu_mode == "imu_lio" else {}
        planarizer_odom_in = "mola/odom_imu_guarded" if imu_mode == "imu_lio" else "mola/odom_raw"
        actions = [
            Node(
                package="mola_launcher",
                executable="mola-cli",
                name="mola_lidar_odometry",
                output="screen",
                arguments=[os.path.join(share, "mola-cli-launchs", "lidar_odometry_ros2.yaml")],
                additional_env={**mola_environment(profile, points), **imu_settings},
                parameters=[sim_time],
                remappings=[("lidar_odometry/pose", "mola/odom_raw"), ("/tf", "mola/tf_raw")],
            )
        ]
        if imu_mode == "imu_lio":
            actions.append(
                Node(
                    package=PKG,
                    executable="mola_imu_freshness_gate",
                    name="mola_imu_freshness_gate",
                    output="screen",
                    parameters=[gate_params, sim_time],
                )
            )
        # MOLA's ICP pose is 3D even with enforce_planar_motion; its TF and odometry go to private topics and
        # odom_planarizer is the single odom->base_link authority (see odom_planarizer.py).
        actions.append(
            Node(
                package=PKG,
                executable="odom_planarizer",
                name="mola_odom_planarizer",
                output="screen",
                parameters=[{"odom_in": planarizer_odom_in, "odom_out": "state/odom"}, sim_time],
            )
        )
        return actions
    if source == "kiss":
        return [
            Node(
                package=PKG,
                executable="kiss_icp_odometry",
                name="kiss_icp_odometry",
                output="screen",
                parameters=[kiss_parameters(profile, points), sim_time],
            )
        ]
    return [
        Node(
            package=PKG,
            executable="b2_odom_adapter",
            name="b2_odom_adapter",
            output="screen",
            parameters=[sim_time],
        )
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("odom_source", default_value="mola", choices=list(SOURCES)),
            DeclareLaunchArgument("run_mode", default_value=""),
            DeclareLaunchArgument("calibration_profile", default_value="real", choices=["sim", "real"]),
            DeclareLaunchArgument("points_topic", default_value="", description="Override input cloud topic"),
            DeclareLaunchArgument(
                "imu_mode",
                default_value="lidar_only",
                choices=["lidar_only", "imu_lio"],
                description="MOLA only: lidar-only (default) or explicit IMU-assisted deskew",
            ),
            DeclareLaunchArgument(
                "imu_extrinsic",
                default_value="",
                description="Required for imu_lio: x,y,z,yaw_deg,pitch_deg,roll_deg from base_link to imu_link",
            ),
            DeclareLaunchArgument(
                "imu_calibration_id",
                default_value="",
                description="Required for imu_lio: sim:<source> or measured:<record-id>",
            ),
            DeclareLaunchArgument(
                "imu_timebase_verified",
                default_value="false",
                choices=["true", "false"],
                description="Required for imu_lio: affirm LiDAR point and IMU stamps share an aligned timebase",
            ),
            DeclareLaunchArgument(
                "imu_gate_max_age_s",
                default_value="0.15",
                description="Proposed sim/replay IMU freshness threshold; never a hardware setting",
            ),
            DeclareLaunchArgument(
                "imu_gate_max_sensor_skew_s",
                default_value="0.15",
                description="Proposed sim/replay IMU-to-MOLA acquisition-time skew limit",
            ),
            DeclareLaunchArgument(
                "imu_gate_max_odom_age_s",
                default_value="0.5",
                description="Proposed sim/replay odometry-age bound, matching existing downstream limits",
            ),
            DeclareLaunchArgument(
                "imu_gate_future_tolerance_s",
                default_value="0.05",
                description="Proposed sim/replay sensor timestamp future tolerance",
            ),
            DeclareLaunchArgument(
                "imu_gate_clock_stall_s",
                default_value="0.5",
                description="Maximum sim/replay clock stall before IMU odometry is inhibited",
            ),
            DeclareLaunchArgument(
                "imu_gate_clock_jump_s",
                default_value="0.5",
                description="Sim/replay timestamp discontinuities above this inhibit IMU odometry",
            ),
            DeclareLaunchArgument(
                "imu_gate_recovery_samples",
                default_value="5",
                description="Ordered fresh IMU samples required before explicit arm/re-arm",
            ),
            DeclareLaunchArgument("use_sim_time", default_value="true", choices=["true", "false"]),
            OpaqueFunction(function=_nodes),
        ]
    )
