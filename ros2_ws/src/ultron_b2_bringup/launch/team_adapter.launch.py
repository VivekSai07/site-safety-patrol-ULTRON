"""Om's odometry + SLAM in place of the team's, behind the team stack's localization contract.

Started by scripts/robot/launch.sh when ULTRON_LOCALIZATION is om_mola | om_kiss | om_b2 (default team_kiss
keeps scripts/robot/lidar_odometry.py + launch/robot_nav.launch.py slam_toolbox). Runs, under namespace /om:

  description      robot_state_publisher: base_link -> lidar_link etc. (ultron_b2_description, calibration_profile)
  preprocess       cloud_filter (cloud -> points_filtered), cloud_to_scan (-> /scan)
  odometry         odom_source mola | kiss | b2 (ultron_b2_localization/launch/odometry.launch.py)
  slam             slam_toolbox mapping (default) or localization on map:= (ultron_b2_localization/launch/slam.launch.py)

Team contract (what the relay, dashboard bridge, pipeline and Nav2 read; exactly one publisher each):
  TF map -> odom -> base_link -> lidar_link, /odom, /map, /map_metadata, /scan; input cloud (default /scan_cloud).

    ros2 launch ultron_b2_bringup team_adapter.launch.py backend:=om_mola [cloud:=/scan_cloud]
        [calibration_profile:=real] [slam_mode:=mapping] [map:=] [use_sim_time:=false]

Simulation/replay first: the om_* backends are not validated on the real B2 (docs/b2_ros_stack/INTEGRATION_ADAPTERS.md).
"""

from launch_ros.actions import Node, PushRosNamespace, SetRemap
from launch_ros.substitutions import FindPackageShare

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution

NAMESPACE = "om"
BACKENDS = {"om_mola": "mola", "om_kiss": "kiss", "om_b2": "b2"}


def team_remaps(cloud):
    """Relative names of the om stack -> the team stack's absolute topic names."""
    return [
        ("sensors/lidar/points", cloud),
        ("state/odom", "/odom"),
        ("map", "/map"),
        ("map_metadata", "/map_metadata"),
        ("sensors/scan", "/scan"),
    ]


def odom_source(backend):
    if backend not in BACKENDS:
        raise ValueError(f"backend must be one of {sorted(BACKENDS)}, not {backend!r}")
    return BACKENDS[backend]


def _include(package, path, arguments, condition=None):
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([FindPackageShare(package), "launch", path])),
        launch_arguments=arguments,
        condition=condition,
    )


def _stack(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    source = odom_source(arg("backend"))
    profile, sim_time, cloud = arg("calibration_profile"), arg("use_sim_time"), arg("cloud")
    run_mode = "replay" if sim_time == "true" else "live"
    preprocess = [
        Node(
            package="ultron_b2_preprocess",
            executable=name,
            name=name,
            output="screen",
            parameters=[
                PathJoinSubstitution(
                    [FindPackageShare("ultron_b2_preprocess"), "config", f"{name}_{profile}.yaml"]
                ),
                {"use_sim_time": sim_time == "true"},
            ],
        )
        for name in ("cloud_filter", "cloud_to_scan")
    ]
    actions = (
        [PushRosNamespace(NAMESPACE)]
        + [SetRemap(src, dst) for src, dst in team_remaps(cloud)]
        + [
            _include(
                "ultron_b2_description",
                "description.launch.py",
                [("calibration_profile", profile), ("use_sim_time", sim_time)],
                condition=IfCondition(LaunchConfiguration("publish_description")),
            ),
            *preprocess,
            _include(
                "ultron_b2_localization",
                "odometry.launch.py",
                [
                    ("odom_source", source),
                    ("run_mode", run_mode),
                    ("calibration_profile", profile),
                    ("use_sim_time", sim_time),
                ],
            ),
            _include(
                "ultron_b2_localization",
                "slam.launch.py",
                [
                    ("mode", arg("slam_mode")),
                    ("run_mode", run_mode),
                    ("odom_source", source),
                    ("use_sim_time", sim_time),
                    ("map", arg("map")),
                    ("provenance", f"ULTRON_B2_{run_mode}_SLAM_TOOLBOX_ESTIMATE"),
                ],
            ),
        ]
    )
    return [
        LogInfo(
            msg=f'team_adapter: backend {arg("backend")} (odom_source {source}), cloud {cloud}, '
            f'slam {arg("slam_mode")}, outputs /odom /map /scan + TF map->odom->base_link'
        ),
        GroupAction(actions),
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("backend", default_value="om_mola", choices=sorted(BACKENDS)),
            DeclareLaunchArgument("cloud", default_value="/scan_cloud"),
            DeclareLaunchArgument("calibration_profile", default_value="real", choices=["sim", "real"]),
            DeclareLaunchArgument("slam_mode", default_value="mapping", choices=["mapping", "localization"]),
            DeclareLaunchArgument(
                "map", default_value="", description="map_id[:version] | dir | yaml (localization)"
            ),
            DeclareLaunchArgument("publish_description", default_value="true", choices=["true", "false"]),
            DeclareLaunchArgument("use_sim_time", default_value="false", choices=["true", "false"]),
            OpaqueFunction(function=_stack),
        ]
    )
