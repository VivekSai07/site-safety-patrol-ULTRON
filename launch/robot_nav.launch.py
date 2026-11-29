"""Mapping and (with nav:=true) navigation on the real B2, inside the robot container (scripts/robot/launch.sh).

  pointcloud_to_laserscan  /scan_cloud -> /scan, a band 0.2-1.5 m above the floor (base_link is level on the
                           floor below the lidar: scripts/robot/lidar_odometry.py)
  slam_toolbox             online async mapping: /map and map -> odom (config/robot/slam.yaml)
  slam:=false              neither of the two above: ULTRON_LOCALIZATION=om_* (scripts/robot/launch.sh) runs Om's
                           odometry + SLAM instead (ros2_ws ultron_b2_bringup team_adapter.launch.py), which
                           publishes the same /scan, /map, /odom and TF map -> odom -> base_link
  map:=/path/map           localise on a saved slam_toolbox pose graph (map.posegraph/.data, from
                           scripts/robot.sh savemap) instead of mapping; map_pose:=x,y,yaw is where the
                           robot starts in that map (default: where the mapping run started)
  nav:=true                Nav2 planner, MPPI controller, behaviours, BT navigator, lifecycle manager
                           (config/robot/nav2.yaml). The controller publishes /cmd_vel; nothing here sends it
                           to the robot (scripts/b2_motion_bridge.py does, when started).

Ported from the Isaac demo-room stand-in (sitegen scripts/b2/nav2_b2_slam.launch.py): wall time, no cmd_vel
lift, odometry from the lidar instead of the simulator's truth.

    ros2 launch launch/robot_nav.launch.py [nav:=true] [slam:=false] [cloud:=/scan_cloud] [use_sim_time:=true]

use_sim_time:=true is for recordings played with --clock (scripts/robot.sh play), never on the robot.
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

CONFIG = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "config", "robot")


def slam_node(context, sim):
    """Mapping by default; with map:=<pose graph prefix>, localisation on that saved map."""
    params = [os.path.join(CONFIG, "slam.yaml"), sim]
    saved = LaunchConfiguration("map").perform(context)
    if not saved:
        return [Node(package="slam_toolbox", executable="async_slam_toolbox_node", name="slam_toolbox",
                     output="screen", parameters=params)]
    if not os.path.isfile(saved + ".posegraph"):
        raise RuntimeError(f"no saved pose graph at {saved}.posegraph")
    pose = [float(v) for v in LaunchConfiguration("map_pose").perform(context).split(",")]
    if len(pose) != 3:
        raise RuntimeError("map_pose:=x,y,yaw (metres, radians)")
    # the localisation values of slam_toolbox's mapper_params_localization.yaml
    local = {"mode": "localization", "map_file_name": saved, "map_start_pose": pose,
             "scan_buffer_size": 3, "loop_match_minimum_chain_size": 3}
    return [Node(package="slam_toolbox", executable="localization_slam_toolbox_node", name="slam_toolbox",
                 output="screen", parameters=params + [local])]


def generate_launch_description():
    sim = {"use_sim_time": ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool)}
    params = [os.path.join(CONFIG, "nav2.yaml"), sim]   # the later dict overrides the file's use_sim_time
    names = ["controller_server", "planner_server", "behavior_server", "bt_navigator"]
    return LaunchDescription([
        DeclareLaunchArgument("nav", default_value="false"),
        DeclareLaunchArgument("cloud", default_value="/scan_cloud"),
        DeclareLaunchArgument("slam", default_value="true"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("map", default_value=""),
        DeclareLaunchArgument("map_pose", default_value="0.0,0.0,0.0"),
        GroupAction(condition=IfCondition(LaunchConfiguration("slam")), actions=[
            Node(package="pointcloud_to_laserscan", executable="pointcloud_to_laserscan_node", name="cloud_to_scan",
                 output="screen", remappings=[("cloud_in", LaunchConfiguration("cloud")), ("scan", "/scan")],
                 parameters=[{"target_frame": "base_link", "transform_tolerance": 0.2,
                              "min_height": 0.2, "max_height": 1.5, "angle_min": -3.14159, "angle_max": 3.14159,
                              "angle_increment": 0.0058, "scan_time": 0.1, "range_min": 0.5, "range_max": 20.0,
                              "use_inf": True, "queue_size": 5}, sim]),
            OpaqueFunction(function=slam_node, args=[sim]),   # mapping, or localisation on map:=...
        ]),
        GroupAction(condition=IfCondition(LaunchConfiguration("nav")), actions=[
            Node(package="nav2_controller", executable="controller_server", output="screen", parameters=params),
            Node(package="nav2_planner", executable="planner_server", name="planner_server", output="screen",
                 parameters=params),
            Node(package="nav2_behaviors", executable="behavior_server", name="behavior_server", output="screen",
                 parameters=params),
            # no automatic recovery (spin, back up, wait) on the real robot: a failure ends the goal
            Node(package="nav2_bt_navigator", executable="bt_navigator", name="bt_navigator", output="screen",
                 parameters=params + [{
                     "default_nav_to_pose_bt_xml": os.path.join(CONFIG, "navigate_to_pose_no_recovery.xml"),
                     "default_nav_through_poses_bt_xml": os.path.join(CONFIG, "navigate_through_poses_no_recovery.xml")}]),
            Node(package="nav2_lifecycle_manager", executable="lifecycle_manager", name="lifecycle_manager_navigation",
                 output="screen", parameters=[{"autostart": True, "node_names": names, "bond_timeout": 0.0}, sim]),
        ]),
    ])
