"""Graph-level launch checks: sim/replay stubs start under their namespace; refusals start nothing."""

import subprocess
import time

from _graph import node_list, ros_env, start, stop

# Localization (Agent C): sim odometry comes from the simulator, so state_estimation starts no node; mapping
# starts slam_toolbox. Replay localization without map:= starts MOLA-LO (+ planar relay) plus monitor/map_manager.
# viz/record start nothing with their defaults (viz:=none, record:=none). In sim the drivers sub-launch runs the
# MuJoCo contract bridge (Agent F); replay without bag:=... plays nothing, so no driver node exists.
SLAM_COMMON = {"localization_monitor", "map_manager"}
NAV = {
    "controller_server",
    "local_costmap/local_costmap",
    "planner_server",
    "global_costmap/global_costmap",
    "behavior_server",
    "bt_navigator",
    "velocity_smoother",
    "lifecycle_manager_navigation",
    "zone_mask_server",
    "nav_contract_server",
}  # Agent D; Nav2 stays unconfigured (no map->base_link TF here)
CONTROL_NODES = {
    "twist_mux",
    "active_source_monitor",
    "collision_monitor",
    "lifecycle_manager_control",
    "motion_gate",
    "sim_driver",
}  # Agent D
EXPECTED_SIM = (
    {
        "robot_state_publisher",
        "tf_authority_check",
        "ultron_sim_bridge",
        "cloud_filter",
        "cloud_to_scan",
        "slam_toolbox",
        "mission_placeholder",
    }
    | SLAM_COMMON
    | NAV
    | CONTROL_NODES
)
CONTROL = NAV | CONTROL_NODES | {"mission_placeholder"}
EXPECTED_REPLAY_LOCALIZATION = (EXPECTED_SIM - CONTROL - {"slam_toolbox", "ultron_sim_bridge"}) | {
    "mola_lidar_odometry",
    "mola_odom_planarizer",
}


def _launch(run_mode, domain, *args, wait_s=6.0, expect=None):
    env = ros_env(domain)
    proc = start(["ros2", "launch", "ultron_b2_bringup", f"{run_mode}.launch.py", *args], env)
    time.sleep(wait_s)
    until = None
    if expect is not None:
        until = lambda nodes: proc.poll() is not None or expect <= _stack_nodes(nodes, f"/ultron/{run_mode}")
    nodes = node_list(env, until=until) if proc.poll() is None else []
    return proc, nodes, env


def _stack_nodes(nodes, namespace):
    # tf2_ros TransformListeners spawn hidden transform_listener_impl_<id> nodes; a configured bt_navigator adds
    # per-navigator <navigator>_rclcpp_node helpers. Neither is a stack node of its own.
    names = {n[len(namespace) + 1 :] for n in nodes if n.startswith(namespace + "/")}
    return {
        n for n in names if not n.startswith("transform_listener_impl_") and not n.endswith("_rclcpp_node")
    }


def test_sim_mapping_starts_all_stubs_under_namespace():
    proc, nodes, _ = _launch("sim", 71, "mode:=mapping", expect=EXPECTED_SIM)
    alive = proc.poll() is None
    out = stop(proc)
    assert alive, out
    assert _stack_nodes(nodes, "/ultron/sim") == EXPECTED_SIM, (nodes, out)
    stray = [
        n
        for n in nodes
        if not n.startswith("/ultron/sim/")
        and not n.startswith("/launch_ros_")
        and not n.startswith("/_ros2cli")
    ]
    assert not stray, stray
    assert "[preflight] PASS mode=sim" in out
    assert "Traceback" not in out and "TF_AUTHORITY_VIOLATION" not in out, out
    assert "[ERROR]" not in out, out


def test_replay_starts_no_control_nodes():
    proc, nodes, _ = _launch("replay", 72, "mode:=localization", expect=EXPECTED_REPLAY_LOCALIZATION)
    alive = proc.poll() is None
    out = stop(proc)
    assert alive, out
    started = _stack_nodes(nodes, "/ultron/replay")
    assert started == EXPECTED_REPLAY_LOCALIZATION, (nodes, out)
    assert "Traceback" not in out and "[ERROR]" not in out, out


def test_sim_on_wrong_domain_is_refused_and_starts_nothing():
    proc, nodes, _ = _launch("sim", 74, "mode:=mapping", wait_s=6.0)
    out = stop(proc)
    assert "REFUSED" in out and "ROS_DOMAIN_ID=74" in out, out
    assert not [n for n in nodes if n.startswith("/ultron/")], nodes


def test_sim_wrong_namespace_or_hardware_enable_refused():
    for extra in (["namespace:=/ultron/live"], ["hardware_enable:=true"], ["odom_source:=b2"]):
        proc, nodes, _ = _launch("sim", 71, *extra, wait_s=6.0)
        out = stop(proc)
        assert "REFUSED" in out, (extra, out)
        assert not [n for n in nodes if n.startswith("/ultron/")], (extra, nodes)


def test_mola_lio_starts_and_subscribes_to_simulated_imu():
    """Simulation-only runtime smoke; the assumed sim calibration is not real-sensor evidence."""
    env = ros_env(71)
    description = start(
        [
            "ros2",
            "launch",
            "ultron_b2_description",
            "description.launch.py",
            "calibration_profile:=sim",
        ],
        env,
    )
    state_estimation = start(
        [
            "ros2",
            "launch",
            "ultron_b2_bringup",
            "state_estimation.launch.py",
            "run_mode:=sim",
            "odom_source:=mola",
            "calibration_profile:=sim",
            "use_sim_time:=true",
            "points_topic:=sensors/lidar/points",
            "imu_mode:=imu_lio",
            "imu_extrinsic:=0,-0.02341,0.04927,0,0,0",
            "imu_calibration_id:=sim:ultron_b2_description/calibration/sim.yaml",
            "imu_timebase_verified:=true",
        ],
        env,
    )
    bridge = start(
        [
            "ros2",
            "launch",
            "ultron_b2_sim",
            "sim_bridge.launch.py",
            "odom_source:=mola",
            "calibration_profile:=sim",
            "scan_topic:=sim",
        ],
        env,
    )
    topic_info = ""
    odom_echo = None
    try:
        deadline = time.monotonic() + 50
        while (
            time.monotonic() < deadline
            and description.poll() is None
            and state_estimation.poll() is None
            and bridge.poll() is None
        ):
            info = subprocess.run(
                ["ros2", "topic", "info", "/sensors/imu/data", "--verbose"],
                env=env,
                capture_output=True,
                text=True,
                timeout=8,
            )
            topic_info = info.stdout + info.stderr
            if "mola_lidar_odometry" in topic_info and "mola_imu_freshness_gate" in topic_info:
                break
            time.sleep(0.5)

        if "mola_lidar_odometry" in topic_info and "mola_imu_freshness_gate" in topic_info:
            odom_echo = subprocess.run(
                ["ros2", "topic", "echo", "--once", "/state/odom"],
                env=env,
                capture_output=True,
                text=True,
                timeout=25,
            )
    finally:
        all_alive = all(proc.poll() is None for proc in (description, state_estimation, bridge))
        bridge_output = stop(bridge)
        state_output = stop(state_estimation)
        description_output = stop(description)

    output = description_output + state_output + bridge_output
    assert all_alive, output
    # MOLA and its fail-closed freshness gate both subscribe to the IMU.
    assert "Subscription count: 2" in topic_info, (topic_info, output)
    assert "mola_imu_freshness_gate" in topic_info, (topic_info, output)
    assert "mola_lidar_odometry" in topic_info, (topic_info, output)
    assert odom_echo is not None and odom_echo.returncode == 0, (odom_echo, output)
    assert "header:" in odom_echo.stdout, odom_echo.stdout
    assert "USING THIS LIDAR-ODOMETRY PIPELINE" in state_output, state_output
    assert "Traceback" not in output, output


def test_full_sim_bringup_forwards_mola_imu_opt_in():
    proc, nodes, env = _launch(
        "sim",
        71,
        "mode:=mapping",
        "odom_source:=mola",
        "imu_mode:=imu_lio",
        "imu_extrinsic:=0,-0.02341,0.04927,0,0,0",
        "imu_calibration_id:=sim:ultron_b2_description/calibration/sim.yaml",
        "imu_timebase_verified:=true",
        expect={"mola_lidar_odometry", "mola_odom_planarizer", "ultron_sim_bridge"},
    )
    try:
        info = subprocess.run(
            ["ros2", "topic", "info", "/ultron/sim/sensors/imu/data", "--verbose"],
            env=env,
            capture_output=True,
            text=True,
            timeout=8,
        )
        odom = subprocess.run(
            ["ros2", "topic", "echo", "--once", "/ultron/sim/state/odom"],
            env=env,
            capture_output=True,
            text=True,
            timeout=25,
        )
        alive = proc.poll() is None
    finally:
        output = stop(proc)
    assert alive, output
    assert "mola_lidar_odometry" in _stack_nodes(nodes, "/ultron/sim"), (nodes, output)
    assert info.returncode == 0 and "mola_lidar_odometry" in info.stdout, (info.stdout, output)
    assert odom.returncode == 0 and "header:" in odom.stdout, (odom.stdout, odom.stderr, output)


def test_team_adapter_kiss_publishes_the_team_contract():
    """om_kiss behind team names (/odom, /scan, /map, TF odom->base_link); simulation only, not hardware evidence."""
    env = ros_env(71)
    bridge = start(
        [
            "ros2",
            "launch",
            "ultron_b2_sim",
            "sim_bridge.launch.py",
            "odom_source:=kiss",
            "calibration_profile:=sim",
            "scan_topic:=sim",
        ],
        env,
    )
    adapter = start(
        [
            "ros2",
            "launch",
            "ultron_b2_bringup",
            "team_adapter.launch.py",
            "backend:=om_kiss",
            "cloud:=/sensors/lidar/points",
            "calibration_profile:=sim",
            "use_sim_time:=true",
        ],
        env,
    )
    odom = scan = None
    topics = []
    try:
        deadline = time.monotonic() + 40
        while time.monotonic() < deadline and bridge.poll() is None and adapter.poll() is None:
            topics = subprocess.run(
                ["ros2", "topic", "list"], env=env, capture_output=True, text=True, timeout=8
            ).stdout.split()
            if {"/odom", "/scan", "/map"} <= set(topics):
                break
            time.sleep(0.5)
        odom = subprocess.run(
            ["ros2", "topic", "echo", "--once", "/odom"], env=env, capture_output=True, text=True, timeout=25
        )
        scan = subprocess.run(
            ["ros2", "topic", "echo", "--once", "--field", "header.frame_id", "/scan"],
            env=env,
            capture_output=True,
            text=True,
            timeout=15,
        )
        alive = bridge.poll() is None and adapter.poll() is None
    finally:
        output = stop(adapter) + stop(bridge)
    assert alive, output
    assert {"/odom", "/scan", "/map"} <= set(topics), (topics, output)
    assert odom.returncode == 0 and "child_frame_id: base_link" in odom.stdout, (odom.stdout, output)
    assert scan.returncode == 0 and scan.stdout.strip(), (scan.stdout, output)
    assert "team_adapter: backend om_kiss" in output, output
    assert "Traceback" not in output, output
