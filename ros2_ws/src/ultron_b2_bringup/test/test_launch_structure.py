"""Static checks of the launch skeleton (no processes started)."""

import importlib.util
from pathlib import Path

import pytest
from ultron_b2_bringup.launch_common import SUB_ARGS, build_stack, declare_arguments
from ultron_b2_bringup.modes import CONTROL_SUB_LAUNCHES, SUB_LAUNCHES

LAUNCH = Path(__file__).resolve().parents[1] / "launch"
MOLA_IMU_ARGS = ("imu_mode", "imu_extrinsic", "imu_calibration_id", "imu_timebase_verified")


def _load(path):
    spec = importlib.util.spec_from_file_location(path.stem.replace(".", "_"), path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.generate_launch_description()


@pytest.mark.parametrize("run_mode", ["sim", "replay", "live"])
def test_top_level_launch_files_load_and_declare_args(run_mode):
    ld = _load(LAUNCH / f"{run_mode}.launch.py")
    declared = {a.name for a in ld.get_launch_arguments()}
    assert {"mode", "odom_source", "viz", "record", "hardware_enable", "bag", "namespace"} <= declared
    hw = next(a for a in declare_arguments(run_mode) if a.name == "hardware_enable")
    assert hw.default_value[0].text == "false"


def test_choices_match_brief():
    args = {a.name: a for a in declare_arguments("sim")}
    assert args["mode"].choices == ["mapping", "localization", "nav", "mission"]
    assert args["odom_source"].choices == ["sim", "mola", "kiss", "b2"]
    assert args["viz"].choices == ["none", "foxglove", "rviz_bridge", "both"]
    assert args["record"].choices == ["none", "minimal", "debug", "full"]


@pytest.mark.parametrize("run_mode", ["sim", "replay"])
def test_mola_imu_arguments_are_optional_and_forwarded_to_state_estimation(run_mode):
    from launch import LaunchContext

    top_args = {arg.name: arg for arg in declare_arguments(run_mode)}
    assert set(MOLA_IMU_ARGS) <= set(top_args)
    assert top_args["imu_mode"].default_value[0].text == "lidar_only"
    assert top_args["imu_mode"].choices == ["lidar_only", "imu_lio"]
    assert top_args["imu_timebase_verified"].default_value[0].text == "false"
    assert top_args["imu_timebase_verified"].choices == ["true", "false"]

    state_estimation = next(
        action
        for action in build_stack(run_mode).get_sub_entities()
        if getattr(action, "ultron_sub_launch", None) == "state_estimation"
    )
    forwarded = dict(state_estimation.launch_arguments)
    context = LaunchContext()
    values = {
        "imu_mode": "imu_lio",
        "imu_extrinsic": "0,-0.02341,0.04927,0,0,0",
        "imu_calibration_id": "sim:ultron_b2_description/calibration/sim.yaml",
        "imu_timebase_verified": "true",
    }
    context.launch_configurations.update(values)
    assert all(forwarded[name].perform(context) == value for name, value in values.items())


def test_state_estimation_sublaunch_forwards_mola_imu_arguments():
    from launch import LaunchContext

    ld = _load(LAUNCH / "sub" / "state_estimation.launch.py")
    odometry = ld.entities[-1]
    forwarded = dict(odometry.launch_arguments)
    context = LaunchContext()
    values = {
        "imu_mode": "imu_lio",
        "imu_extrinsic": "0,-0.02341,0.04927,0,0,0",
        "imu_calibration_id": "sim:ultron_b2_description/calibration/sim.yaml",
        "imu_timebase_verified": "true",
    }
    context.launch_configurations.update(values)
    assert all(forwarded[name].perform(context) == value for name, value in values.items())


@pytest.mark.parametrize("run_mode", ["sim", "live"])
def test_identity_backend_is_selectable_and_forwarded_to_mission(run_mode):
    from launch import LaunchContext

    args = {arg.name: arg for arg in declare_arguments(run_mode)}
    assert args["identity_backend"].default_value[0].text == "objectmap"
    assert args["identity_backend"].choices == ["objectmap", "om_registry"]

    mission = next(
        action
        for action in build_stack(run_mode).get_sub_entities()
        if getattr(action, "ultron_sub_launch", None) == "mission"
    )
    forwarded = dict(mission.launch_arguments)
    context = LaunchContext()
    context.launch_configurations["identity_backend"] = "om_registry"
    assert forwarded["identity_backend"].perform(context) == "om_registry"


def test_every_sub_launch_exists_and_loads():
    for name, _owner in SUB_LAUNCHES:
        ld = _load(LAUNCH / "sub" / f"{name}.launch.py")
        declared = {a.name for a in ld.get_launch_arguments()}
        assert set(SUB_ARGS) <= declared, name


@pytest.mark.parametrize("run_mode", ["sim", "replay", "live"])
def test_slam_sub_launch_forwards_run_mode(run_mode):
    from launch import LaunchContext

    ld = _load(LAUNCH / "sub" / "slam.launch.py")
    include = ld.entities[-1]
    context = LaunchContext()
    context.launch_configurations["run_mode"] = run_mode
    assert dict(include.launch_arguments)["run_mode"].perform(context) == run_mode


def test_replay_stack_excludes_command_sub_launches():
    def includes(run_mode):
        return {getattr(a, "ultron_sub_launch", None) for a in build_stack(run_mode).get_sub_entities()} - {
            None
        }

    assert includes("sim") == {name for name, _ in SUB_LAUNCHES}
    assert includes("replay") == {name for name, _ in SUB_LAUNCHES} - set(CONTROL_SUB_LAUNCHES)
    assert includes("live") == includes("sim")


def test_team_adapter_maps_backends_and_team_topic_names():
    adapter = importlib.util.spec_from_file_location("team_adapter", LAUNCH / "team_adapter.launch.py")
    module = importlib.util.module_from_spec(adapter)
    adapter.loader.exec_module(module)
    assert {b: module.odom_source(b) for b in ("om_mola", "om_kiss", "om_b2")} == {
        "om_mola": "mola",
        "om_kiss": "kiss",
        "om_b2": "b2",
    }
    with pytest.raises(ValueError):
        module.odom_source("team_kiss")  # the team backend is started by scripts/robot/launch.sh, not here
    assert dict(module.team_remaps("/scan_cloud")) == {
        "sensors/lidar/points": "/scan_cloud",
        "state/odom": "/odom",
        "map": "/map",
        "map_metadata": "/map_metadata",
        "sensors/scan": "/scan",
    }
    args = {a.name: a for a in module.generate_launch_description().get_launch_arguments()}
    assert args["backend"].choices == ["om_b2", "om_kiss", "om_mola"]
    assert args["use_sim_time"].default_value[0].text == "false"
