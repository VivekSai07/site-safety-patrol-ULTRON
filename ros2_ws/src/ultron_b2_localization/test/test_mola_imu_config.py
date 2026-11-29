"""MOLA IMU deskew stays opt-in and requires explicit calibration and clock evidence."""

import importlib.util
from pathlib import Path

import pytest

path = Path(__file__).parents[1] / "launch" / "odometry.launch.py"
spec = importlib.util.spec_from_file_location("mola_imu_launch", path)
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)


def test_lidar_only_does_not_enable_imu():
    assert module.mola_imu_settings("lidar_only", "real", "", "", "false") == {}


def test_mola_defaults_explicitly_remain_lidar_only(monkeypatch):
    package_root = Path(__file__).parents[1]
    monkeypatch.setattr(
        module,
        "get_package_share_directory",
        lambda package: str(package_root) if package == module.PKG else "/mola/share",
    )

    env = module.mola_environment("real")

    assert env["MOLA_IMU_TOPIC"] == ""
    assert env["MOLA_DESKEW_METHOD"] == "MotionCompensationMethod::Linear"
    assert env["MOLA_USE_FIXED_IMU_POSE"] == "false"
    assert env["MOLA_IMU_GRAVITY_CORRECTION"] == "true"


@pytest.mark.parametrize(
    ("profile", "calibration_id"),
    [("sim", "sim:ultron_b2_description/calibration/sim.yaml"), ("real", "measured:imu-mount-survey-001")],
)
def test_lio_uses_pinned_mola_imu_interface(profile, calibration_id):
    env = module.mola_imu_settings("imu_lio", profile, "0,-0.02,0.05,0,0,0", calibration_id, "true")

    assert env["MOLA_IMU_TOPIC"] == "sensors/imu/data"
    assert env["MOLA_IMU_QOS_RELIABILITY"] == "best_effort"
    assert env["MOLA_DESKEW_METHOD"] == "MotionCompensationMethod::IMU"
    assert env["MOLA_USE_FIXED_IMU_POSE"] == "true"
    assert [
        env[key]
        for key in (
            "IMU_POSE_X",
            "IMU_POSE_Y",
            "IMU_POSE_Z",
            "IMU_POSE_YAW",
            "IMU_POSE_PITCH",
            "IMU_POSE_ROLL",
        )
    ] == ["0.0", "-0.02", "0.05", "0.0", "0.0", "0.0"]


@pytest.mark.parametrize(
    ("profile", "pose", "calibration_id", "timebase_verified", "message"),
    [
        ("real", "", "measured:record", "true", "imu_extrinsic"),
        ("real", "0,0,0,0,0,0", "", "true", "imu_calibration_id"),
        ("real", "0,0,0,0,0,0", "measured:record", "false", "imu_timebase_verified"),
        ("real", "0,0,0,0,0,0", "assumed:placeholder", "true", "imu_calibration_id"),
        ("sim", "0,0,0,0,0,0", "measured:record", "true", "imu_calibration_id"),
        ("real", "0,0,0,0,nan,0", "measured:record", "true", "finite"),
        ("real", "0,0,0,0,0", "measured:record", "true", "six comma-separated"),
    ],
)
def test_lio_refuses_missing_or_unverified_inputs(profile, pose, calibration_id, timebase_verified, message):
    with pytest.raises(ValueError, match=message):
        module.mola_imu_settings("imu_lio", profile, pose, calibration_id, timebase_verified)


def test_unknown_mode_is_refused():
    with pytest.raises(ValueError, match="imu_mode"):
        module.mola_imu_settings("fake_fusion", "real", "", "", "true")


def test_imu_lio_is_not_silently_accepted_for_other_odom_sources():
    from launch import LaunchContext

    context = LaunchContext()
    context.launch_configurations.update(
        {
            "odom_source": "kiss",
            "calibration_profile": "real",
            "imu_mode": "imu_lio",
            "run_mode": "replay",
            "points_topic": "",
            "use_sim_time": "true",
        }
    )

    with pytest.raises(RuntimeError, match="only with odom_source:=mola"):
        module._nodes(context)


def test_imu_lio_is_refused_for_live_bringup():
    from launch import LaunchContext

    context = LaunchContext()
    context.launch_configurations.update(
        {
            "odom_source": "mola",
            "run_mode": "live",
            "calibration_profile": "real",
            "imu_mode": "imu_lio",
            "points_topic": "",
            "use_sim_time": "false",
        }
    )
    with pytest.raises(RuntimeError, match="only for sim/replay"):
        module._nodes(context)


def test_imu_lio_requires_sim_or_replay_clock():
    from launch import LaunchContext

    context = LaunchContext()
    context.launch_configurations.update(
        {
            "odom_source": "mola",
            "run_mode": "",
            "calibration_profile": "real",
            "imu_mode": "imu_lio",
            "points_topic": "",
            "use_sim_time": "true",
        }
    )
    with pytest.raises(RuntimeError, match="only for sim/replay"):
        module._nodes(context)


def test_launch_wires_guarded_imu_settings_only_into_mola(monkeypatch):
    from launch import LaunchContext

    package_root = Path(__file__).parents[1]
    monkeypatch.setattr(
        module,
        "get_package_share_directory",
        lambda package: str(package_root) if package == module.PKG else "/mola/share",
    )
    monkeypatch.setattr(module, "Node", lambda **kwargs: kwargs)
    context = LaunchContext()
    context.launch_configurations.update(
        {
            "odom_source": "mola",
            "run_mode": "replay",
            "calibration_profile": "real",
            "imu_mode": "imu_lio",
            "imu_extrinsic": "0.1,0.2,0.3,1,2,3",
            "imu_calibration_id": "measured:imu-mount-survey-001",
            "imu_timebase_verified": "true",
            "points_topic": "",
            "use_sim_time": "true",
        }
    )

    nodes = module._nodes(context)
    mola = nodes[0]
    env = mola["additional_env"]
    assert env["MOLA_IMU_TOPIC"] == "sensors/imu/data"
    assert env["MOLA_DESKEW_METHOD"] == "MotionCompensationMethod::IMU"
    assert env["MOLA_IMU_GRAVITY_CORRECTION"] == "true"
    assert env["IMU_POSE_X"] == "0.1"
    assert env["IMU_POSE_ROLL"] == "3.0"
    assert [node["executable"] for node in nodes] == [
        "mola-cli",
        "mola_imu_freshness_gate",
        "odom_planarizer",
    ]
    assert nodes[1]["parameters"][0]["max_age_s"] == 0.15
    assert nodes[1]["parameters"][0]["max_sensor_skew_s"] == 0.15
    assert nodes[1]["parameters"][0]["max_odom_age_s"] == 0.5
    assert nodes[2]["parameters"][0]["odom_in"] == "mola/odom_imu_guarded"
