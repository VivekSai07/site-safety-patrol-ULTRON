"""Fail-closed temporal supervision for experimental MOLA IMU-assisted odometry."""

import math
from types import SimpleNamespace

import pytest
from ultron_b2_localization.imu_freshness import ImuFreshnessGuard


def _guard(**overrides):
    return ImuFreshnessGuard(
        **(
            {
                "max_age_s": 0.15,
                "max_sensor_skew_s": 0.15,
                "future_tolerance_s": 0.05,
                "clock_stall_s": 0.5,
                "clock_jump_s": 0.5,
                "recovery_samples": 5,
            }
            | overrides
        )
    )


def _feed_imu(guard, start=10.0, now_steady=1.0, count=5, step=0.01):
    for i in range(count):
        stamp = start + i * step
        assert guard.observe_imu(stamp, True, stamp + 0.001, now_steady + i * 0.001)


def test_startup_never_forwards_without_measurements_and_arms_after_stable_stream():
    guard = _guard()
    assert not guard.observe_odom(9.99, True, 10.0, 1.0)
    assert guard.status()["state"] == "ARM_REQUIRED"
    _feed_imu(guard, start=10.01, now_steady=1.001)
    assert guard.status()["state"] == "ARMED"
    assert guard.arm(10.051, 1.01) == (True, "already armed")
    assert guard.observe_odom(10.05, True, 10.051, 1.01)


@pytest.mark.parametrize(
    ("bad_stamp", "reason"),
    [
        (10.02, "IMU_TIMESTAMP_NOT_INCREASING"),
        (9.9, "IMU_TIMESTAMP_NOT_INCREASING"),
        (10.7, "IMU_TIMESTAMP_DISCONTINUITY"),
        (10.2, "IMU_TIMESTAMP_IN_FUTURE"),
        (math.nan, "IMU_INVALID"),
    ],
)
def test_invalid_or_unordered_imu_latches_inhibit(bad_stamp, reason):
    guard = _guard()
    _feed_imu(guard, count=3)
    assert not guard.observe_imu(bad_stamp, True, 10.031, 1.01)
    assert not guard.armed
    assert guard.status()["reason"] == reason
    assert guard.good_imu_samples == 0


def test_stale_but_increasing_imu_timestamp_is_rejected():
    guard = _guard()
    _feed_imu(guard, count=3)
    assert not guard.observe_imu(10.03, True, 10.25, 1.01)
    assert guard.status()["reason"] == "IMU_TIMESTAMP_STALE"


def test_nonfinite_sensor_content_is_not_treated_as_an_imu_sample():
    from ultron_b2_localization.imu_freshness import imu_message_is_finite

    quat = SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0)
    vector = SimpleNamespace(x=0.0, y=0.0, z=0.0)
    msg = SimpleNamespace(
        orientation=quat,
        orientation_covariance=[0.0] * 9,
        angular_velocity=vector,
        angular_velocity_covariance=[0.0] * 9,
        linear_acceleration=vector,
        linear_acceleration_covariance=[0.0] * 9,
    )
    assert imu_message_is_finite(msg)
    msg.angular_velocity.x = math.inf
    assert not imu_message_is_finite(msg)


@pytest.mark.parametrize("frame_id", ["imu_link", ""])
def test_imu_frame_must_match_the_configured_fixed_extrinsic(frame_id):
    from ultron_b2_localization.imu_freshness import imu_message_is_valid

    quat = SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0)
    vector = SimpleNamespace(x=0.0, y=0.0, z=0.0)
    msg = SimpleNamespace(
        header=SimpleNamespace(frame_id=frame_id),
        orientation=quat,
        orientation_covariance=[0.0] * 9,
        angular_velocity=vector,
        angular_velocity_covariance=[0.0] * 9,
        linear_acceleration=vector,
        linear_acceleration_covariance=[0.0] * 9,
    )
    assert imu_message_is_valid(msg) is (frame_id == "imu_link")
    msg.header.frame_id = "lidar_link"
    assert not imu_message_is_valid(msg)


@pytest.mark.parametrize(("gyro_flag", "accel_flag"), [(-1.0, 0.0), (0.0, -1.0)])
def test_unavailable_required_imu_components_are_rejected(gyro_flag, accel_flag):
    from ultron_b2_localization.imu_freshness import imu_message_is_finite

    quat = SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0)
    vector = SimpleNamespace(x=0.0, y=0.0, z=0.0)
    gyro_cov, accel_cov = [0.0] * 9, [0.0] * 9
    gyro_cov[0], accel_cov[0] = gyro_flag, accel_flag
    msg = SimpleNamespace(
        orientation=quat,
        orientation_covariance=[-1.0] + [0.0] * 8,
        angular_velocity=vector,
        angular_velocity_covariance=gyro_cov,
        linear_acceleration=vector,
        linear_acceleration_covariance=accel_cov,
    )
    assert not imu_message_is_finite(msg)


def test_zero_covariances_are_accepted_but_orientation_may_be_unavailable():
    from ultron_b2_localization.imu_freshness import imu_message_is_finite

    quat = SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0)
    vector = SimpleNamespace(x=0.0, y=0.0, z=0.0)
    msg = SimpleNamespace(
        orientation=quat,
        orientation_covariance=[-1.0] + [0.0] * 8,
        angular_velocity=vector,
        angular_velocity_covariance=[0.0] * 9,
        linear_acceleration=vector,
        linear_acceleration_covariance=[0.0] * 9,
    )
    assert imu_message_is_finite(msg)


def test_receipt_timeout_sensor_skew_and_bad_odometry_all_inhibit():
    guard = _guard()
    _feed_imu(guard, count=5)
    assert guard.arm(10.041, 1.01)[0]
    assert not guard.observe_odom(10.0, True, 10.51, 1.02)
    assert guard.status()["reason"] == "ODOMETRY_TIMESTAMP_OUT_OF_RANGE"

    guard = _guard()
    _feed_imu(guard, count=5)
    assert guard.arm(10.041, 1.01)[0]
    assert not guard.observe_odom(10.04, True, 10.041, 1.20)
    assert guard.status()["reason"] == "IMU_MISSING_OR_STALE"

    guard = _guard()
    _feed_imu(guard, count=5)
    assert guard.arm(10.041, 1.01)[0]
    assert not guard.observe_odom(10.041, False, 10.042, 1.02)
    assert guard.status()["reason"] == "ODOMETRY_INVALID"


def test_nonincreasing_odometry_and_cross_sensor_skew_latch_inhibit():
    guard = _guard()
    _feed_imu(guard, count=5)
    assert guard.observe_odom(10.041, True, 10.042, 1.01)
    assert not guard.observe_odom(10.041, True, 10.043, 1.02)
    assert guard.status()["reason"] == "ODOMETRY_TIMESTAMP_NOT_INCREASING"

    guard = _guard()
    _feed_imu(guard, count=5)
    assert not guard.observe_odom(10.2, True, 10.151, 1.01)
    assert guard.status()["reason"] == "IMU_ODOMETRY_TIME_SKEW"


def test_delayed_odometry_matches_historical_imu_but_latest_imu_stays_fresh():
    guard = _guard()
    for i in range(50):
        stamp = 9.80 + i * 0.01
        assert guard.observe_imu(stamp, True, stamp + 0.001, 1.0 + i * 0.01)

    assert guard.armed
    assert guard.observe_odom(9.80, True, 10.30, 1.50)
    assert guard.armed


def test_stale_estimate_and_unmatched_history_inhibit_until_explicit_recovery():
    guard = _guard()
    _feed_imu(guard)
    assert guard.armed
    assert not guard.observe_odom(9.53, True, 10.041, 1.01)
    assert guard.status()["reason"] == "ODOMETRY_TIMESTAMP_OUT_OF_RANGE"
    _feed_imu(guard, start=10.05, now_steady=1.02)
    assert not guard.armed
    assert guard.arm(10.091, 1.04)[0]
    assert guard.observe_odom(10.09, True, 10.091, 1.04)

    guard = _guard()
    _feed_imu(guard, start=10.25, count=5)
    assert guard.armed
    assert not guard.observe_odom(10.0, True, 10.30, 1.05)
    assert guard.status()["reason"] == "IMU_ODOMETRY_TIME_SKEW"


def test_clock_stall_and_discontinuity_require_fresh_samples_and_explicit_rearm():
    guard = _guard()
    _feed_imu(guard)
    assert guard.arm(10.041, 1.01)[0]
    assert not guard.tick(10.041, 1.6)
    assert guard.status()["reason"] == "CLOCK_STALLED"
    assert not guard.arm(10.041, 1.61)[0]

    guard = _guard()
    _feed_imu(guard)
    assert guard.arm(10.041, 1.01)[0]
    assert not guard.tick(11.0, 1.02)
    assert guard.status()["reason"] == "CLOCK_JUMPED_FORWARD"
    _feed_imu(guard, start=11.0, now_steady=1.03)
    assert not guard.armed
    assert guard.arm(11.041, 1.04)[0]


@pytest.mark.parametrize(
    "kwargs",
    [
        {"max_age_s": 0.151},
        {"max_sensor_skew_s": 0.151},
        {"max_odom_age_s": 0.501},
        {"future_tolerance_s": 0.11},
        {"clock_stall_s": 0.51},
        {"clock_jump_s": 0.51},
        {"recovery_samples": 4},
    ],
)
def test_sim_replay_limits_cannot_be_relaxed_beyond_bounded_ranges(kwargs):
    with pytest.raises(ValueError):
        _guard(**kwargs)


def test_missing_odom_transform_ages_localization_to_stale():
    from ultron_b2_localization.monitor_core import DEFAULT_PARAMS, LocalizationMonitor

    monitor = LocalizationMonitor(DEFAULT_PARAMS, "sim-map", 1)
    matcher = SimpleNamespace(score=lambda *_: 1.0)
    points = [[0.0, 0.0]]
    for i in range(DEFAULT_PARAMS["valid_consecutive"]):
        t = 10.0 + i * 0.01
        monitor.note_scan(t)
        monitor.update_scan(t, (0.0, 0.0, 0.0), points, matcher)
    assert monitor.state == "VALID"
    monitor.note_scan(10.55)
    monitor.update_scan(10.55, None, points, matcher)
    monitor.tick(10.6)
    assert monitor.state == "STALE"
    assert "transform" in monitor.reason
