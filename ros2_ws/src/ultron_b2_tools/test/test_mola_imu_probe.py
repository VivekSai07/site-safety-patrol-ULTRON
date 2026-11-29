import math
import struct
from pathlib import Path

import pytest
from sensor_msgs.msg import PointField
from ultron_b2_tools.mola_imu_probe import (
    GRAVITY,
    _point_cloud,
    gravity_vector,
    quaternion_to_euler,
    run,
    wall_points,
)


def test_synthetic_wall_is_fixed_planar_and_in_sensor_range():
    points = wall_points()
    assert len(points) == 861
    assert all(point[0] == 4.0 for point in points)
    assert all(1.0 < math.sqrt(sum(axis * axis for axis in point)) < 6.0 for point in points)


def test_acceleration_perturbation_preserves_gravity_magnitude():
    zero = gravity_vector(0.0)
    tilted = gravity_vector(12.0)
    assert zero == pytest.approx((0.0, 0.0, GRAVITY))
    assert math.sqrt(sum(axis * axis for axis in tilted)) == pytest.approx(GRAVITY)
    assert tilted[1] < 0.0
    assert tilted[2] < GRAVITY


def test_point_cloud_has_expected_xyz32_layout():
    cloud = _point_cloud(1_234_000_005, [(4.0, 0.5, -0.25)])
    assert (cloud.header.stamp.sec, cloud.header.stamp.nanosec) == (1, 234_000_005)
    assert cloud.header.frame_id == "lidar_link"
    assert [(field.name, field.offset, field.datatype, field.count) for field in cloud.fields] == [
        ("x", 0, PointField.FLOAT32, 1),
        ("y", 4, PointField.FLOAT32, 1),
        ("z", 8, PointField.FLOAT32, 1),
    ]
    assert bytes(cloud.data) == struct.pack("<fff", 4.0, 0.5, -0.25)


def test_quaternion_to_euler_reports_degrees():
    yaw = math.radians(30.0)
    result = quaternion_to_euler(
        type(
            "Q",
            (),
            {
                "x": 0.0,
                "y": 0.0,
                "z": math.sin(yaw / 2.0),
                "w": math.cos(yaw / 2.0),
            },
        )()
    )
    assert result == pytest.approx((0.0, 0.0, 30.0))


def test_probe_refuses_domain_zero_before_starting_vendor_runtime(monkeypatch):
    monkeypatch.setenv("ROS_DOMAIN_ID", "0")
    monkeypatch.setenv("ROS_LOCALHOST_ONLY", "1")
    with pytest.raises(RuntimeError, match="refusing ROS_DOMAIN_ID 0"):
        run(Path.cwd())
