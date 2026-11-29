"""Opt-in isolated ROS graph test for the IMU-dependent MOLA odometry gate."""

import json
import os
import time

import pytest

pytestmark = pytest.mark.skipif(
    os.environ.get("ULTRON_IMU_GATE_TEST") != "1", reason="opt-in isolated IMU freshness graph test"
)


def test_imu_loss_stops_odometry_until_explicit_rearm():
    assert os.environ.get("ROS_DOMAIN_ID") == "73"
    assert os.environ.get("ROS_LOCALHOST_ONLY") == "1"
    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import Imu
    from std_msgs.msg import String
    from std_srvs.srv import Trigger
    from ultron_b2_localization.imu_freshness import MolaImuFreshnessGateNode

    rclpy.init()
    executor = SingleThreadedExecutor()
    node = Node(
        "imu_gate_test",
        namespace="/ultron/replay",
        parameter_overrides=[
            Parameter("use_sim_time", Parameter.Type.BOOL, False),
            Parameter("max_age_s", Parameter.Type.DOUBLE, 0.1),
            Parameter("max_sensor_skew_s", Parameter.Type.DOUBLE, 0.1),
            Parameter("future_tolerance_s", Parameter.Type.DOUBLE, 0.05),
            Parameter("clock_stall_s", Parameter.Type.DOUBLE, 0.5),
            Parameter("clock_jump_s", Parameter.Type.DOUBLE, 0.5),
            Parameter("recovery_samples", Parameter.Type.INTEGER, 5),
        ],
    )
    peer = Node("imu_gate_test_peer", namespace="/ultron/replay")
    impl = MolaImuFreshnessGateNode(node)  # noqa: F841
    imu_pub = peer.create_publisher(Imu, "sensors/imu/data", 10)
    raw_odom_pub = peer.create_publisher(Odometry, "mola/odom_raw", 10)
    gated, statuses = [], []
    peer.create_subscription(Odometry, "mola/odom_imu_guarded", gated.append, 10)
    latched = QoSProfile(
        depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL
    )
    peer.create_subscription(
        String, "state/imu_freshness", lambda msg: statuses.append(json.loads(msg.data)), latched
    )
    client = peer.create_client(Trigger, "imu_gate/arm")
    executor.add_node(node)
    executor.add_node(peer)

    def spin_for(duration):
        until = time.monotonic() + duration
        while time.monotonic() < until:
            executor.spin_once(timeout_sec=0.005)

    def now_ns():
        return peer.get_clock().now().nanoseconds

    last_imu_ns = [0]

    def publish_imu(frame_id="imu_link"):
        msg = Imu()
        msg.header.frame_id = frame_id
        last_imu_ns[0] = max(now_ns(), last_imu_ns[0] + 1)
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(last_imu_ns[0], 10**9)
        msg.orientation.w = 1.0
        imu_pub.publish(msg)
        spin_for(0.015)

    def publish_odom(stamp_ns=None):
        msg = Odometry()
        stamp = stamp_ns or now_ns()
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp, 10**9)
        msg.pose.pose.orientation.w = 1.0
        raw_odom_pub.publish(msg)
        spin_for(0.03)

    def arm():
        assert client.wait_for_service(timeout_sec=3.0)
        future = client.call_async(Trigger.Request())
        deadline = time.monotonic() + 3.0
        while not future.done() and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.01)
        assert future.done(), "explicit arm service timed out"
        return future.result()

    try:
        spin_for(0.1)
        assert gated == []
        publish_imu("lidar_link")
        assert statuses[-1]["reason"] == "IMU_INVALID"
        assert gated == []
        for _ in range(5):
            publish_imu()
        response = arm()
        assert response.success, response.message
        publish_imu()
        publish_odom(now_ns() - 600_000_000)
        assert gated == []
        assert statuses[-1]["reason"] == "ODOMETRY_TIMESTAMP_OUT_OF_RANGE"

        for _ in range(5):
            publish_imu()
        assert arm().success
        publish_imu()
        publish_odom(last_imu_ns[0] + 1_000_000)
        assert len(gated) == 1

        spin_for(0.2)
        publish_odom()
        assert len(gated) == 1
        assert statuses[-1]["state"] == "INHIBITED"
        assert statuses[-1]["reason"] == "IMU_MISSING_OR_STALE"
        assert not arm().success, "stale IMU must not re-arm"

        for _ in range(5):
            publish_imu()
        assert statuses[-1]["state"] == "INHIBITED" and statuses[-1]["ready_to_arm"]
        assert arm().success
        publish_imu()
        publish_odom(last_imu_ns[0] + 1_000_000)
        assert len(gated) == 2
    finally:
        executor.remove_node(node)
        executor.remove_node(peer)
        node.destroy_node()
        peer.destroy_node()
        executor.shutdown()
        rclpy.shutdown()
