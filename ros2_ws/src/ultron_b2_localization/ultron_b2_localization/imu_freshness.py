"""Fail-closed runtime gate for the experimental MOLA IMU-assisted path."""

import json
import math
import time
from collections import deque


class ImuFreshnessGuard:
    """Require ordered, recent IMU and odometry time before passing MOLA odometry."""

    def __init__(
        self,
        max_age_s=0.15,
        max_sensor_skew_s=0.15,
        max_odom_age_s=0.5,
        future_tolerance_s=0.05,
        clock_stall_s=0.5,
        clock_jump_s=0.5,
        recovery_samples=5,
    ):
        values = (
            max_age_s,
            max_sensor_skew_s,
            max_odom_age_s,
            future_tolerance_s,
            clock_stall_s,
            clock_jump_s,
        )
        if not all(math.isfinite(float(v)) and float(v) > 0 for v in values):
            raise ValueError("IMU gate time limits must be finite and positive")
        if (
            max_age_s > 0.15
            or max_sensor_skew_s > 0.15
            or max_odom_age_s > 0.5
            or future_tolerance_s > 0.1
            or clock_stall_s > 0.5
            or clock_jump_s > 0.5
        ):
            raise ValueError("IMU gate limits exceed the proposed sim/replay safety bounds")
        if not isinstance(recovery_samples, int) or not 5 <= recovery_samples <= 1000:
            raise ValueError("recovery_samples must be between 5 and 1000")
        self.max_age_s = float(max_age_s)
        self.max_sensor_skew_s = float(max_sensor_skew_s)
        self.max_odom_age_s = float(max_odom_age_s)
        self.future_tolerance_s = float(future_tolerance_s)
        self.clock_stall_s = float(clock_stall_s)
        self.clock_jump_s = float(clock_jump_s)
        self.recovery_samples = recovery_samples
        self.armed = False
        self.ever_armed = False
        self.fault_reason = None
        self.last_imu_stamp = None
        self.last_imu_rx = None
        self.good_imu_samples = 0
        self.last_odom_stamp = None
        self.imu_history = deque(maxlen=2048)
        self.last_ros_time = None
        self.last_clock_progress_rx = None

    def _trip(self, reason):
        self.armed = False
        self.fault_reason = reason
        self.last_imu_stamp = None
        self.last_imu_rx = None
        self.good_imu_samples = 0
        self.imu_history.clear()
        self.last_odom_stamp = None

    def _clear_samples(self):
        self.last_imu_stamp = None
        self.last_imu_rx = None
        self.good_imu_samples = 0
        self.imu_history.clear()
        self.last_odom_stamp = None

    def observe_clock(self, now_ros_s, now_steady_s):
        if not math.isfinite(now_ros_s) or now_ros_s <= 0:
            if self.armed:
                self._trip("CLOCK_UNAVAILABLE")
            return False
        if self.last_ros_time is None:
            self.last_ros_time = now_ros_s
            self.last_clock_progress_rx = now_steady_s
            return True
        delta = now_ros_s - self.last_ros_time
        if delta < 0:
            if self.armed:
                self._trip("CLOCK_MOVED_BACKWARD")
            else:
                self._clear_samples()
            self.last_ros_time = now_ros_s
            self.last_clock_progress_rx = now_steady_s
            return False
        if delta > self.clock_jump_s:
            if self.armed:
                self._trip("CLOCK_JUMPED_FORWARD")
            else:
                self._clear_samples()
            self.last_ros_time = now_ros_s
            self.last_clock_progress_rx = now_steady_s
            return False
        if delta > 1e-6:
            self.last_ros_time = now_ros_s
            self.last_clock_progress_rx = now_steady_s
        elif (
            self.last_clock_progress_rx is not None
            and now_steady_s - self.last_clock_progress_rx > self.clock_stall_s
        ):
            if self.armed:
                self._trip("CLOCK_STALLED")
            else:
                self._clear_samples()
            return False
        return True

    def _fresh_imu(self, now_ros_s, now_steady_s):
        if self.last_imu_stamp is None or self.last_imu_rx is None:
            return False
        stamp_age = now_ros_s - self.last_imu_stamp
        receipt_age = now_steady_s - self.last_imu_rx
        return -self.future_tolerance_s <= stamp_age <= self.max_age_s and 0 <= receipt_age <= self.max_age_s

    def observe_imu(self, stamp_s, valid, now_ros_s, now_steady_s):
        if not self.observe_clock(now_ros_s, now_steady_s):
            return False
        if self.last_imu_rx is not None and now_steady_s - self.last_imu_rx > self.max_age_s:
            if self.armed:
                self._trip("IMU_MISSING_OR_STALE")
            else:
                self._clear_samples()
        if not valid or not math.isfinite(stamp_s) or stamp_s <= 0:
            self._trip("IMU_INVALID")
            return False
        if self.last_imu_stamp is not None:
            delta = stamp_s - self.last_imu_stamp
            if delta <= 0:
                self._trip("IMU_TIMESTAMP_NOT_INCREASING")
                return False
            if delta > self.clock_jump_s:
                self._trip("IMU_TIMESTAMP_DISCONTINUITY")
                return False
        age = now_ros_s - stamp_s
        if age > self.max_age_s:
            self._trip("IMU_TIMESTAMP_STALE")
            return False
        if age < -self.future_tolerance_s:
            self._trip("IMU_TIMESTAMP_IN_FUTURE")
            return False
        self.last_imu_stamp = stamp_s
        self.last_imu_rx = now_steady_s
        self.imu_history.append(stamp_s)
        oldest_kept_stamp = now_ros_s - (self.max_odom_age_s + self.max_sensor_skew_s)
        while self.imu_history and self.imu_history[0] < oldest_kept_stamp:
            self.imu_history.popleft()
        self.good_imu_samples += 1
        if (
            not self.ever_armed
            and self.fault_reason is None
            and self.good_imu_samples >= self.recovery_samples
            and self._fresh_imu(now_ros_s, now_steady_s)
        ):
            self.armed = self.ever_armed = True
        return True

    def observe_odom(self, stamp_s, valid, now_ros_s, now_steady_s):
        if not self.observe_clock(now_ros_s, now_steady_s):
            return False
        if not valid or not math.isfinite(stamp_s) or stamp_s <= 0:
            self._trip("ODOMETRY_INVALID")
            return False
        if self.last_odom_stamp is not None and stamp_s <= self.last_odom_stamp:
            self._trip("ODOMETRY_TIMESTAMP_NOT_INCREASING")
            return False
        age = now_ros_s - stamp_s
        if age > self.max_odom_age_s or age < -self.future_tolerance_s:
            self._trip("ODOMETRY_TIMESTAMP_OUT_OF_RANGE")
            return False
        self.last_odom_stamp = stamp_s
        if self.armed:
            if not self._fresh_imu(now_ros_s, now_steady_s):
                self._trip("IMU_MISSING_OR_STALE")
                return False
            if (
                not self.imu_history
                or min(abs(stamp_s - sample) for sample in self.imu_history) > self.max_sensor_skew_s
            ):
                self._trip("IMU_ODOMETRY_TIME_SKEW")
                return False
            return True
        return False

    def tick(self, now_ros_s, now_steady_s):
        if not self.observe_clock(now_ros_s, now_steady_s):
            return False
        if self.armed and not self._fresh_imu(now_ros_s, now_steady_s):
            self._trip("IMU_MISSING_OR_STALE")
        return self.armed

    def arm(self, now_ros_s, now_steady_s):
        if self.armed:
            return True, "already armed"
        if not self.observe_clock(now_ros_s, now_steady_s):
            return False, self.fault_reason or "CLOCK_NOT_ADVANCING"
        if self.good_imu_samples < self.recovery_samples:
            return False, f"need {self.recovery_samples} consecutive fresh ordered IMU samples"
        if not self._fresh_imu(now_ros_s, now_steady_s):
            return False, "latest IMU sample is stale"
        self.armed = True
        self.ever_armed = True
        self.fault_reason = None
        self.last_odom_stamp = None
        return True, "explicitly armed with fresh ordered IMU data"

    def status(self):
        if self.armed:
            state = "ARMED"
        elif self.fault_reason:
            state = "INHIBITED"
        elif self.good_imu_samples >= self.recovery_samples:
            state = "READY_TO_ARM"
        else:
            state = "ARM_REQUIRED"
        return {
            "state": state,
            "reason": self.fault_reason or ("ARM_REQUIRED" if not self.armed else ""),
            "armed": self.armed,
            "ready_samples": min(self.good_imu_samples, self.recovery_samples),
            "required_samples": self.recovery_samples,
            "ready_to_arm": self.good_imu_samples >= self.recovery_samples,
        }


def imu_message_is_finite(msg):
    """Require gyro and acceleration; orientation may be explicitly unavailable."""
    orientation_cov = tuple(msg.orientation_covariance)
    gyro_cov = tuple(msg.angular_velocity_covariance)
    accel_cov = tuple(msg.linear_acceleration_covariance)
    if not orientation_cov or not gyro_cov or not accel_cov:
        return False
    required = (
        msg.angular_velocity.x,
        msg.angular_velocity.y,
        msg.angular_velocity.z,
        *gyro_cov,
        msg.linear_acceleration.x,
        msg.linear_acceleration.y,
        msg.linear_acceleration.z,
        *accel_cov,
        *orientation_cov,
    )
    if orientation_cov[0] != -1:
        required += (msg.orientation.x, msg.orientation.y, msg.orientation.z, msg.orientation.w)
    return gyro_cov[0] != -1 and accel_cov[0] != -1 and all(math.isfinite(value) for value in required)


def imu_message_is_valid(msg, expected_frame_id="imu_link"):
    """Require the sensor frame matching MOLA's configured fixed extrinsic."""
    header = getattr(msg, "header", None)
    return bool(
        expected_frame_id
        and header is not None
        and getattr(header, "frame_id", None) == expected_frame_id
        and imu_message_is_finite(msg)
    )


def odom_message_is_finite(msg):
    pose = msg.pose.pose
    twist = msg.twist.twist
    values = (
        pose.position.x,
        pose.position.y,
        pose.position.z,
        pose.orientation.x,
        pose.orientation.y,
        pose.orientation.z,
        pose.orientation.w,
        twist.linear.x,
        twist.linear.y,
        twist.linear.z,
        twist.angular.x,
        twist.angular.y,
        twist.angular.z,
    )
    norm = math.sqrt(
        sum(v * v for v in (pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w))
    )
    return all(math.isfinite(value) for value in values) and norm > 1e-12


class MolaImuFreshnessGateNode:
    """ROS relay that never forwards MOLA odometry before a fresh-IMU sample window."""

    def __init__(self, node):
        from nav_msgs.msg import Odometry
        from rclpy.clock import Clock, ClockType
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        from sensor_msgs.msg import Imu
        from std_msgs.msg import String
        from std_srvs.srv import Trigger

        self.node = node
        p = lambda name, default: node.declare_parameter(name, default).value  # noqa: E731
        self.odom_out = p("odom_out", "mola/odom_imu_guarded")
        self.state_topic = p("state_topic", "state/imu_freshness")
        self.guard = ImuFreshnessGuard(
            max_age_s=float(p("max_age_s", 0.15)),
            max_sensor_skew_s=float(p("max_sensor_skew_s", 0.15)),
            max_odom_age_s=float(p("max_odom_age_s", 0.5)),
            future_tolerance_s=float(p("future_tolerance_s", 0.05)),
            clock_stall_s=float(p("clock_stall_s", 0.5)),
            clock_jump_s=float(p("clock_jump_s", 0.5)),
            recovery_samples=int(p("recovery_samples", 5)),
        )
        self.odom_pub = node.create_publisher(
            Odometry, self.odom_out, QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        )
        latched = QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL
        )
        self.state_pub = node.create_publisher(String, self.state_topic, latched)
        sensor_qos = QoSProfile(depth=100, reliability=ReliabilityPolicy.BEST_EFFORT)
        reliable = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        node.create_subscription(Imu, p("imu_topic", "sensors/imu/data"), self._on_imu, sensor_qos)
        node.create_subscription(Odometry, p("odom_in", "mola/odom_raw"), self._on_odom, reliable)
        self.arm_service = node.create_service(Trigger, p("arm_service", "imu_gate/arm"), self._arm)
        self.steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.last_status = None
        self.timer = node.create_timer(0.02, self._tick, clock=self.steady_clock)
        self._publish_status()

    def _now_ros(self):
        return self.node.get_clock().now().nanoseconds * 1e-9

    @staticmethod
    def _stamp(msg):
        return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

    def _on_imu(self, msg):
        self.guard.observe_imu(
            self._stamp(msg), imu_message_is_valid(msg, "imu_link"), self._now_ros(), time.monotonic()
        )
        self._publish_status()

    def _on_odom(self, msg):
        if self.guard.observe_odom(
            self._stamp(msg), odom_message_is_finite(msg), self._now_ros(), time.monotonic()
        ):
            self.odom_pub.publish(msg)
        self._publish_status()

    def _arm(self, request, response):
        del request
        ok, reason = self.guard.arm(self._now_ros(), time.monotonic())
        response.success, response.message = ok, reason
        self._publish_status()
        return response

    def _tick(self):
        self.guard.tick(self._now_ros(), time.monotonic())
        self._publish_status()

    def _publish_status(self):
        status = self.guard.status()
        encoded = json.dumps(status, sort_keys=True)
        if encoded != self.last_status:
            from std_msgs.msg import String

            self.state_pub.publish(String(data=encoded))
            self.last_status = encoded


def main(argv=None):
    from .node_runtime import run

    run("mola_imu_freshness_gate", MolaImuFreshnessGateNode, argv)


if __name__ == "__main__":
    main()
