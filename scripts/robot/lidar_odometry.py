#!/usr/bin/env python3
"""Lidar odometry for the B2: the robot publishes no odometry and no base frame, only the lidar's cloud.

  /scan_cloud (lidar_link)  ->  TF odom -> base_link, TF base_link -> lidar_link, /odom

base_link is level on the floor right below the lidar, so heights in it are heights above the floor
(Nav2's obstacle band, pointcloud_to_laserscan, the lidar candidates). Each scan's floor plane gives the
lidar's height and tilt (hall recording: 0.71 m, about 1 degree, varying by half a degree as the robot
walks; 1 degree is 9 cm at 5 m, more than a lying ladder is tall). KISS-ICP (`ultron.protocol.bag.
LidarOdometry`) gives the motion; odom is base_link at the first scan, planar (x, y, yaw).
Both transforms carry the cloud's stamp. Read-only towards the robot: it subscribes and publishes TF.
"""

import argparse
import math
import sys
import time
from pathlib import Path

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from tf2_ros import TransformBroadcaster

sys.path.append(str(Path(__file__).resolve().parents[2] / "src"))  # the repo's code, if not installed
from ultron.protocol.bag import LidarOdometry  # noqa: E402

FLOOR_RING = (1.0, 6.0)  # metres around the lidar where floor points are taken
FLOOR_BAND = 0.15  # metres either side of the last floor plane
MIN_FLOOR_POINTS = 1500
MAX_TILT = math.radians(10)
HEIGHT_RANGE = (0.3, 1.3)  # plausible lidar heights above the floor


def points_of(message):
    offsets = {f.name: f.offset for f in message.fields}
    if (offsets.get("y"), offsets.get("z")) != (offsets["x"] + 4, offsets["x"] + 8):
        raise ValueError("cloud without consecutive float32 x, y, z")
    raw = np.frombuffer(message.data, np.uint8).reshape(-1, message.point_step)
    points = np.ascontiguousarray(raw[:, offsets["x"] : offsets["x"] + 12]).view(np.float32).reshape(-1, 3)
    return points[np.isfinite(points).all(axis=1)].astype(np.float64)


def floor_plane(points, last_height=None):
    """(normal, height) of the floor in the lidar frame, or None. Height: lidar above the plane."""
    ring = np.hypot(points[:, 0], points[:, 1])
    near = points[(ring > FLOOR_RING[0]) & (ring < FLOOR_RING[1])]
    if last_height is None:  # first guess: the most common height below the lidar
        below = near[near[:, 2] < -HEIGHT_RANGE[0]]
        if len(below) < MIN_FLOOR_POINTS:
            return None
        counts, edges = np.histogram(below[:, 2], bins=np.arange(-HEIGHT_RANGE[1], -HEIGHT_RANGE[0], 0.05))
        level = edges[counts.argmax()] + 0.025
    else:
        level = -last_height
    floor = near[np.abs(near[:, 2] - level) < FLOOR_BAND]
    if len(floor) < MIN_FLOOR_POINTS:
        return None
    (a, b, c), *_ = np.linalg.lstsq(np.c_[floor[:, :2], np.ones(len(floor))], floor[:, 2], rcond=None)
    normal = np.array([-a, -b, 1.0]) / math.sqrt(a * a + b * b + 1)
    height = -c / math.sqrt(a * a + b * b + 1)
    if math.acos(min(1.0, normal[2])) > MAX_TILT or not HEIGHT_RANGE[0] <= height <= HEIGHT_RANGE[1]:
        return None
    return normal, height


def level_rotation(normal):
    """The rotation (no yaw) taking the floor normal, seen from the lidar, onto +z."""
    z = np.array([0.0, 0.0, 1.0])
    axis, cos = np.cross(normal, z), float(normal @ z)
    sin = np.linalg.norm(axis)
    if sin < 1e-9:
        return np.eye(3)
    k = axis / sin
    skew = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + sin * skew + (1 - cos) * skew @ skew


def quaternion(rotation):
    m = rotation
    w = math.sqrt(max(0.0, 1 + m[0, 0] + m[1, 1] + m[2, 2])) / 2
    x = math.copysign(math.sqrt(max(0.0, 1 + m[0, 0] - m[1, 1] - m[2, 2])) / 2, m[2, 1] - m[1, 2])
    y = math.copysign(math.sqrt(max(0.0, 1 - m[0, 0] + m[1, 1] - m[2, 2])) / 2, m[0, 2] - m[2, 0])
    z = math.copysign(math.sqrt(max(0.0, 1 - m[0, 0] - m[1, 1] + m[2, 2])) / 2, m[1, 0] - m[0, 1])
    return x, y, z, w


def matrix(rotation, translation):
    out = np.eye(4)
    out[:3, :3], out[:3, 3] = rotation, translation
    return out


class LidarOdometryNode(Node):
    def __init__(self, args):
        super().__init__("ultron_lidar_odometry")
        self.args = args
        self.odometry = LidarOdometry()
        self.tf = TransformBroadcaster(self)
        self.odom_pub = self.create_publisher(Odometry, args.odom_topic, 10)
        self.base_lidar = None  # 4x4 base_link -> lidar (height, tilt), from the latest good floor
        self.origin = None  # 4x4 inverse of the first base_link pose in KISS's frame: makes odom level
        self.last = None  # (stamp, x, y, yaw) for the velocity
        self.scans = self.floors = 0
        self.busy, self.gaps = 0.0, 0  # seconds spent on scans; scans missed (stamp gaps over 1.5 periods)
        self.last_stamp = None
        self.create_subscription(PointCloud2, args.cloud, self.on_cloud, qos_profile_sensor_data)
        self.create_timer(10.0, self.report)

    def report(self):
        height = self.base_lidar[2, 3] if self.base_lidar is not None else float("nan")
        pose = (
            f"x={self.last[1]:.2f} y={self.last[2]:.2f} yaw={self.last[3]:.2f}" if self.last else "none yet"
        )
        took = 1000 * self.busy / max(1, self.scans)
        self.get_logger().info(
            f"{self.scans} scans ({took:.0f} ms each, {self.gaps} gaps in the stamps), floor in "
            f"{self.floors}; lidar {height:.2f} m above it; pose {pose}"
        )

    def on_cloud(self, message):
        start = time.monotonic()
        stamp = message.header.stamp.sec + message.header.stamp.nanosec * 1e-9
        if self.last_stamp is not None and stamp - self.last_stamp > 0.15:  # the Helios turns at 10 Hz
            self.gaps += 1
        self.last_stamp = stamp
        try:
            self._on_cloud(message)
        finally:
            self.busy += time.monotonic() - start

    def _on_cloud(self, message):
        try:
            points = points_of(message)
        except (ValueError, KeyError) as error:
            self.get_logger().warn(f"{error}: not used", once=True)
            return
        self.scans += 1
        floor = floor_plane(points, None if self.base_lidar is None else self.base_lidar[2, 3])
        if floor is not None:
            self.floors += 1
            normal, height = floor
            self.base_lidar = matrix(level_rotation(normal), (0.0, 0.0, height))
        if self.base_lidar is None:
            self.get_logger().warn("no floor in view yet: waiting", throttle_duration_sec=5.0)
            return
        self.odometry.update(points)
        kiss_base = self.odometry.matrix @ np.linalg.inv(self.base_lidar)  # base_link in KISS's frame
        if self.origin is None:
            self.origin = np.linalg.inv(kiss_base)
        pose = self.origin @ kiss_base
        x, y, yaw = float(pose[0, 3]), float(pose[1, 3]), math.atan2(pose[1, 0], pose[0, 0])
        self.publish(message.header.stamp, message.header.frame_id, x, y, yaw)

    def publish(self, stamp, lidar_frame, x, y, yaw):
        a = self.args
        odom_base = TransformStamped()
        odom_base.header.stamp, odom_base.header.frame_id, odom_base.child_frame_id = (
            stamp,
            a.odom_frame,
            a.base_frame,
        )
        odom_base.transform.translation.x, odom_base.transform.translation.y = x, y
        odom_base.transform.rotation.z, odom_base.transform.rotation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        base_lidar = TransformStamped()
        base_lidar.header.stamp, base_lidar.header.frame_id = stamp, a.base_frame
        base_lidar.child_frame_id = a.lidar_frame or lidar_frame
        base_lidar.transform.translation.z = float(self.base_lidar[2, 3])
        q = quaternion(self.base_lidar[:3, :3])
        r = base_lidar.transform.rotation
        r.x, r.y, r.z, r.w = q
        self.tf.sendTransform([odom_base, base_lidar])

        odom = Odometry()
        odom.header.stamp, odom.header.frame_id, odom.child_frame_id = stamp, a.odom_frame, a.base_frame
        odom.pose.pose.position.x, odom.pose.pose.position.y = x, y
        odom.pose.pose.orientation = odom_base.transform.rotation
        now = stamp.sec + stamp.nanosec * 1e-9
        if self.last and 0 < now - self.last[0] < 1.0:
            dt = now - self.last[0]
            dx, dy = x - self.last[1], y - self.last[2]
            c, s = math.cos(yaw), math.sin(yaw)
            odom.twist.twist.linear.x, odom.twist.twist.linear.y = (
                (c * dx + s * dy) / dt,
                (-s * dx + c * dy) / dt,
            )
            odom.twist.twist.angular.z = math.remainder(yaw - self.last[3], math.tau) / dt
        self.last = (now, x, y, yaw)
        self.odom_pub.publish(odom)


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--cloud", default="/scan_cloud")
    parser.add_argument("--odom-topic", default="/odom")
    parser.add_argument("--odom-frame", default="odom")
    parser.add_argument("--base-frame", default="base_link")
    parser.add_argument(
        "--lidar-frame", default="", help="child of base_link (default: the cloud's frame_id)"
    )
    args, ros_args = parser.parse_known_args()
    rclpy.init(args=ros_args)
    node = LidarOdometryNode(args)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
