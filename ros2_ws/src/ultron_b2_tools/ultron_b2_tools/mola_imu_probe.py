"""Run a synthetic, simulation-only IMU gravity-correction probe against MOLA-LO."""

import argparse
import json
import math
import os
import re
import signal
import struct
import subprocess
import sys
import time
from pathlib import Path

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import Imu, PointCloud2, PointField

MOLA_SHARE = Path("/opt/ros/humble/share/mola_lidar_odometry")
MOLA_CONFIG = MOLA_SHARE / "mola-cli-launchs/lidar_odometry_ros2.yaml"
MOLA_EXECUTABLE = Path("/opt/ros/humble/lib/mola_launcher/mola-cli")
EXPECTED_MOLA_VERSION = "3.6.0"
DOMAIN_ID = 71
TILT_DEG = 12.0
GRAVITY = 9.81


def wall_points():
    """A fixed, single-plane scene with a deliberately underconstrained roll axis."""
    points = []
    for row in range(21):
        z = -1.5 + row * 0.15
        for col in range(41):
            y = -3.0 + col * 0.15
            points.append((4.0, y, z))
    return points


def gravity_vector(roll_deg):
    roll = math.radians(roll_deg)
    return (0.0, -GRAVITY * math.sin(roll), GRAVITY * math.cos(roll))


def quaternion_to_euler(q):
    sinr_cosp = 2.0 * (q.w * q.x + q.y * q.z)
    cosr_cosp = 1.0 - 2.0 * (q.x * q.x + q.y * q.y)
    roll = math.atan2(sinr_cosp, cosr_cosp)
    sinp = 2.0 * (q.w * q.y - q.z * q.x)
    pitch = math.copysign(math.pi / 2.0, sinp) if abs(sinp) >= 1.0 else math.asin(sinp)
    yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
    return tuple(math.degrees(v) for v in (roll, pitch, yaw))


def _point_cloud(stamp_ns, points):
    cloud = PointCloud2()
    cloud.header.stamp.sec, cloud.header.stamp.nanosec = divmod(stamp_ns, 1_000_000_000)
    cloud.header.frame_id = "lidar_link"
    cloud.height = 1
    cloud.width = len(points)
    cloud.fields = [
        PointField(name=name, offset=offset, datatype=PointField.FLOAT32, count=1)
        for name, offset in (("x", 0), ("y", 4), ("z", 8))
    ]
    cloud.is_bigendian = False
    cloud.point_step = 12
    cloud.row_step = cloud.point_step * cloud.width
    cloud.is_dense = True
    cloud.data = b"".join(struct.pack("<fff", *point) for point in points)
    return cloud


class ProbeNode(Node):
    def __init__(self, lidar_topic, imu_topic):
        super().__init__("mola_imu_gravity_probe")
        self.lidar_pub = self.create_publisher(
            PointCloud2, lidar_topic, QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        )
        self.imu_pub = self.create_publisher(Imu, imu_topic, qos_profile_sensor_data)
        self.odom = []
        self.odom_sub = None
        self.output_topic = None

    def discover_odom(self):
        if self.odom_sub:
            return
        for name, types in self.get_topic_names_and_types():
            if name.rstrip("/").endswith("/lidar_odometry/pose") and "nav_msgs/msg/Odometry" in types:
                self.output_topic = name
                self.odom_sub = self.create_subscription(Odometry, name, self.odom.append, 10)
                return

    def publish_imu(self, stamp_ns, acceleration):
        msg = Imu()
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(stamp_ns, 1_000_000_000)
        msg.header.frame_id = "imu_link"
        msg.orientation_covariance[0] = -1.0
        msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z = acceleration
        self.imu_pub.publish(msg)

    def spin_for(self, seconds):
        until = time.monotonic() + seconds
        while time.monotonic() < until:
            self.discover_odom()
            rclpy.spin_once(self, timeout_sec=min(0.03, max(0.0, until - time.monotonic())))


def _mola_env(trial, output_dir):
    env = os.environ.copy()
    env.update(
        {
            "ROS_DOMAIN_ID": str(DOMAIN_ID),
            "ROS_LOCALHOST_ONLY": "1",
            "RMW_IMPLEMENTATION": "rmw_cyclonedds_cpp",
            "HOME": str(output_dir / "home"),
            "ROS_HOME": str(output_dir / "ros-home"),
            "ROS_LOG_DIR": str(output_dir / "ros-log"),
            "MOLA_WITH_GUI": "false",
            "MOLA_LIDAR_TOPIC": trial["lidar_topic"],
            "MOLA_LIDAR_QOS_RELIABILITY": "reliable",
            "MOLA_USE_FIXED_LIDAR_POSE": "true",
            "MOLA_IMU_TOPIC": trial["imu_topic"],
            "MOLA_IMU_QOS_RELIABILITY": "best_effort",
            "MOLA_USE_FIXED_IMU_POSE": "true",
            "MOLA_DESKEW_METHOD": "MotionCompensationMethod::IMU",
            "MOLA_IMU_GRAVITY_CORRECTION": str(trial["gravity_correction"]).lower(),
            "MOLA_IMU_GRAVITY_AVG_SAMPLES": "20",
            "MOLA_IMU_GRAVITY_MAX_AGE": "2.0",
            "MOLA_NAVSTATE_IMU_PROPAGATION": "false",
            "MOLA_NAVSTATE_ENFORCE_PLANAR_MOTION": "false",
            "MOLA_TF_BASE_LINK": "base_link",
            "MOLA_TF_MAP": "odom",
            "MOLA_LOCALIZ_USE_REP105": "false",
            "MOLA_MAX_THREADS": "1",
            "MOLA_STATE_ESTIMATOR_YAML": str(
                MOLA_SHARE / "state-estimator-params/state-estimation-simple.yaml"
            ),
            "MOLA_ODOMETRY_PIPELINE_YAML": str(MOLA_SHARE / "pipelines/lidar3d-default.yaml"),
            "MOLA_VERBOSITY_MOLA_LO": "INFO",
            "MOLA_VERBOSITY_BRIDGE_ROS2": "INFO",
        }
    )
    output_dir.joinpath("home").mkdir(parents=True, exist_ok=True)
    output_dir.joinpath("ros-home").mkdir(parents=True, exist_ok=True)
    output_dir.joinpath("ros-log").mkdir(parents=True, exist_ok=True)
    return env


def _wait_for_subscribers(node, timeout_s=20.0):
    until = time.monotonic() + timeout_s
    while time.monotonic() < until:
        rclpy.spin_once(node, timeout_sec=0.1)
        if node.lidar_pub.get_subscription_count() > 0 and node.imu_pub.get_subscription_count() > 0:
            return
    raise RuntimeError(
        "MOLA did not discover both synthetic sensor publishers: "
        f"lidar_subscribers={node.lidar_pub.get_subscription_count()}, "
        f"ime_subscribers={node.imu_pub.get_subscription_count()}"
    )


def _run_trial(node, trial, parent_dir, scans=24):
    trial_dir = parent_dir / trial["name"]
    trial_dir.mkdir()
    env = _mola_env(trial, trial_dir)
    log_path = trial_dir / "mola.log"
    result = None
    with log_path.open("w", encoding="utf-8") as log:
        proc = subprocess.Popen(
            [str(MOLA_EXECUTABLE), str(MOLA_CONFIG)], stdout=log, stderr=subprocess.STDOUT, env=env
        )
        try:
            _wait_for_subscribers(node)
            # Seed MOLA's trailing accelerometer window before the first scan.
            stamp_ns = time.time_ns()
            for idx in range(40):
                node.publish_imu(stamp_ns + idx * 10_000_000, trial["acceleration"])
                node.spin_for(0.01)
            cloud_points = wall_points()
            for idx in range(scans):
                stamp_ns = time.time_ns()
                for sample in range(3):
                    node.publish_imu(stamp_ns + sample * 10_000_000, trial["acceleration"])
                    node.spin_for(0.01)
                node.lidar_pub.publish(_point_cloud(stamp_ns + 40_000_000, cloud_points))
                node.spin_for(0.08)
            node.spin_for(1.0)
            if not node.odom_sub:
                raise RuntimeError("MOLA odometry publisher was not discovered")
            if len(node.odom) < 3:
                raise RuntimeError(f"MOLA published only {len(node.odom)} odometry observations")
            result = {
                "trial": trial["name"],
                "gravity_correction": trial["gravity_correction"],
                "synthetic_acceleration_m_s2": trial["acceleration"],
                "input_lidar_subscribers": node.lidar_pub.get_subscription_count(),
                "input_imu_subscribers": node.imu_pub.get_subscription_count(),
                "published_lidar_scans": scans,
                "published_imu_samples": 40 + scans * 3,
                "deskew_method": "MotionCompensationMethod::IMU",
                "point_timestamps_present": False,
                "state_estimator_imu_propagation": False,
                "output_topic": node.output_topic,
                "output_count": len(node.odom),
                "odometry": [],
            }
            for msg in node.odom:
                rpy = quaternion_to_euler(msg.pose.pose.orientation)
                result["odometry"].append(
                    {
                        "stamp_s": msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9,
                        "position_m": [
                            msg.pose.pose.position.x,
                            msg.pose.pose.position.y,
                            msg.pose.pose.position.z,
                        ],
                        "orientation_xyzw": [
                            msg.pose.pose.orientation.x,
                            msg.pose.pose.orientation.y,
                            msg.pose.pose.orientation.z,
                            msg.pose.pose.orientation.w,
                        ],
                        "rpy_deg": list(rpy),
                    }
                )
            (trial_dir / "observations.json").write_text(json.dumps(result, indent=2) + "\n")
            return result
        finally:
            if proc.poll() is None:
                proc.send_signal(signal.SIGINT)
                try:
                    proc.wait(timeout=25)
                except subprocess.TimeoutExpired:
                    proc.send_signal(signal.SIGTERM)
                    try:
                        proc.wait(timeout=5)
                    except subprocess.TimeoutExpired:
                        proc.kill()
                        proc.wait(timeout=5)
            if result is not None:
                result["mola_exit_code"] = proc.returncode
                log_text = log_path.read_text(encoding="utf-8", errors="replace")
                reference = re.search(
                    r"Map-origin verticality reference captured from the accelerometer: "
                    r"pitch=([-\d.]+) roll=([-\d.]+) deg \(tilt ([\d.]+) deg\)",
                    log_text,
                )
                result["mola_log_gravity_reference_deg"] = (
                    {
                        "pitch": float(reference.group(1)),
                        "roll": float(reference.group(2)),
                        "tilt": float(reference.group(3)),
                    }
                    if reference
                    else None
                )
                (trial_dir / "observations.json").write_text(json.dumps(result, indent=2) + "\n")
                if proc.returncode not in (0, -signal.SIGINT, 130):
                    raise RuntimeError(f"MOLA exited abnormally with code {proc.returncode}; see {log_path}")


def run(output_dir):
    output_dir = Path(output_dir).resolve()
    if not output_dir.is_dir() or any(output_dir.iterdir()):
        raise ValueError(f"output must be an existing empty ignored run directory: {output_dir}")
    if os.environ.get("ROS_DOMAIN_ID", str(DOMAIN_ID)) == "0":
        raise RuntimeError("refusing ROS_DOMAIN_ID 0")
    if os.environ.get("ROS_LOCALHOST_ONLY", "1") != "1":
        raise RuntimeError("refusing non-local ROS discovery")
    if not MOLA_CONFIG.is_file() or not MOLA_EXECUTABLE.is_file():
        raise RuntimeError(f"MOLA runtime not installed: {MOLA_EXECUTABLE} / {MOLA_CONFIG}")

    version = subprocess.run(
        ["ros2", "pkg", "xml", "mola_lidar_odometry"], check=True, capture_output=True, text=True
    ).stdout
    if f"<version>{EXPECTED_MOLA_VERSION}</version>" not in version:
        raise RuntimeError(f"expected MOLA {EXPECTED_MOLA_VERSION} in this image")

    scenarios = [
        {
            "name": "zero_gravity_vector",
            "gravity_correction": True,
            "acceleration": gravity_vector(0.0),
            "lidar_topic": "/mola_imu_probe/zero/points",
            "imu_topic": "/mola_imu_probe/zero/imu",
        },
        {
            "name": "tilted_gravity_vector",
            "gravity_correction": True,
            "acceleration": gravity_vector(TILT_DEG),
            "lidar_topic": "/mola_imu_probe/tilted/points",
            "imu_topic": "/mola_imu_probe/tilted/imu",
        },
        {
            "name": "gravity_correction_disabled",
            "gravity_correction": False,
            "acceleration": gravity_vector(TILT_DEG),
            "lidar_topic": "/mola_imu_probe/off/points",
            "imu_topic": "/mola_imu_probe/off/imu",
        },
    ]
    os.environ["ROS_DOMAIN_ID"] = str(DOMAIN_ID)
    os.environ["ROS_LOCALHOST_ONLY"] = "1"
    os.environ["RMW_IMPLEMENTATION"] = "rmw_cyclonedds_cpp"
    for path in ("home", "ros-home", "ros-log"):
        (output_dir / path).mkdir(parents=True, exist_ok=True)
    rclpy.init()
    node = ProbeNode("/unused", "/unused")
    results = []
    try:
        for scenario in scenarios:
            # Recreate publishers for each trial so topic names are distinct and the
            # measurement stream cannot leak across conditions.
            node.destroy_node()
            node = ProbeNode(scenario["lidar_topic"], scenario["imu_topic"])
            results.append(_run_trial(node, scenario, output_dir))
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

    def median(values):
        ordered = sorted(values)
        return ordered[len(ordered) // 2] if ordered else None

    medians = {}
    for result in results:
        samples = result["odometry"][-5:]
        medians[result["trial"]] = {
            "roll_deg": median([item["rpy_deg"][0] for item in samples]),
            "pitch_deg": median([item["rpy_deg"][1] for item in samples]),
            "yaw_deg": median([item["rpy_deg"][2] for item in samples]),
            "sample_count": len(samples),
        }
    summary = {
        "status": "completed",
        "vendor": {
            "package": "mola_lidar_odometry",
            "version": EXPECTED_MOLA_VERSION,
            "image_id": os.environ.get("MOLA_IMAGE_ID", "not-provided"),
        },
        "constraints": {
            "synthetic_only": True,
            "hardware_access": False,
            "network_mode_required": "none",
            "ros_domain_id": DOMAIN_ID,
            "ros_localhost_only": True,
            "scene": "fixed planar wall point cloud; roll is deliberately underconstrained",
            "point_timestamps": False,
            "deskew_claim": False,
            "state_estimator_imu_propagation": False,
            "tilt_perturbation_deg": TILT_DEG,
            "not_calibration_or_physical_accuracy": True,
        },
        "trials": results,
        "last_pose_medians_deg": medians,
    }
    (output_dir / "summary.json").write_text(json.dumps(summary, indent=2) + "\n")
    return summary


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", required=True, help="new, empty directory under the ignored runs/ tree")
    args = parser.parse_args(argv)
    try:
        summary = run(args.output)
    except Exception as exc:
        print(f"IMU probe failed: {exc}", file=sys.stderr)
        return 1
    print(json.dumps(summary["last_pose_medians_deg"], indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
