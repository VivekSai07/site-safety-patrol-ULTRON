#!/usr/bin/env python3
"""Record source /clock, node-local ROS time and sensor receipt timing in an isolated sim graph."""

import argparse
import json
import math
import os
import statistics
import time
from bisect import bisect_left
from collections import defaultdict
from datetime import datetime, timezone
from pathlib import Path

NS = "/ultron/sim"
TOPICS = {
    "imu": f"{NS}/sensors/imu/data",
    "points_raw": f"{NS}/sensors/lidar/points",
    "points_filtered": f"{NS}/sensors/lidar/points_filtered",
    "mola_odom_raw": f"{NS}/mola/odom_raw",
    "mola_odom_guarded": f"{NS}/mola/odom_imu_guarded",
    "state_odom": f"{NS}/state/odom",
    "ground_truth": f"{NS}/sim/ground_truth/base_pose",
    "imu_gate": f"{NS}/state/imu_freshness",
    "bridge_status": f"{NS}/sim/bridge_status",
}


def _ns(stamp):
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


def _summary(samples, clock_samples):
    clock_wall = [sample["steady_ns"] for sample in clock_samples]
    grouped = defaultdict(list)
    for sample in samples:
        if sample.get("header_ns") is None or not clock_wall:
            continue
        idx = bisect_left(clock_wall, sample["steady_ns"])
        near = min(
            (i for i in (idx - 1, idx) if 0 <= i < len(clock_samples)),
            key=lambda i: abs(clock_wall[i] - sample["steady_ns"]),
        )
        clock = clock_samples[near]
        grouped[sample["topic"]].append(
            {
                "receipt_ns": sample["steady_ns"],
                "header_minus_nearest_clock_ms": (sample["header_ns"] - clock["source_clock_ns"]) / 1e6,
                "local_ros_minus_nearest_clock_ms": (sample["local_ros_ns"] - clock["source_clock_ns"]) / 1e6,
                "header_minus_local_ros_ms": (sample["header_ns"] - sample["local_ros_ns"]) / 1e6,
                "nearest_clock_receipt_delta_ms": (sample["steady_ns"] - clock["steady_ns"]) / 1e6,
            }
        )

    def describe(rows):
        result = {"count": len(rows)}
        for field in (
            "header_minus_nearest_clock_ms",
            "local_ros_minus_nearest_clock_ms",
            "header_minus_local_ros_ms",
            "nearest_clock_receipt_delta_ms",
        ):
            vals = [row[field] for row in rows]
            result[field] = {"min": min(vals), "median": statistics.median(vals), "max": max(vals)}
        receipts = sorted(row["receipt_ns"] for row in rows)
        gaps = [(b - a) / 1e6 for a, b in zip(receipts, receipts[1:])]
        result["receipt_gap_ms"] = (
            {"min": min(gaps), "median": statistics.median(gaps), "max": max(gaps)} if gaps else None
        )
        return result

    clock_offsets = [(s["local_ros_ns"] - s["source_clock_ns"]) / 1e6 for s in clock_samples]
    return {
        "clock_messages": len(clock_samples),
        "clock_node_ros_minus_source_ms": (
            {"min": min(clock_offsets), "median": statistics.median(clock_offsets), "max": max(clock_offsets)}
            if clock_offsets
            else None
        ),
        "topics": {name: describe(rows) for name, rows in grouped.items()},
    }


def _nearest_stamp_correlation(samples, source_topic, target_topic):
    source = [row for row in samples if row["topic"] == source_topic and row.get("header_ns") is not None]
    target = [row for row in samples if row["topic"] == target_topic and row.get("header_ns") is not None]
    if not source or not target:
        return {"source_count": len(source), "target_count": len(target), "matched_count": 0}
    pairs = []
    for row in target:
        nearest = min(source, key=lambda candidate: abs(row["header_ns"] - candidate["header_ns"]))
        pairs.append(
            {
                "sensor_stamp_delta_ms": (row["header_ns"] - nearest["header_ns"]) / 1e6,
                "steady_receipt_delta_ms": (row["steady_ns"] - nearest["steady_ns"]) / 1e6,
            }
        )
    result = {"source_count": len(source), "target_count": len(target), "matched_count": len(pairs)}
    for field in ("sensor_stamp_delta_ms", "steady_receipt_delta_ms"):
        values = [pair[field] for pair in pairs]
        result[field] = {"min": min(values), "median": statistics.median(values), "max": max(values)}
    return result


def _pose_motion_summary(pose_samples):
    """Persist aggregate motion only; raw pose coordinates stay in memory."""
    result = {}
    for topic, rows in pose_samples.items():
        ordered = sorted(rows, key=lambda row: row["header_ns"])
        if not ordered:
            continue
        path_m = sum(math.hypot(b["x"] - a["x"], b["y"] - a["y"]) for a, b in zip(ordered, ordered[1:]))
        first, last = ordered[0], ordered[-1]
        result[topic] = {
            "count": len(ordered),
            "stamp_span_s": (last["header_ns"] - first["header_ns"]) / 1e9,
            "net_displacement_m": math.hypot(last["x"] - first["x"], last["y"] - first["y"]),
            "path_length_m": path_m,
            "moving_intervals": sum(
                math.hypot(b["x"] - a["x"], b["y"] - a["y"]) > 1e-4 for a, b in zip(ordered, ordered[1:])
            ),
        }
    return result


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--out", type=Path, required=True, help="pre-created unique run folder; never overwritten"
    )
    parser.add_argument("--duration", type=float, default=15.0)
    args = parser.parse_args(argv)
    if not args.out.is_dir():
        parser.error("--out must be a pre-created run folder")
    if args.duration <= 0:
        parser.error("--duration must be positive")
    rows_path, summary_path = args.out / "samples.jsonl", args.out / "summary.json"
    if rows_path.exists() or summary_path.exists():
        parser.error("run outputs already exist; choose a new unique folder")

    import rclpy
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import Odometry
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import Imu, PointCloud2
    from std_msgs.msg import String

    class Probe(Node):
        def __init__(self):
            super().__init__(
                "imu_timebase_probe",
                parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)],
            )
            reliable = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE)
            best_effort = QoSProfile(depth=100, reliability=ReliabilityPolicy.BEST_EFFORT)
            self.clock_samples, self.samples = [], []
            self.pose_samples = defaultdict(list)
            self.last_clock = None
            self.create_subscription(Clock, "/clock", self._on_clock_msg, best_effort)
            self.create_subscription(
                Imu, TOPICS["imu"], lambda msg: self._header("imu", msg.header.stamp), reliable
            )
            self.create_subscription(
                PointCloud2,
                TOPICS["points_raw"],
                lambda msg: self._header("points_raw", msg.header.stamp),
                reliable,
            )
            self.create_subscription(
                PointCloud2,
                TOPICS["points_filtered"],
                lambda msg: self._header("points_filtered", msg.header.stamp),
                reliable,
            )
            self.create_subscription(
                Odometry, TOPICS["mola_odom_raw"], lambda msg: self._odom_pose("mola_odom_raw", msg), reliable
            )
            self.create_subscription(
                Odometry,
                TOPICS["mola_odom_guarded"],
                lambda msg: self._header("mola_odom_guarded", msg.header.stamp),
                reliable,
            )
            self.create_subscription(
                Odometry, TOPICS["state_odom"], lambda msg: self._odom_pose("state_odom", msg), reliable
            )
            self.create_subscription(
                PoseStamped,
                TOPICS["ground_truth"],
                lambda msg: self._stamped_pose("ground_truth", msg.header.stamp, msg.pose),
                reliable,
            )
            self.create_subscription(
                String, TOPICS["imu_gate"], lambda msg: self._text("imu_gate", msg.data), reliable
            )
            self.create_subscription(
                String, TOPICS["bridge_status"], lambda msg: self._text("bridge_status", msg.data), reliable
            )

        def _base(self, topic):
            mono = time.monotonic_ns()
            return {
                "topic": topic,
                "steady_ns": mono,
                "wall_utc_ns": time.time_ns(),
                "local_ros_ns": self.get_clock().now().nanoseconds,
                "latest_source_clock_ns": self.last_clock["source_clock_ns"] if self.last_clock else None,
                "latest_clock_receipt_age_ms": (
                    (mono - self.last_clock["steady_ns"]) / 1e6 if self.last_clock else None
                ),
            }

        def _on_clock_msg(self, msg):
            row = self._base("clock")
            row["source_clock_ns"] = _ns(msg.clock)
            row["local_ros_minus_source_ms"] = (row["local_ros_ns"] - row["source_clock_ns"]) / 1e6
            self.clock_samples.append(row)
            self.last_clock = row
            self.samples.append(row)

        def _header(self, name, stamp):
            row = self._base(name)
            row["header_ns"] = _ns(stamp)
            row["header_minus_local_ros_ms"] = (row["header_ns"] - row["local_ros_ns"]) / 1e6
            self.samples.append(row)
            return row

        def _record_pose(self, name, row, pose):
            q = pose.orientation
            yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            self.pose_samples[name].append(
                {
                    "header_ns": row["header_ns"],
                    "x": float(pose.position.x),
                    "y": float(pose.position.y),
                    "yaw": yaw,
                }
            )

        def _odom_pose(self, name, msg):
            row = self._header(name, msg.header.stamp)
            self._record_pose(name, row, msg.pose.pose)

        def _stamped_pose(self, name, stamp, pose):
            row = self._header(name, stamp)
            self._record_pose(name, row, pose)

        def _text(self, name, data):
            row = self._base(name)
            try:
                row["payload"] = json.loads(data)
            except json.JSONDecodeError:
                row["payload"] = data
            self.samples.append(row)

    rclpy.init()
    node = Probe()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    metadata = {
        "created_at_utc": datetime.now(timezone.utc).isoformat(),
        "duration_s": args.duration,
        "ros_domain_id": os.environ.get("ROS_DOMAIN_ID"),
        "ros_localhost_only": os.environ.get("ROS_LOCALHOST_ONLY"),
        "clock_topic": "/clock",
        "clock_publishers": [],
        "sim_bridge_source_contract": "SimBridge.run publishes /clock from stamp=self._stamp() after setting self.t; ContractSimBridge._publish_state reuses that stamp for state and IMU.",
    }
    try:
        deadline = time.monotonic() + args.duration
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.01)
        metadata["publishers"] = {}
        for topic in [
            "/clock",
            *[
                f"{NS}/{suffix}"
                for suffix in (
                    "sensors/imu/data",
                    "sensors/lidar/points",
                    "sensors/lidar/points_filtered",
                    "mola/odom_raw",
                    "mola/odom_imu_guarded",
                    "state/odom",
                    "sim/ground_truth/base_pose",
                    "state/imu_freshness",
                    "sim/bridge_status",
                )
            ],
        ]:
            metadata["publishers"][topic] = [
                {
                    "node_name": info.node_name,
                    "node_namespace": info.node_namespace,
                    "topic_type": info.topic_type,
                    "reliability": str(info.qos_profile.reliability),
                }
                for info in node.get_publishers_info_by_topic(topic)
            ]
        metadata["clock_publishers"] = metadata["publishers"]["/clock"]
        samples = node.samples
        summary = _summary(samples, node.clock_samples)
        summary["samples_by_topic"] = dict(
            (name, sum(row["topic"] == name for row in samples))
            for name in sorted({row["topic"] for row in samples})
        )
        summary["correlations"] = {
            "raw_to_filtered": _nearest_stamp_correlation(samples, "points_raw", "points_filtered"),
            "filtered_to_mola_odom": _nearest_stamp_correlation(samples, "points_filtered", "mola_odom_raw"),
            "raw_to_mola_odom": _nearest_stamp_correlation(samples, "points_raw", "mola_odom_raw"),
        }
        summary["pose_motion"] = _pose_motion_summary(node.pose_samples)
        metadata["pose_measurement_policy"] = (
            "Ground truth is evaluation-only; only aggregate motion metrics are persisted, "
            "and ground truth is never estimator input."
        )
        summary["bridge_source_time_samples"] = [
            {
                "wall_utc_ns": row["wall_utc_ns"],
                "sim_time_s": row["payload"].get("sim_time_s"),
                "achieved_rate": row["payload"].get("achieved_rate"),
                "nearest_source_clock_ns": row.get("latest_source_clock_ns"),
                "local_ros_ns": row["local_ros_ns"],
            }
            for row in samples
            if row["topic"] == "bridge_status" and isinstance(row.get("payload"), dict)
        ]
        metadata["clock_publishers_count"] = len(metadata["clock_publishers"])
        metadata["measurement_summary"] = summary
        with rows_path.open("x", encoding="utf-8") as stream:
            for row in samples:
                stream.write(json.dumps(row, separators=(",", ":")) + "\n")
        with summary_path.open("x", encoding="utf-8") as stream:
            json.dump(metadata, stream, indent=2)
        print(json.dumps(metadata, indent=2))
    finally:
        executor.remove_node(node)
        node.destroy_node()
        executor.shutdown()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
