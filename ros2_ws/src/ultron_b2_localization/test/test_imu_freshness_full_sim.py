"""Opt-in end-to-end IMU-gate failure/recovery test in an isolated full sim graph."""

import json
import os
import signal
import subprocess
import time
from datetime import datetime, timezone
from pathlib import Path

import pytest

WORKSPACE = Path(__file__).resolve().parents[3]
SIM_MAP = os.environ.get("ULTRON_IMU_GATE_SIM_MAP", "")
pytestmark = pytest.mark.skipif(
    os.environ.get("ULTRON_IMU_GATE_FULL_SIM") != "1" or not SIM_MAP,
    reason="set ULTRON_IMU_GATE_FULL_SIM=1 and ULTRON_IMU_GATE_SIM_MAP to run the full sim test",
)


def test_full_sim_imu_fault_closes_localization_and_motion_until_explicit_rearm():
    assert os.environ.get("ROS_DOMAIN_ID") == "71"
    assert os.environ.get("ROS_LOCALHOST_ONLY") == "1"
    map_path = Path(SIM_MAP).resolve()
    assert map_path.is_file(), f"ULTRON_IMU_GATE_SIM_MAP does not exist: {map_path}"

    import rclpy
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import Imu, LaserScan
    from std_msgs.msg import String
    from std_srvs.srv import Trigger
    from ultron_b2_interfaces.msg import LocalizationState, MotionGateStatus, OperatorEnable

    runs = WORKSPACE / "runs"
    runs.mkdir(parents=True, exist_ok=True)
    run_dir = runs / ("imu_gate_full_sim_" + datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ"))
    suffix = 1
    while run_dir.exists():
        run_dir = runs / (
            "imu_gate_full_sim_" + datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ") + f"_{suffix}"
        )
        suffix += 1
    run_dir.mkdir()
    log = (run_dir / "sim_stack.log").open("w", encoding="utf-8")
    stack = None
    node = None
    context_started = False
    gate_history, localization_history, motion_history = [], [], []
    summary = {
        "mode": "sim",
        "map": str(map_path),
        "hardware_enable": False,
        "injected_fault": "angular_velocity_covariance[0] = -1 on sensors/imu/data",
        "gate_transitions": [],
        "localization_transitions": [],
        "motion_gate_transitions": [],
        "counts": {"imu": 0, "raw_odom": 0, "guarded_odom": 0, "state_odom": 0, "scan": 0},
    }

    def diagnostic():
        return f"run_dir={run_dir}; summary={json.dumps(summary, sort_keys=True)}"

    def require(condition, message):
        if not condition:
            raise AssertionError(f"{message}; {diagnostic()}")

    try:
        stack = subprocess.Popen(
            [
                "ros2",
                "launch",
                "ultron_b2_bringup",
                "sim.launch.py",
                "mode:=mission",
                "odom_source:=mola",
                f"map:={map_path}",
                "initial_pose:=0,0,0",
                "imu_mode:=imu_lio",
                "imu_extrinsic:=0,-0.02341,0.04927,0,0,0",
                "imu_calibration_id:=sim:ultron_b2_description/calibration/sim.yaml",
                "imu_timebase_verified:=true",
            ],
            cwd=WORKSPACE,
            env=os.environ.copy(),
            stdout=log,
            stderr=subprocess.STDOUT,
        )

        rclpy.init()
        context_started = True
        node = Node(
            "imu_gate_full_sim_test",
            namespace="/ultron/sim",
            parameter_overrides=[Parameter("use_sim_time", Parameter.Type.BOOL, True)],
        )
        reliable = QoSProfile(depth=20, reliability=ReliabilityPolicy.RELIABLE)
        latched = QoSProfile(
            depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL
        )
        best_effort = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        latest_imu_stamp = [0]
        counters = summary["counts"]

        def sim_now():
            return node.get_clock().now().nanoseconds * 1e-9

        def _on_imu(msg):
            counters["imu"] += 1
            latest_imu_stamp[0] = max(
                latest_imu_stamp[0], msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
            )

        def _on_gate(msg):
            data = json.loads(msg.data)
            row = {
                key: data.get(key)
                for key in ("state", "reason", "armed", "ready_to_arm", "ready_samples", "required_samples")
            }
            row["sim_time_s"] = sim_now()
            signature = tuple(
                row.get(key) for key in ("state", "reason", "armed", "ready_to_arm", "ready_samples")
            )
            if not gate_history or signature != gate_history[-1]["signature"]:
                gate_history.append({**row, "signature": signature})

        def _on_localization(msg):
            row = {"state": msg.state, "reason": msg.reason, "age_s": msg.age_s, "sim_time_s": sim_now()}
            signature = (row["state"], row["reason"])
            if not localization_history or signature != localization_history[-1]["signature"]:
                localization_history.append({**row, "signature": signature})

        def _on_motion(msg):
            row = {
                "open": bool(msg.open),
                "reason": msg.inhibited_reason,
                "source": msg.active_source,
                "localization_state": msg.localization_state,
                "cmd_out_x": float(msg.cmd_out.linear.x),
                "cmd_in_x": float(msg.cmd_in.linear.x),
                "command_age_s": float(msg.command_age_s),
                "operator_enable_age_s": float(msg.operator_enable_age_s),
                "sim_time_s": sim_now(),
            }
            signature = (row["open"], row["reason"], row["source"], row["localization_state"])
            if not motion_history or signature != motion_history[-1]["signature"]:
                motion_history.append({**row, "signature": signature})

        node.create_subscription(Imu, "sensors/imu/data", _on_imu, best_effort)
        node.create_subscription(String, "state/imu_freshness", _on_gate, latched)
        node.create_subscription(LocalizationState, "state/localization", _on_localization, reliable)
        node.create_subscription(MotionGateStatus, "safety/motion_gate", _on_motion, reliable)
        node.create_subscription(
            Odometry,
            "mola/odom_raw",
            lambda _msg: counters.__setitem__("raw_odom", counters["raw_odom"] + 1),
            reliable,
        )
        node.create_subscription(
            Odometry,
            "mola/odom_imu_guarded",
            lambda _msg: counters.__setitem__("guarded_odom", counters["guarded_odom"] + 1),
            reliable,
        )
        node.create_subscription(
            Odometry,
            "state/odom",
            lambda _msg: counters.__setitem__("state_odom", counters["state_odom"] + 1),
            reliable,
        )
        node.create_subscription(
            LaserScan,
            "sensors/scan",
            lambda _msg: counters.__setitem__("scan", counters["scan"] + 1),
            reliable,
        )
        imu_pub = node.create_publisher(Imu, "sensors/imu/data", best_effort)
        operator_pub = node.create_publisher(OperatorEnable, "ops/operator_enable", reliable)
        autonomy_pub = node.create_publisher(Twist, "control/in/autonomy", reliable)
        arm_client = node.create_client(Trigger, "imu_gate/arm")
        operator = OperatorEnable(
            schema_version=OperatorEnable.SCHEMA_VERSION, enabled=True, operator_id="sim-imu-gate-test"
        )
        zero_command = Twist()
        next_heartbeat = [0.0]

        def heartbeat():
            now = time.monotonic()
            if now >= next_heartbeat[0]:
                operator_pub.publish(operator)
                autonomy_pub.publish(zero_command)
                next_heartbeat[0] = now + 0.05

        def spin_for(duration_s):
            end = time.monotonic() + duration_s
            while time.monotonic() < end and stack.poll() is None:
                heartbeat()
                rclpy.spin_once(node, timeout_sec=0.01)

        def wait_for(predicate, timeout_s):
            end = time.monotonic() + timeout_s
            while time.monotonic() < end and stack.poll() is None:
                heartbeat()
                if predicate():
                    return True
                rclpy.spin_once(node, timeout_sec=0.05)
            return bool(predicate())

        latest_gate = lambda: gate_history[-1] if gate_history else {}
        latest_loc = lambda: localization_history[-1] if localization_history else {}
        latest_motion = lambda: motion_history[-1] if motion_history else {}

        baseline_ok = wait_for(
            lambda: latest_gate().get("state") == "ARMED"
            and latest_loc().get("state") == "VALID"
            and counters["guarded_odom"] >= 5
            and counters["state_odom"] >= 5
            and counters["scan"] >= 5
            and sim_now() > 0,
            40.0,
        )
        require(baseline_ok, "full sim did not establish ARMED guarded odometry and VALID localization")
        summary["baseline"] = {
            "gate": dict(latest_gate()),
            "localization": dict(latest_loc()),
            "counts": dict(counters),
            "sim_time_s": sim_now(),
        }

        spin_for(0.8)
        baseline_motion_opened = any(
            row.get("open") is True
            and row.get("source") == "autonomy"
            and row.get("localization_state") == "VALID"
            and row.get("cmd_out_x") == 0.0
            for row in motion_history
        )
        require(
            baseline_motion_opened, "autonomy gate never opened on valid localization with the zero command"
        )
        summary["baseline_motion_gate"] = next(
            dict(row) for row in reversed(motion_history) if row.get("open") is True
        )

        before_fault_scans = counters["scan"]  # noqa: F841
        injected_stamp = latest_imu_stamp[0] + 1
        invalid = Imu()
        invalid.header.frame_id = "imu_link"
        invalid.header.stamp.sec, invalid.header.stamp.nanosec = divmod(injected_stamp, 1_000_000_000)
        invalid.angular_velocity_covariance[0] = -1.0
        imu_pub.publish(invalid)
        summary["fault_injected_sim_time_s"] = sim_now()
        fault_observed = wait_for(
            lambda: any(
                row.get("state") == "INHIBITED" and row.get("reason") == "IMU_INVALID" for row in gate_history
            ),
            3.0,
        )
        require(fault_observed, "injected unavailable gyro covariance did not inhibit the gate")
        summary["gate_after_fault"] = dict(latest_gate())
        spin_for(0.25)
        raw_at_fault_settle = counters["raw_odom"]
        guarded_at_fault_settle = counters["guarded_odom"]
        scan_at_fault_settle = counters["scan"]
        raw_continued = wait_for(lambda: counters["raw_odom"] >= raw_at_fault_settle + 5, 2.0)
        require(
            raw_continued, "MOLA raw odometry did not continue after fault; forwarding silence is unproven"
        )
        spin_for(0.3)
        require(
            counters["guarded_odom"] == guarded_at_fault_settle, "guarded odometry continued after IMU fault"
        )
        summary["fault_window_counts"] = dict(counters)

        stale_seen = wait_for(lambda: latest_loc().get("state") == "STALE", 5.0)
        require(stale_seen, "localization did not become STALE after guarded odometry stopped")
        require(
            counters["scan"] >= scan_at_fault_settle + 5,
            "scan stream did not continue during localization loss; stale cause is ambiguous",
        )
        summary["localization_stale"] = dict(latest_loc())

        spin_for(0.8)
        inhibited_motion = (
            latest_motion().get("open") is False
            and latest_motion().get("source") == "autonomy"
            and latest_motion().get("localization_state") == "STALE"
            and str(latest_motion().get("reason", "")).startswith("LOCALIZATION:")
            and latest_motion().get("cmd_out_x") == 0.0
        )
        require(inhibited_motion, "final motion gate did not inhibit autonomous input on STALE localization")
        summary["motion_gate_stale"] = dict(latest_motion())

        ready = wait_for(
            lambda: latest_gate().get("state") == "INHIBITED"
            and latest_gate().get("ready_to_arm") is True
            and latest_gate().get("armed") is False,
            3.0,
        )
        require(ready, "valid IMU samples did not make the inhibited gate ready for explicit re-arm")
        guarded_before_arm = counters["guarded_odom"]
        spin_for(0.5)
        require(
            latest_gate().get("state") == "INHIBITED" and counters["guarded_odom"] == guarded_before_arm,
            "gate recovered forwarding without explicit re-arm",
        )
        summary["before_explicit_arm"] = {
            "gate": dict(latest_gate()),
            "localization": dict(latest_loc()),
            "counts": dict(counters),
        }

        require(arm_client.wait_for_service(timeout_sec=3.0), "imu_gate/arm service unavailable")
        future = arm_client.call_async(Trigger.Request())
        arm_deadline = time.monotonic() + 3.0
        while not future.done() and time.monotonic() < arm_deadline and stack.poll() is None:
            heartbeat()
            rclpy.spin_once(node, timeout_sec=0.05)
        require(
            future.done() and future.result().success,
            "explicit IMU-gate re-arm did not succeed with fresh valid samples",
        )
        summary["arm_response"] = {"success": True, "message": future.result().message}
        resumed = wait_for(
            lambda: latest_gate().get("state") == "ARMED"
            and counters["guarded_odom"] > guarded_before_arm
            and counters["state_odom"] >= summary["before_explicit_arm"]["counts"]["state_odom"] + 1,
            8.0,
        )
        require(resumed, "guarded/state odometry did not resume after explicit re-arm")
        localization_recovered = wait_for(lambda: latest_loc().get("state") == "VALID", 12.0)
        require(localization_recovered, "localization did not recover after explicit re-arm")
        spin_for(0.8)
        motion_state_recovered = wait_for(lambda: latest_motion().get("localization_state") == "VALID", 2.0)
        require(
            motion_state_recovered,
            "final motion gate did not observe localization recovery after explicit re-arm",
        )
        require(
            all(row.get("cmd_out_x") == 0.0 for row in motion_history),
            "final motion gate emitted nonzero output during the zero-command test",
        )
        summary["recovered"] = {
            "gate": dict(latest_gate()),
            "localization": dict(latest_loc()),
            "motion_gate": dict(latest_motion()),
            "counts": dict(counters),
        }
    finally:
        if node is not None:
            try:
                operator_pub.publish(
                    OperatorEnable(
                        schema_version=OperatorEnable.SCHEMA_VERSION,
                        enabled=False,
                        operator_id="sim-imu-gate-test",
                    )
                )
                autonomy_pub.publish(Twist())
            except Exception:
                pass
            node.destroy_node()
        if context_started:
            rclpy.try_shutdown()
        if stack is not None and stack.poll() is None:
            stack.send_signal(signal.SIGINT)
            try:
                stack.wait(timeout=20.0)
            except subprocess.TimeoutExpired:
                stack.terminate()
                try:
                    stack.wait(timeout=5.0)
                except subprocess.TimeoutExpired:
                    stack.kill()
                    stack.wait(timeout=5.0)
        summary["launch_exit_code"] = stack.returncode if stack is not None else None
        summary["gate_transitions"] = [
            {k: v for k, v in row.items() if k != "signature"} for row in gate_history
        ]
        summary["localization_transitions"] = [
            {k: v for k, v in row.items() if k != "signature"} for row in localization_history
        ]
        summary["motion_gate_transitions"] = [
            {k: v for k, v in row.items() if k != "signature"} for row in motion_history
        ]
        log.close()
        (run_dir / "integration_summary.json").write_text(
            json.dumps(summary, indent=2, sort_keys=True) + "\n", encoding="utf-8"
        )
