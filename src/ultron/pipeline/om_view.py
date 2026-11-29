"""View requests through the B2 ROS stack's `nav/navigate_to_view` action (ros2_ws nav_contract_server).

    python -m ultron.pipeline inspect --navigator om_view --map MAPDIR \
        --om-view-action /ultron/sim/nav/navigate_to_view ...

The same `ultron.navigation_goal/v1` contract as `ContractNavigator`, but the goal is executed by
the ROS stack's own server (pre-checks, localisation gate, settle before capture) instead of an
in-process `Nav2Adapter`. Inspection reads its own frame stream after navigation; it does not call
CaptureViews or guarantee that the frame was acquired after settling. Keyframes remain in the
pipeline's `keyframes.json`.
Goals go out only; velocity is never commanded from here.
"""

import math
import os
import re
import threading
import time

from ..autonomy.navigation_contract import RESULT_SCHEMA, NavigationResult, make_goal

DEFAULT_ACTION = "/ultron/sim/nav/navigate_to_view"
DEFAULT_PARAMS = {"default_timeout_s": 90.0, "goal_xy_tolerance_m": 0.25, "goal_yaw_tolerance_rad": 0.35}


class NavigationSafetyError(RuntimeError):
    """Navigation state is uncertain; abort the session and require operator intervention."""


def validate_sim_environment(action=DEFAULT_ACTION, environ=None):
    """Reject non-simulation settings before ROS initialization or DDS participant creation."""
    env = os.environ if environ is None else environ
    if env.get("ROS_DOMAIN_ID") != "71" or env.get("ROS_LOCALHOST_ONLY") != "1":
        raise NavigationSafetyError("simulation requires ROS_DOMAIN_ID=71 and ROS_LOCALHOST_ONLY=1")
    if not isinstance(action, str) or not re.fullmatch(r"/ultron/sim(?:/[A-Za-z_][A-Za-z0-9_]*)+", action):
        raise NavigationSafetyError("action must be an absolute name under /ultron/sim/")


class OmViewNavigator:
    """`send(goal) -> NavigationResult | None` executes one goal and waits for its result."""

    moves = True

    def __init__(self, send, params, mission_id, map_id, map_version, clock=time.time):
        self.send, self.params, self.clock = send, {**DEFAULT_PARAMS, **(params or {})}, clock
        self.mission_id, self.map_id, self.map_version = mission_id, map_id, map_version
        self.results = []

    def go_to(self, request):
        goal = make_goal(
            request.x,
            request.y,
            request.yaw,
            mission_id=self.mission_id,
            map_id=self.map_id,
            map_version=self.map_version,
            params=self.params,
            now=self.clock(),
            reason=f"INSPECT: {request.view} view of {request.object_id}, {request.reason}",
            asset_id=request.object_id,
        )
        result = self.send(goal)
        self.results.append(result)
        return bool(
            result
            and result.goal_id == goal.goal_id
            and result.status == "REACHED"
            and result.stop_acknowledged
            and result.capture_ready
        )


def ros_sender(node, action=DEFAULT_ACTION, spin=None, margin_s=10.0, server_wait_s=5.0):
    """A `send` for `OmViewNavigator` over rclpy. Needs the sourced ros2_ws (ultron_b2_interfaces)."""

    def check_isolation():
        validate_sim_environment(action)
        try:
            domain = node.context.get_domain_id()
            topics = [action, *(f"{action}/_action/{suffix}" for suffix in ("feedback", "status"))]
            services = [f"{action}/_action/{suffix}" for suffix in ("send_goal", "get_result", "cancel_goal")]
            names_unchanged = all(node.resolve_topic_name(name) == name for name in topics) and all(
                node.resolve_service_name(name) == name for name in services
            )
        except Exception as exc:
            raise NavigationSafetyError("cannot verify ROS context domain and resolved action name") from exc
        if domain != 71:
            raise NavigationSafetyError("ROS context is not in simulation domain 71")
        if not names_unchanged:
            raise NavigationSafetyError("remapped action names are not permitted")

    check_isolation()
    import rclpy
    from rclpy.action import ActionClient
    from ultron_b2_interfaces.action import NavigateToView

    client = ActionClient(node, NavigateToView, action)
    spin = spin or (lambda: rclpy.spin_once(node, timeout_sec=0.05))
    if not all(math.isfinite(v) and v > 0 for v in (server_wait_s, margin_s)):
        raise ValueError("server_wait_s and margin_s must be finite and positive")
    send_lock = threading.Lock()
    unsafe = threading.Event()

    def failed(goal, status, reason):
        return NavigationResult(goal.goal_id, status, reason, time.time())

    def wait(future, seconds):
        deadline = time.monotonic() + seconds
        while not future.done() and time.monotonic() < deadline:
            spin()
        return future.done()

    def execute(goal):
        check_isolation()
        if (
            not goal.map_id
            or not goal.mission_id
            or goal.frame_id != "map"
            or not all(
                math.isfinite(v)
                for v in (
                    goal.x,
                    goal.y,
                    goal.yaw,
                    goal.requested_at,
                    goal.timeout_s,
                    goal.xy_tolerance_m,
                    goal.yaw_tolerance_rad,
                )
            )
            or min(goal.timeout_s, goal.xy_tolerance_m, goal.yaw_tolerance_rad) <= 0
        ):
            return failed(goal, "REJECTED", "INVALID_GOAL")
        if not client.wait_for_server(timeout_sec=server_wait_s):
            return failed(goal, "REJECTED", f"NO_SERVER: {action}")
        message = NavigateToView.Goal()
        message.schema_version, message.goal_id, message.mission_id = (
            "ultron.navigation_goal/v1",
            goal.goal_id,
            goal.mission_id,
        )
        message.map_id, message.map_version = goal.map_id, goal.map_version
        target = message.target
        target.header.frame_id = goal.frame_id
        target.header.stamp.sec = int(goal.requested_at)
        target.header.stamp.nanosec = int((goal.requested_at % 1) * 1e9)
        target.pose.position.x, target.pose.position.y = goal.x, goal.y
        target.pose.orientation.z, target.pose.orientation.w = math.sin(goal.yaw / 2), math.cos(goal.yaw / 2)
        message.xy_tolerance_m, message.yaw_tolerance_rad = goal.xy_tolerance_m, goal.yaw_tolerance_rad
        message.timeout_s, message.reason, message.asset_id = goal.timeout_s, goal.reason, goal.asset_id or ""
        abandoned = threading.Event()
        cancel_lock = threading.Lock()
        cancelled = False

        def cancel_if_abandoned(future):
            nonlocal cancelled
            if not abandoned.is_set():
                return
            with cancel_lock:
                if cancelled:
                    return
                try:
                    handle = future.result()
                    if handle and handle.accepted:
                        handle.cancel_goal_async()
                    cancelled = True
                except Exception:
                    pass  # The latched error remains: cancellation is not confirmed.

        accepted = None
        finished = None
        dispatched = False
        try:
            dispatched = True
            accepted = client.send_goal_async(message)
            accepted.add_done_callback(cancel_if_abandoned)
            if not wait(accepted, server_wait_s):
                raise NavigationSafetyError("goal response timed out; a late acceptance may still move")
            handle = accepted.result()
            if not handle.accepted:
                return failed(goal, "REJECTED", "GOAL_NOT_ACCEPTED")
            finished = handle.get_result_async()
            if not wait(finished, goal.timeout_s + margin_s):
                raise NavigationSafetyError("navigation result timed out; stop is unconfirmed")
            response = finished.result()
            r = response.result
            if (
                r.schema_version != RESULT_SCHEMA
                or r.goal_id != goal.goal_id
                or r.status not in {"REACHED", "REJECTED", "FAILED", "CANCELLED", "TIMEOUT"}
                or response.status
                not in ({4} if r.status == "REACHED" else {5, 6} if r.status == "CANCELLED" else {6})
            ):
                raise NavigationSafetyError("invalid or mismatched navigation result")
            if r.status == "REJECTED" and "GOAL_ALREADY_ACTIVE" in r.reason:
                raise NavigationSafetyError("navigation server reports another active goal")
            if r.status != "REJECTED" and not r.stop_acknowledged:
                raise NavigationSafetyError("navigation stop was not acknowledged")
            if r.status in {"CANCELLED", "TIMEOUT"} or "did not confirm cancel" in r.reason:
                raise NavigationSafetyError(f"navigation interrupted: {r.reason}")
            last = None
            if r.has_last_valid_pose:
                pose = r.last_valid_pose.pose
                q = pose.orientation
                if (
                    not all(math.isfinite(v) for v in (q.x, q.y, q.z, q.w))
                    or abs(q.x) > 1e-3
                    or abs(q.y) > 1e-3
                    or abs(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w - 1) > 1e-3
                ):
                    raise NavigationSafetyError("invalid pose orientation")
                last = [pose.position.x, pose.position.y, 2 * math.atan2(q.z, q.w)]
                if r.last_valid_pose.header.frame_id != "map" or not all(math.isfinite(v) for v in last):
                    raise NavigationSafetyError("invalid last valid pose")
            if r.status == "REACHED":
                if (
                    not r.settled
                    or last is None
                    or math.hypot(last[0] - goal.x, last[1] - goal.y) > goal.xy_tolerance_m
                    or abs(math.atan2(math.sin(last[2] - goal.yaw), math.cos(last[2] - goal.yaw)))
                    > goal.yaw_tolerance_rad
                ):
                    raise NavigationSafetyError("reached result does not establish capture readiness")
            elif r.settled:
                raise NavigationSafetyError("non-reached result claims capture readiness")
            return NavigationResult(
                r.goal_id,
                r.status,
                r.reason,
                r.stamp.sec + r.stamp.nanosec * 1e-9,
                last,
                r.stop_acknowledged,
                r.settled,
            )
        except BaseException:
            if dispatched:
                unsafe.set()
                abandoned.set()
                if accepted is not None:
                    try:
                        if wait(accepted, margin_s):
                            cancel_if_abandoned(accepted)
                            handle = accepted.result()
                            if handle and handle.accepted:
                                wait(
                                    finished if finished is not None else handle.get_result_async(), margin_s
                                )
                    except BaseException:
                        pass
            raise

    def send(goal):
        if not send_lock.acquire(blocking=False):
            raise NavigationSafetyError("another request is active on this navigation session")
        try:
            if unsafe.is_set():
                raise NavigationSafetyError(
                    "navigation session latched unsafe; operator intervention required"
                )
            return execute(goal)
        finally:
            send_lock.release()

    return send
