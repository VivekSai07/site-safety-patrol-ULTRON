"""View requests through the B2 ROS stack's `nav/navigate_to_view` action (ros2_ws nav_contract_server).

    python -m ultron.pipeline inspect --navigator om_view --map MAPDIR \
        --om-view-action /ultron/live/nav/navigate_to_view ...

The same `ultron.navigation_goal/v1` contract as `ContractNavigator`, but the goal is executed by
the ROS stack's own server (pre-checks, localisation gate, settle before capture) instead of an
in-process `Nav2Adapter`. The pipeline still captures the view from its own frame stream once the
robot stands settled at the request, so keyframes stay in the pipeline's `keyframes.json`.
Goals go out only; velocity is never commanded from here.
"""
import time

from ..autonomy.navigation_contract import NavigationResult, make_goal

DEFAULT_ACTION = "/ultron/live/nav/navigate_to_view"
DEFAULT_PARAMS = {"default_timeout_s": 90.0, "goal_xy_tolerance_m": 0.25, "goal_yaw_tolerance_rad": 0.35}


class OmViewNavigator:
    """`send(goal) -> NavigationResult | None` executes one goal and waits for its result."""
    moves = True

    def __init__(self, send, params, mission_id, map_id, map_version, clock=time.time):
        self.send, self.params, self.clock = send, {**DEFAULT_PARAMS, **(params or {})}, clock
        self.mission_id, self.map_id, self.map_version = mission_id, map_id, map_version
        self.results = []

    def go_to(self, request):
        goal = make_goal(request.x, request.y, request.yaw, mission_id=self.mission_id, map_id=self.map_id,
                         map_version=self.map_version, params=self.params, now=self.clock(),
                         reason=f"INSPECT: {request.view} view of {request.object_id}, {request.reason}",
                         asset_id=request.object_id)
        result = self.send(goal)
        self.results.append(result)
        return bool(result and result.status == "REACHED" and result.capture_ready)


def ros_sender(node, action=DEFAULT_ACTION, spin=None, margin_s=10.0, server_wait_s=5.0):
    """A `send` for `OmViewNavigator` over rclpy. Needs the sourced ros2_ws (ultron_b2_interfaces)."""
    import math
    import rclpy
    from rclpy.action import ActionClient
    from ultron_b2_interfaces.action import NavigateToView
    client = ActionClient(node, NavigateToView, action)
    spin = spin or (lambda: rclpy.spin_once(node, timeout_sec=0.05))

    def failed(goal, status, reason):
        return NavigationResult(goal.goal_id, status, reason, time.time())

    def wait(future, seconds):
        deadline = time.monotonic() + seconds
        while not future.done() and time.monotonic() < deadline:
            spin()
        return future.done()

    def send(goal):
        if not client.wait_for_server(timeout_sec=server_wait_s):
            return failed(goal, "REJECTED", f"NO_SERVER: {action}")
        message = NavigateToView.Goal()
        message.schema_version, message.goal_id, message.mission_id = "ultron.navigation_goal/v1", goal.goal_id, goal.mission_id
        message.map_id, message.map_version = goal.map_id, goal.map_version
        target = message.target
        target.header.frame_id = goal.frame_id
        target.header.stamp.sec = int(goal.requested_at)
        target.header.stamp.nanosec = int((goal.requested_at % 1) * 1e9)
        target.pose.position.x, target.pose.position.y = goal.x, goal.y
        target.pose.orientation.z, target.pose.orientation.w = math.sin(goal.yaw / 2), math.cos(goal.yaw / 2)
        message.xy_tolerance_m, message.yaw_tolerance_rad = goal.xy_tolerance_m, goal.yaw_tolerance_rad
        message.timeout_s, message.reason, message.asset_id = goal.timeout_s, goal.reason, goal.asset_id or ""
        accepted = client.send_goal_async(message)
        if not wait(accepted, server_wait_s) or not accepted.result().accepted:
            return failed(goal, "REJECTED", "GOAL_NOT_ACCEPTED")
        handle = accepted.result()
        finished = handle.get_result_async()
        if not wait(finished, goal.timeout_s + margin_s):
            handle.cancel_goal_async()
            return failed(goal, "TIMEOUT", "NO_RESULT_FROM_SERVER")
        r = finished.result().result
        pose = r.last_valid_pose.pose
        last = ([pose.position.x, pose.position.y, 2 * math.atan2(pose.orientation.z, pose.orientation.w)]
                if r.has_last_valid_pose else None)
        return NavigationResult(r.goal_id or goal.goal_id, r.status, r.reason,
                                r.stamp.sec + r.stamp.nanosec * 1e-9, last, r.stop_acknowledged, r.settled)
    return send
