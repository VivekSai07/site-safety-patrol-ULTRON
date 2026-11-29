import os
import sys
import threading
import time
import types
import unittest
from unittest.mock import patch

from ultron.autonomy.navigation_contract import RESULT_SCHEMA, NavigationResult, make_goal
from ultron.pipeline.om_view import (
    DEFAULT_ACTION,
    NavigationSafetyError,
    OmViewNavigator,
    ros_sender,
    validate_sim_environment,
)
from ultron.pipeline.types import ViewRequest


def request():
    return ViewRequest("LAD-001", "front", 0, 1.0, 2.0, 3.5, "rungs not seen")


class SimEnvironmentTest(unittest.TestCase):
    def test_valid_preinitialization_settings(self):
        env = {"ROS_DOMAIN_ID": "71", "ROS_LOCALHOST_ONLY": "1"}
        self.assertIsNone(validate_sim_environment(environ=env))
        self.assertIsNone(validate_sim_environment("/ultron/sim/custom/action", env))
        self.assertEqual(DEFAULT_ACTION, "/ultron/sim/nav/navigate_to_view")

    def test_invalid_settings_are_rejected_without_ros(self):
        valid = {"ROS_DOMAIN_ID": "71", "ROS_LOCALHOST_ONLY": "1"}
        for env in (
            {},
            {"ROS_DOMAIN_ID": "0", "ROS_LOCALHOST_ONLY": "1"},
            {"ROS_DOMAIN_ID": "72", "ROS_LOCALHOST_ONLY": "1"},
            {"ROS_DOMAIN_ID": "71"},
            {"ROS_DOMAIN_ID": "71", "ROS_LOCALHOST_ONLY": "0"},
        ):
            with self.subTest(env=env), self.assertRaises(NavigationSafetyError):
                validate_sim_environment(environ=env)
        for action in (
            "/ultron/live/nav/navigate_to_view",
            "/ultron/simulated/nav",
            "/ultron/sim",
            "ultron/sim/nav",
            "/ultron/sim/../live",
            "/ultron/sim//nav",
            "/ultron/sim/{other}/nav",
            None,
        ):
            with self.subTest(action=action), self.assertRaises(NavigationSafetyError):
                validate_sim_environment(action, valid)

    def test_cli_rejects_non_simulation_before_importing_ros(self):
        from ultron.pipeline.__main__ import build_navigator

        args = types.SimpleNamespace(
            navigator="om_view", map="unused", om_view_action="/ultron/sim/nav/navigate_to_view"
        )
        with patch.dict(os.environ, {"ROS_DOMAIN_ID": "0", "ROS_LOCALHOST_ONLY": "0"}):
            with self.assertRaises(SystemExit):
                build_navigator(args, "mission")

    def test_cli_uses_saved_map_for_goal_gate(self):
        import json
        import tempfile
        from pathlib import Path
        from unittest.mock import Mock

        from ultron.pipeline.__main__ import build_navigator

        with tempfile.TemporaryDirectory() as directory:
            Path(directory, "map_meta.json").write_text(json.dumps({"map_id": "hall", "map_version": 2}))
            args = types.SimpleNamespace(
                navigator="om_view",
                map=directory,
                clearance=0.45,
                om_view_action="/ultron/sim/nav/navigate_to_view",
            )
            rclpy = types.ModuleType("rclpy")
            rclpy.ok = lambda: True
            rclpy.create_node = lambda name: Mock()
            config = types.SimpleNamespace(navigation={"target_clearance_m": 0.6})
            footprint = Mock()
            footprint.check.return_value = (True, "OK")
            env = {"ROS_DOMAIN_ID": "71", "ROS_LOCALHOST_ONLY": "1"}
            with (
                patch.dict(os.environ, env),
                patch.dict(sys.modules, {"rclpy": rclpy}),
                patch("ultron.autonomy.config.load_sim_slam_config", return_value=config),
                patch("ultron.autonomy.navigation_contract.MapFootprint", return_value=footprint),
                patch("ultron.pipeline.om_view.ros_sender"),
            ):
                navigator, is_free = build_navigator(args, "mission")
                self.assertIsInstance(navigator, OmViewNavigator)
                self.assertTrue(is_free(1.0, 2.0))
            footprint.check.assert_called_once_with(1.0, 2.0, 0.6)


class OmViewNavigatorTest(unittest.TestCase):
    def navigator(self, answer):
        sent = []
        navigator = OmViewNavigator(
            lambda goal: sent.append(goal) or answer(goal), {}, "PATROL-1", "hall", 3, clock=lambda: 100.0
        )
        return navigator, sent

    def test_goal_carries_map_object_and_view(self):
        navigator, sent = self.navigator(
            lambda goal: NavigationResult(
                goal.goal_id, "REACHED", "", 1.0, stop_acknowledged=True, capture_ready=True
            )
        )
        self.assertTrue(navigator.go_to(request()))
        goal = sent[0]
        self.assertEqual(
            (goal.map_id, goal.map_version, goal.asset_id, goal.mission_id),
            ("hall", 3, "LAD-001", "PATROL-1"),
        )
        self.assertEqual((goal.x, goal.y, goal.frame_id), (1.0, 2.0, "map"))
        self.assertAlmostEqual(goal.yaw, 3.5 - 2 * 3.141592653589793)
        self.assertIn("front view of LAD-001", goal.reason)

    def test_capture_only_once_settled_at_the_view(self):
        for status, settled in (("REACHED", False), ("FAILED", True), ("REJECTED", False)):
            navigator, _ = self.navigator(
                lambda goal: NavigationResult(goal.goal_id, status, "", 1.0, capture_ready=settled)
            )
            self.assertFalse(navigator.go_to(request()), status)
        navigator, _ = self.navigator(lambda goal: None)
        self.assertFalse(navigator.go_to(request()))
        self.assertEqual(navigator.results, [None])

    def test_requires_matching_goal_and_acknowledged_stop(self):
        for result in (
            NavigationResult("other", "REACHED", "", 1, stop_acknowledged=True, capture_ready=True),
            NavigationResult("", "REACHED", "", 1, capture_ready=True),
        ):
            navigator, _ = self.navigator(lambda goal: result)
            self.assertFalse(navigator.go_to(request()))


class Future:
    def __init__(self, value=None, done=False):
        self.value, self.ready, self.callbacks = value, done, []

    def done(self):
        return self.ready

    def result(self):
        if isinstance(self.value, Exception):
            raise self.value
        return self.value

    def add_done_callback(self, callback):
        self.callbacks.append(callback)
        if self.ready:
            callback(self)

    def resolve(self, value):
        self.value, self.ready = value, True
        for callback in self.callbacks:
            callback(self)


def pose(x=1.0, y=2.0, z=0.0, w=1.0):
    return types.SimpleNamespace(
        header=types.SimpleNamespace(frame_id="map", stamp=types.SimpleNamespace(sec=0, nanosec=0)),
        pose=types.SimpleNamespace(
            position=types.SimpleNamespace(x=x, y=y),
            orientation=types.SimpleNamespace(x=0.0, y=0.0, z=z, w=w),
        ),
    )


class Handle:
    accepted = True

    def __init__(self, result):
        self.result = result
        self.cancel_calls = 0

    def get_result_async(self):
        return self.result

    def cancel_goal_async(self):
        self.cancel_calls += 1
        return Future(done=True)


class RosSenderTest(unittest.TestCase):
    def setUp(self):
        environment = patch.dict(os.environ, {"ROS_DOMAIN_ID": "71", "ROS_LOCALHOST_ONLY": "1"})
        environment.start()
        self.addCleanup(environment.stop)
        self.goal = make_goal(
            1,
            2,
            0,
            mission_id="m",
            map_id="map-a",
            map_version=2,
            params={"default_timeout_s": 0.001, "goal_xy_tolerance_m": 0.25, "goal_yaw_tolerance_rad": 0.35},
            reason="test",
            now=100,
        )
        self.goal_message = lambda: types.SimpleNamespace(target=pose())
        self.response = Future()
        self.sent = []
        client = types.SimpleNamespace(
            wait_for_server=lambda timeout_sec: True,
            send_goal_async=lambda message: self.sent.append(message) or self.response,
        )
        rclpy = types.ModuleType("rclpy")
        action_module = types.ModuleType("rclpy.action")
        self.created = []
        action_module.ActionClient = lambda *args: self.created.append(args) or client
        interface = types.ModuleType("ultron_b2_interfaces")
        interface_action = types.ModuleType("ultron_b2_interfaces.action")
        interface_action.NavigateToView = types.SimpleNamespace(Goal=self.goal_message)
        self.modules = patch.dict(
            sys.modules,
            {
                "rclpy": rclpy,
                "rclpy.action": action_module,
                "ultron_b2_interfaces": interface,
                "ultron_b2_interfaces.action": interface_action,
            },
        )
        self.modules.start()
        self.addCleanup(self.modules.stop)
        self.node = types.SimpleNamespace(
            context=types.SimpleNamespace(get_domain_id=lambda: 71),
            resolve_topic_name=lambda name: name,
            resolve_service_name=lambda name: name,
        )
        self.sender = ros_sender(
            self.node, spin=lambda: time.sleep(0.0002), server_wait_s=0.002, margin_s=0.002
        )

    def result(self, **changes):
        fields = dict(
            schema_version=RESULT_SCHEMA,
            goal_id=self.goal.goal_id,
            status="REACHED",
            reason="",
            stamp=types.SimpleNamespace(sec=1, nanosec=0),
            has_last_valid_pose=True,
            last_valid_pose=pose(),
            stop_acknowledged=True,
            settled=True,
        )
        fields.update(changes)
        return types.SimpleNamespace(
            status=4 if fields["status"] == "REACHED" else 6, result=types.SimpleNamespace(**fields)
        )

    def submit(self, response):
        handle = Handle(Future(response, done=True))
        self.response.resolve(handle)
        return handle

    def test_valid_goal_and_result(self):
        self.submit(self.result())
        result = self.sender(self.goal)
        self.assertTrue(result.capture_ready and result.stop_acknowledged)
        self.assertEqual((self.sent[0].map_id, self.sent[0].map_version), ("map-a", 2))
        self.assertEqual(self.sent[0].target.header.frame_id, "map")

    def test_context_and_remapping_refused_before_client_creation(self):
        for node in (
            types.SimpleNamespace(
                context=types.SimpleNamespace(get_domain_id=lambda: 0),
                resolve_topic_name=lambda name: name,
                resolve_service_name=lambda name: name,
            ),
            types.SimpleNamespace(
                context=types.SimpleNamespace(get_domain_id=lambda: 72),
                resolve_topic_name=lambda name: name,
                resolve_service_name=lambda name: name,
            ),
            types.SimpleNamespace(context=object(), resolve_topic_name=lambda name: name),
            types.SimpleNamespace(
                context=types.SimpleNamespace(get_domain_id=lambda: 71),
                resolve_topic_name=lambda name: "/ultron/live/nav/navigate_to_view",
            ),
            types.SimpleNamespace(
                context=types.SimpleNamespace(get_domain_id=lambda: 71),
                resolve_topic_name=lambda name: name,
                resolve_service_name=lambda name: "/ultron/live/nav/_action/send_goal",
            ),
        ):
            with self.subTest(node=node):
                before = len(self.created)
                with self.assertRaises(NavigationSafetyError):
                    ros_sender(node)
                self.assertEqual(len(self.created), before)
        with patch.dict(os.environ, {"ROS_DOMAIN_ID": "0"}):
            before = len(self.created)
            with self.assertRaises(NavigationSafetyError):
                ros_sender(self.node)
            self.assertEqual(len(self.created), before)
        before = len(self.created)
        with self.assertRaises(NavigationSafetyError):
            ros_sender(self.node, "/ultron/live/nav/navigate_to_view")
        self.assertEqual(len(self.created), before)

    def test_changed_environment_or_context_blocks_dispatch(self):
        with patch.dict(os.environ, {"ROS_LOCALHOST_ONLY": "0"}):
            with self.assertRaises(NavigationSafetyError):
                self.sender(self.goal)
        self.node.context = types.SimpleNamespace(get_domain_id=lambda: 0)
        with self.assertRaises(NavigationSafetyError):
            self.sender(self.goal)
        self.assertEqual(self.sent, [])

    def test_invalid_map_and_tolerance_never_dispatch(self):
        self.goal.map_id = ""
        self.assertEqual(self.sender(self.goal).status, "REJECTED")
        self.goal.map_id = "map-a"
        self.goal.xy_tolerance_m = float("nan")
        self.assertEqual(self.sender(self.goal).status, "REJECTED")
        self.assertEqual(self.sent, [])

    def test_late_acceptance_is_cancelled_and_session_latched(self):
        with self.assertRaises(NavigationSafetyError):
            self.sender(self.goal)
        handle = Handle(Future())
        self.response.resolve(handle)
        self.assertEqual(handle.cancel_calls, 1)
        with self.assertRaises(NavigationSafetyError):
            self.sender(self.goal)
        self.assertEqual(len(self.sent), 1)

    def test_result_timeout_cancels_and_latches(self):
        handle = Handle(Future())
        self.response.resolve(handle)
        with self.assertRaises(NavigationSafetyError):
            self.sender(self.goal)
        self.assertEqual(handle.cancel_calls, 1)
        with self.assertRaises(NavigationSafetyError):
            self.sender(self.goal)

    def test_invalid_or_unstopped_result_latches(self):
        cases = [
            {"goal_id": "other"},
            {"schema_version": "other"},
            {"stop_acknowledged": False},
            {"settled": False},
            {"has_last_valid_pose": False},
            {"last_valid_pose": pose(x=9)},
            {"last_valid_pose": pose(x=float("nan"))},
            {"last_valid_pose": pose(z=0, w=0)},
            {"status": "FAILED", "stop_acknowledged": False, "settled": False},
            {"status": "FAILED", "reason": "Nav2 did not confirm cancel within 2 s", "settled": False},
            {"status": "CANCELLED", "settled": False},
            {"status": "TIMEOUT", "settled": False},
            {"status": "REJECTED", "reason": "GOAL_ALREADY_ACTIVE", "settled": False},
        ]
        for fields in cases:
            with self.subTest(fields=fields):
                self.setUp_sender_for_case()
                handle = self.submit(self.result(**fields))
                with self.assertRaises(NavigationSafetyError):
                    self.sender(self.goal)
                self.assertEqual(handle.cancel_calls, 1)
                with self.assertRaises(NavigationSafetyError):
                    self.sender(self.goal)

    def test_precheck_rejection_does_not_claim_capture(self):
        self.submit(
            self.result(
                status="REJECTED",
                reason="MAP_MISMATCH",
                settled=False,
                stop_acknowledged=False,
                has_last_valid_pose=False,
            )
        )
        result = self.sender(self.goal)
        self.assertEqual(result.status, "REJECTED")
        self.assertFalse(result.capture_ready)

    def test_spin_failure_cancels_active_request(self):
        handle = Handle(Future())
        self.response.resolve(handle)

        def broken_spin():
            raise RuntimeError("executor failed")

        self.sender = ros_sender(self.node, spin=broken_spin, server_wait_s=0.002, margin_s=0.002)
        with self.assertRaisesRegex(RuntimeError, "executor failed"):
            self.sender(self.goal)
        self.assertEqual(handle.cancel_calls, 1)
        with self.assertRaises(NavigationSafetyError):
            self.sender(self.goal)

    def test_failed_cancel_stays_latched(self):
        handle = Handle(Future())

        def broken_cancel():
            raise RuntimeError("cancel unavailable")

        handle.cancel_goal_async = broken_cancel
        self.response.resolve(handle)
        with self.assertRaises(NavigationSafetyError):
            self.sender(self.goal)
        with self.assertRaises(NavigationSafetyError):
            self.sender(self.goal)
        self.assertEqual(len(self.sent), 1)

    def test_concurrent_send_is_rejected(self):
        entered, release = threading.Event(), threading.Event()

        def spin():
            entered.set()
            release.wait(0.1)

        self.sender = ros_sender(self.node, spin=spin, server_wait_s=0.01, margin_s=0.001)

        def first_send():
            try:
                self.sender(self.goal)
            except NavigationSafetyError:
                pass

        thread = threading.Thread(target=first_send)
        thread.start()
        try:
            self.assertTrue(entered.wait(0.1))
            with self.assertRaises(NavigationSafetyError):
                self.sender(self.goal)
        finally:
            release.set()
            thread.join(1)
        self.assertFalse(thread.is_alive())
        self.assertEqual(len(self.sent), 1)

    def setUp_sender_for_case(self):
        self.response = Future()
        # The fake client's closure refers to self.response.
        self.sender = ros_sender(
            self.node, spin=lambda: time.sleep(0.0002), server_wait_s=0.002, margin_s=0.002
        )

    def test_action_future_exception_cancels_and_latches(self):
        handle = Handle(Future(RuntimeError("transport failure"), done=True))
        self.response.resolve(handle)
        with self.assertRaises(RuntimeError):
            self.sender(self.goal)
        self.assertEqual(handle.cancel_calls, 1)
        with self.assertRaises(NavigationSafetyError):
            self.sender(self.goal)


@unittest.skipUnless(
    os.environ.get("ULTRON_OM_VIEW_GRAPH_TEST") == "1", "isolated ROS graph test not enabled"
)
class OmViewGraphTest(unittest.TestCase):
    def test_simulation_stub_action_round_trip(self):
        self.assertEqual(os.environ.get("ROS_DOMAIN_ID"), "71")
        self.assertEqual(os.environ.get("ROS_LOCALHOST_ONLY"), "1")
        import rclpy
        from rclpy.action import ActionServer
        from rclpy.executors import SingleThreadedExecutor
        from ultron_b2_interfaces.action import NavigateToView

        rclpy.init()
        server_node = rclpy.create_node("sim_view_stub")
        client_node = rclpy.create_node("sim_view_client")
        received = []

        def execute(handle):
            goal = handle.request
            received.append(goal)
            result = NavigateToView.Result()
            result.schema_version = RESULT_SCHEMA
            result.goal_id, result.status = goal.goal_id, "REACHED"
            result.has_last_valid_pose, result.last_valid_pose = True, goal.target
            result.stop_acknowledged, result.settled = True, True
            handle.succeed()
            return result

        server = ActionServer(server_node, NavigateToView, DEFAULT_ACTION, execute)
        executor = SingleThreadedExecutor()
        executor.add_node(server_node)
        thread = threading.Thread(target=executor.spin)
        thread.start()
        try:
            navigator = OmViewNavigator(
                ros_sender(client_node, server_wait_s=5, margin_s=1), {}, "mission", "simmap", 1
            )
            self.assertTrue(navigator.go_to(request()))
            self.assertEqual((received[0].map_id, received[0].asset_id), ("simmap", "LAD-001"))
        finally:
            executor.shutdown(timeout_sec=2)
            thread.join(timeout=2)
            server.destroy()
            server_node.destroy_node()
            client_node.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    unittest.main()
