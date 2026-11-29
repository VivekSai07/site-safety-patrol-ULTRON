#!/usr/bin/env python3
"""B2 motion bridge: Nav2's /cmd_vel (geometry_msgs/Twist) to the B2's SportClient Move / StopMove.

THE FIRST REAL COMMAND PATH TO THE ROBOT. Run it only under docs/FIRST_MOTION.md: robot lifted or in a clear
area, remote controller in hand, E-stop reachable. Whether the B2 gives its remote priority over SportClient
Move is NOT verified; this bridge stands down on its own when it sees the remote used, which is a separate,
software-only guarantee.

Fails closed (decision logic: src/ultron/motion_bridge.py, tested in tests/test_b2_motion_bridge.py):
  - starts DISABLED; nothing is sent until controller state arrived within 0.5 s AND the operator enables
    (std_msgs/Bool true on /ultron/motion/enable, or --enable for a supervised first test)
  - controller state older than 0.2 s while driving: one StopMove, NO_CONTROLLER
  - /cmd_vel older than 0.3 s: one StopMove, then silence until a fresh one
  - remote used (stick beyond the deadband or any key): one StopMove if moving, then NOTHING (zeros would fight
    the operator), latched TAKEN_OVER; the dashboard's exploration is paused by "operator", its running goal
    cancelled, and Nav2's navigate_to_pose goals cancelled. Re-enable: a new enable after 2 s of an idle remote.
  - commands clamped to motion.py's limits (0.5 m/s, 0.8 rad/s or lower), NaN / inf dropped
  - StopMove on shutdown (SIGINT, SIGTERM) if it had been moving
  - localization (unless --no-localization-gate): an enable needs a VALID state on /ultron/localization_state
    (published by scripts/dashboard_bridge.py, ultron.dashboard.goal_guard) at most 1 s old; leaving VALID or
    a silent state while enabled: one StopMove, DISABLED. Re-enable by hand once it is VALID again.
Publishes /ultron/motion/state (std_msgs/String, latched): NO_CONTROLLER, DISABLED, ENABLED, TAKEN_OVER.

SDK (unitree_sdk2_python, read from source, master as of 2026-11-28):
  - unitree_sdk2py/b2/sport/sport_client.py: SportClient().SetTimeout(t); .Init(); .Move(vx, vy, vyaw) is a
    no-reply call (ROBOT_SPORT_API_ID_MOVE 1008); .StopMove() waits for the reply (1003). Wrapped by
    ultron.motion.connect_b2 / B2SdkTransport, which also refuses state older than 0.25 s.
  - unitree_sdk2py/core/channel.py: ChannelFactoryInitialize(domain_id, network_interface).
  - The remote: example/wireless_controller/wireless_controller.py reads it from LowState_.wireless_remote
    (unitree_sdk2py/idl/unitree_go/msg/dds_/_LowState_.py, 40 bytes) on "rt/lf/lowstate" (the B2 low-level
    example example/b2/low_level/b2_stand_example.py subscribes "rt/lowstate"). The IDL
    unitree_go/msg/dds_/_WirelessController_.py (lx, ly, rx, ry, keys) exists, but no SDK source names a topic
    for it on the B2; "rt/wirelesscontroller" is subscribed as well, in case the robot publishes it.

  python3 scripts/b2_motion_bridge.py --iface eth0 [--domain 0] [--dashboard http://127.0.0.1:8000] [--enable]
"""
import argparse
import json
import math
from pathlib import Path
import signal
import sys
import threading
import time
import urllib.error
import urllib.request

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src'))

from ultron.motion_bridge import (DISABLED, ENABLED, NO_CONTROLLER, TAKEN_OVER, MotionBridgeLogic,  # noqa: E402
                                  Settings, parse_wireless_remote)


def http_post(url, body, timeout=2.0):
    request = urllib.request.Request(url, json.dumps(body).encode(), {'Content-Type': 'application/json'})
    with urllib.request.urlopen(request, timeout=timeout) as response:
        return response.status


def http_get(url, timeout=2.0):
    with urllib.request.urlopen(url, timeout=timeout) as response:
        return json.load(response)


class Dashboard:
    """The takeover's side effects on the dashboard (docs/EXPLORATION_CONTRACT.md), on their own thread:
    an HTTP hiccup must never delay a StopMove."""

    def __init__(self, url, log):
        self.url, self.log = url.rstrip('/') if url else None, log

    def takeover(self, reason):
        if self.url:
            threading.Thread(target=self._takeover, args=(reason,), daemon=True).start()

    def _takeover(self, reason):
        try:  # pause the explorer as the operator: the pipeline stands down too
            http_post(self.url + '/api/exploration', {'action': 'pause', 'by': 'operator', 'reason': reason[:200]})
        except urllib.error.HTTPError as error:
            self.log(f'dashboard pause: HTTP {error.code} (nothing to pause is fine)')
        except (urllib.error.URLError, OSError) as error:
            self.log(f'dashboard pause failed: {error}')
        try:  # the running goal, marked CANCELED: the dashboard bridge cancels it in Nav2
            goal = http_get(self.url + '/api/goal')
            if goal and goal.get('status') in ('SENT', 'ACCEPTED'):
                http_post(self.url + '/api/goal/status', {'seq': goal['seq'], 'status': 'CANCELED',
                                                          'detail': f'operator took over: {reason}'[:200]})
        except (urllib.error.URLError, OSError, ValueError, KeyError) as error:
            self.log(f'dashboard goal cancel failed: {error}')


class Bridge:
    def __init__(self, args):
        import rclpy
        from action_msgs.srv import CancelGoal
        from geometry_msgs.msg import Twist
        from rclpy.node import Node
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        from std_msgs.msg import Bool, String

        self.args, self.String = args, String
        self.logic = MotionBridgeLogic(Settings(cmd_timeout=args.cmd_timeout, deadband=args.deadband,
                                                max_linear=args.max_linear, max_yaw=args.max_yaw,
                                                dt=1.0 / args.rate,
                                                require_localization=not args.no_localization_gate))
        self.lock = threading.Lock()  # SDK callbacks arrive on the SDK's threads
        self.node = Node('ultron_b2_motion_bridge')
        self.dashboard = Dashboard(args.dashboard, self.log)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.state_pub = self.node.create_publisher(String, '/ultron/motion/state', latched)
        self.node.create_subscription(Twist, args.cmd_vel, self.on_cmd, 10)
        self.node.create_subscription(Bool, '/ultron/motion/enable', self.on_enable, 10)
        self.node.create_subscription(String, args.localization_topic, self.on_localization, latched)
        self.cancel_nav = self.node.create_client(CancelGoal, args.nav_action + '/_action/cancel_goal')
        self.CancelGoal = CancelGoal
        self.transport = self.connect()
        self.state_pub.publish(String(data=self.logic.state))
        self.node.create_timer(1.0 / args.rate, self.tick)
        self.enable_timer = self.node.create_timer(1.0, self.enable_once) if args.enable else None
        self.log(f'bridging {args.cmd_vel} -> B2 SportClient on {args.iface} (domain {args.domain}); '
                 f'limits {self.logic.settings.max_linear} m/s, {self.logic.settings.max_yaw} rad/s')

    # --- robot ------------------------------------------------------------------------------------
    def connect(self):
        from ultron.motion import connect_b2
        transport = connect_b2(network_interface=self.args.iface, domain_id=self.args.domain, operator_authorized=True)
        from unitree_sdk2py.core.channel import ChannelSubscriber
        from unitree_sdk2py.idl.unitree_go.msg.dds_ import LowState_
        self.subscribers = []
        for topic in self.args.lowstate_topics:
            sub = ChannelSubscriber(topic, LowState_)
            sub.Init(self.on_lowstate, 10)
            self.subscribers.append(sub)
        try:
            from unitree_sdk2py.idl.unitree_go.msg.dds_ import WirelessController_
            sub = ChannelSubscriber(self.args.controller_topic, WirelessController_)
            sub.Init(self.on_wireless, 10)
            self.subscribers.append(sub)
        except ImportError:
            self.log('no WirelessController_ in this SDK: remote read from LowState only')
        return transport

    def on_lowstate(self, msg):
        try:
            lx, ly, rx, ry, keys = parse_wireless_remote(msg.wireless_remote)
        except (ValueError, TypeError) as error:
            self.log(f'wireless_remote unreadable: {error}')
            return
        self.controller(lx, ly, rx, ry, keys)

    def on_wireless(self, msg):
        self.controller(msg.lx, msg.ly, msg.rx, msg.ry, msg.keys)

    def controller(self, lx, ly, rx, ry, keys):
        with self.lock:
            self.run(self.logic.on_controller(lx, ly, rx, ry, keys, time.monotonic()))

    # --- ROS --------------------------------------------------------------------------------------
    def on_cmd(self, msg):
        with self.lock:
            self.run(self.logic.on_cmd(msg.linear.x, msg.linear.y, msg.angular.z, time.monotonic()))

    def on_localization(self, msg):
        try:
            state = json.loads(msg.data)
            valid, reason = state.get('state') == 'VALID', f"{state.get('state')}: {state.get('reason', '')}"
        except (ValueError, AttributeError):
            valid, reason = False, 'unreadable localization state'
        with self.lock:
            self.run(self.logic.on_localization(valid, reason, time.monotonic()))

    def on_enable(self, msg):
        with self.lock:
            self.run(self.logic.on_enable(bool(msg.data), time.monotonic()))

    def enable_once(self):
        """--enable: one enable as soon as the controller state is fresh (supervised first test only)."""
        with self.lock:
            if self.logic.state == DISABLED:
                self.run(self.logic.on_enable(True, time.monotonic()))
            done = self.logic.state in (ENABLED, TAKEN_OVER)
        if done and self.enable_timer is not None:
            self.enable_timer.cancel()
            self.enable_timer = None

    def tick(self):
        with self.lock:
            self.run(self.logic.tick(time.monotonic()))

    def shutdown(self):
        with self.lock:
            self.run(self.logic.shutdown())

    # --- actions ----------------------------------------------------------------------------------
    def run(self, actions):
        """Carry out the logic's actions, in order. Called with the lock held."""
        for action in actions:
            kind = action[0]
            if kind == 'stop':  # a stop always goes out, whatever the state's age
                try:
                    result = self.transport.client.StopMove()
                    if result != 0:
                        self.log(f'StopMove returned {result}')
                except Exception as error:
                    self.log(f'StopMove failed: {error}')
            elif kind == 'move':
                try:  # B2SdkTransport refuses controller state older than 0.25 s itself
                    self.transport.send(action[1], state_age_s=self.logic.controller_age(time.monotonic()),
                                        operator_enabled=True)
                except Exception as error:  # B2SdkTransport already sent StopMove
                    self.log(f'{kind} failed: {error}')
                    for follow in self.logic.fault(time.monotonic(), str(error)):
                        if follow[0] == 'state':
                            self.publish_state(follow[1], follow[2])
            elif kind == 'state':
                self.publish_state(action[1], action[2])
            elif kind == 'takeover':
                self.cancel_nav_goals()
                self.dashboard.takeover(action[1])

    def cancel_nav_goals(self):
        """Every navigate_to_pose goal: an empty GoalInfo (zero id, zero stamp) cancels all."""
        if self.cancel_nav.service_is_ready():
            self.cancel_nav.call_async(self.CancelGoal.Request())
        else:
            self.log(f'{self.args.nav_action} cancel service not available')

    def publish_state(self, state, why):
        self.log(f'state {state}: {why}')
        try:
            self.state_pub.publish(self.String(data=state))
        except Exception as error:  # shutting down: the state is logged, a stop must never wait on this
            print(f'state not published: {error}', file=sys.stderr)

    def log(self, text):
        try:
            self.node.get_logger().info(text)
        except Exception:
            print(text, file=sys.stderr)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--iface', required=True, help="the B2's internal network interface (e.g. eth0)")
    parser.add_argument('--domain', type=int, default=0, help='Unitree DDS domain id')
    parser.add_argument('--cmd-vel', default='/cmd_vel')
    parser.add_argument('--rate', type=float, default=20.0, help='Move calls per second while driving (>= 5)')
    parser.add_argument('--cmd-timeout', type=float, default=0.3)
    parser.add_argument('--deadband', type=float, default=0.1, help='stick deflection that counts as a takeover')
    parser.add_argument('--max-linear', type=float, default=0.3, help='m/s (never above 0.5)')
    parser.add_argument('--max-yaw', type=float, default=0.5, help='rad/s (never above 0.8)')
    parser.add_argument('--dashboard', default='http://127.0.0.1:8000', help="'' for none")
    parser.add_argument('--nav-action', default='/navigate_to_pose')
    parser.add_argument('--lowstate-topics', nargs='+', default=['rt/lf/lowstate', 'rt/lowstate'])
    parser.add_argument('--controller-topic', default='rt/wirelesscontroller')
    parser.add_argument('--enable', action='store_true', help='enable once the remote is seen (supervised test only)')
    parser.add_argument('--localization-topic', default='/ultron/localization_state')
    parser.add_argument('--no-localization-gate', action='store_true',
                        help='drive without a VALID localization (supervised bench test only, never with Nav2)')
    args = parser.parse_args(argv)
    if not 5 <= args.rate <= 50:
        parser.error('--rate must be 5..50 (motion.Command needs 0 < dt <= 0.2)')
    if not all(math.isfinite(v) and v > 0 for v in (args.cmd_timeout, args.max_linear, args.max_yaw)):
        parser.error('timeouts and limits must be positive numbers')

    import rclpy
    import rclpy.executors
    from rclpy.signals import SignalHandlerOptions
    # Our own SIGINT / SIGTERM handling: rclpy's would invalidate the context before the StopMove below.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    bridge = Bridge(args)

    def stop(*_):
        raise KeyboardInterrupt
    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    try:
        rclpy.spin(bridge.node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        bridge.shutdown()
        bridge.node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
