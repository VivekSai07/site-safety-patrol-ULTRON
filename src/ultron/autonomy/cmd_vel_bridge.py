"""ROS 2 ``cmd_vel`` bridge to the Unitree B2 SportClient.

Two modes, both built on :class:`SdkVelocityNode` (bounded planar speed,
unsupported-axis rejection, 0.25 s command-loss watchdog):

* ``--record PATH`` — the safe default. Subscribes to a ``geometry_msgs/Twist``
  topic and writes the bounded commands to a local JSONL stand-in log. It does
  not import or initialize the robot SDK and cannot move the robot.
* ``--real`` — subscribes to the robot command topic and calls the approved B2
  ``SportClient``. This mode refuses to start unless ``--enable-motion``,
  ``--interface``, ``--domain``, ``--rc-topic`` and ``--sdk-path`` are all
  supplied **and** the checkout at ``--sdk-path`` is exactly the approved
  revision (``814556d`` by default).

Remote control always has priority. In ``--real`` mode the software output is
default-inhibited: motion is allowed only while a fresh ``std_msgs/Bool`` on
``--rc-topic`` says the RC is *clear* (``False``). A true, missing or stale RC
signal forces ``StopMove`` and latches the inhibit. This is an application-level
deference to the RC, not a substitute for the independent RC-priority/E-stop
verification (P2) and the independent watchdog (P3) required before any motion.

Examples::

    # safe stand-in, no SDK, no robot
    python -m ultron.autonomy.cmd_vel_bridge --record /tmp/stand-in.jsonl

    # supervised hardware mode (refuses unless every flag and the revision match)
    python -m ultron.autonomy.cmd_vel_bridge --real --enable-motion \
        --interface eno1 --domain 0 --rc-topic /ultron/rc_active \
        --sdk-path /path/to/unitree_sdk2_python
"""
import argparse
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
from types import SimpleNamespace

from .sdk_velocity_node import RecordingSportClient, SdkVelocityNode

# B2 SportClient at the organizer kit revision cited by docs/B2_HARDWARE_TEST_PLAN.md.
APPROVED_SDK_REVISION = '814556d15970dd2ecf1c9984e845ca02ab07e206'

# The RC-clear signal must be re-asserted at least this often in --real mode.
RC_MAX_AGE_S = 0.5


def sdk_revision(path):
    """Return the git HEAD of an SDK checkout, or None if it is not a checkout."""
    try:
        result = subprocess.run(['git', '-C', str(path), 'rev-parse', 'HEAD'],
                                capture_output=True, text=True, timeout=3)
    except (OSError, subprocess.SubprocessError):
        return None
    return result.stdout.strip() if result.returncode == 0 else None


class RcPriority:
    """Default-inhibit RC priority.

    ``update(True)`` means the RC is active and software motion must stop.
    ``update(False)`` means the RC is clear; software motion is allowed only
    while that message remains fresh (``max_age_s``). No message means inhibit.
    """

    def __init__(self, *, max_age_s=RC_MAX_AGE_S, clock=time.monotonic):
        self.max_age_s = max_age_s
        self.clock = clock
        self.active = True
        self.stamp = None

    def update(self, active):
        self.active = bool(active)
        self.stamp = self.clock()

    def clear(self, now=None):
        now = self.clock() if now is None else now
        return (not self.active and self.stamp is not None
                and now - self.stamp <= self.max_age_s)


class RcGuardedSportClient:
    """Stop and inhibit unless the RC-priority input is clear and fresh."""

    def __init__(self, client, priority):
        self.client = client
        self.priority = priority

    def Move(self, vx, vy, yaw):
        if not self.priority.clear():
            self.client.StopMove()
            raise RuntimeError('RC priority active or stale; software motion inhibited')
        return self.client.Move(vx, vy, yaw)

    def StopMove(self):
        return self.client.StopMove()


class ZeroStopSportClient:
    """Opt-in stop for a walking gait: zero the motion command first.

    Some B2 states reject ``StopMove`` after motion. ``Move(0, 0, 0)`` uses the
    API that produced the motion, so it is sent first. A rejected ``StopMove``
    is logged but does not latch when the zero command was sent. The RC remains
    the independent stop; this is an explicit test mode.
    """

    def __init__(self, client):
        self.client = client

    def Move(self, vx, vy, yaw):
        return self.client.Move(vx, vy, yaw)

    def StopMove(self):
        zero = self.client.Move(0.0, 0.0, 0.0)
        code = self.client.StopMove()
        if code != 0:
            print(f'zero-stop: Move(0,0,0) sent; StopMove returned {code}', flush=True)
        return zero if code != 0 else code


def resolve_mode(args, revision_getter=sdk_revision):
    """Return ``('record', None)`` or ``('real', revision)``; raise SystemExit if unsafe."""
    if args.real:
        missing = [name for name, ok in (
            ('--enable-motion', args.enable_motion),
            ('--interface', args.interface),
            ('--domain', args.domain is not None),
            ('--rc-topic', args.rc_topic),
            ('--sdk-path', args.sdk_path is not None),
        ) if not ok]
        if missing:
            raise SystemExit('refusing --real without ' + ', '.join(missing))
        revision = revision_getter(args.sdk_path)
        if revision != args.sdk_revision:
            raise SystemExit(f'refusing --real: SDK revision {revision!r} '
                             f'does not match approved {args.sdk_revision!r}')
        return 'real', revision
    if args.record is None:
        raise SystemExit('refusing to start without an output: pass --record PATH, '
                         'or --real with explicit motion enable')
    return 'record', None


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--topic', default='/cmd_vel', help='geometry_msgs/Twist topic')
    parser.add_argument('--record', type=Path, help='write bounded commands to this JSONL stand-in log')
    parser.add_argument('--real', action='store_true', help='use the approved B2 SportClient (hardware)')
    parser.add_argument('--enable-motion', action='store_true',
                        help='explicit acknowledgement required for --real')
    parser.add_argument('--interface', help='robot network interface (for --real)')
    parser.add_argument('--domain', type=int, help='DDS domain (for --real)')
    parser.add_argument('--rc-topic',
                        help='std_msgs/Bool; True = RC active (inhibit), False = clear; '
                             'required for --real, optional for --record')
    parser.add_argument('--sdk-path', type=Path, help='approved unitree_sdk2_python checkout (for --real)')
    parser.add_argument('--sdk-revision', default=APPROVED_SDK_REVISION,
                        help='required SDK git revision (default: approved pin)')
    parser.add_argument('--zero-stop', action='store_true',
                        help='opt-in: send Move(0,0,0) before StopMove in --real mode')
    args = parser.parse_args(argv)
    if args.zero_stop and not args.real:
        parser.error('--zero-stop requires --real')

    mode, revision = resolve_mode(args)
    handle = None
    client = None
    priority = None
    if mode == 'record':
        handle = args.record.open('x')
        client = RecordingSportClient(handle)
        if args.rc_topic:
            priority = RcPriority()
            client = RcGuardedSportClient(client, priority)
        print(f'cmd_vel_bridge: record mode, topic={args.topic}, log={args.record}, '
              f'rc={args.rc_topic or "none"}', flush=True)
    else:
        sys.path.insert(0, str(args.sdk_path))
        try:
            from unitree_sdk2py.b2.sport.sport_client import SportClient
            from unitree_sdk2py.core.channel import ChannelFactoryInitialize
        except Exception as error:  # noqa: BLE001
            print(f'cmd_vel_bridge: SDK import failed: {error!r}', file=sys.stderr, flush=True)
            return 2
        os.environ['ROS_DOMAIN_ID'] = str(args.domain)
        os.environ['ROS_LOCALHOST_ONLY'] = '0'
        try:
            ChannelFactoryInitialize(args.domain, args.interface)
            raw = SportClient()
            raw.SetTimeout(0.5)
            raw.Init()
        except Exception as error:  # noqa: BLE001
            print(f'cmd_vel_bridge: SDK transport init failed: {error!r}', file=sys.stderr, flush=True)
            return 2
        priority = RcPriority()
        real_client = ZeroStopSportClient(raw) if args.zero_stop else raw
        client = RcGuardedSportClient(real_client, priority)
        print(f'cmd_vel_bridge: REAL mode, topic={args.topic}, rc={args.rc_topic}, '
              f'domain={args.domain}, sdk={revision}, zero_stop={args.zero_stop}', flush=True)

    import rclpy
    from rclpy.signals import SignalHandlerOptions
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    stopping = []
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stopping.append(True))

    config = SimpleNamespace(topics={'cmd_vel': args.topic})
    node = SdkVelocityNode(config, client, topic=args.topic)
    if priority is not None:
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from std_msgs.msg import Bool
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
        node.node.create_subscription(Bool, args.rc_topic, lambda msg: priority.update(msg.data), qos)
    try:
        while rclpy.ok() and not stopping:
            rclpy.spin_once(node.node, timeout_sec=0.05)
    finally:
        node.close()
        rclpy.try_shutdown()
        if handle is not None:
            handle.close()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
