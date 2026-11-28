"""Terminal WASD -> ``geometry_msgs/Twist`` for isolated K2 qualification.

Default-isolated: refuses to publish unless ``ROS_DOMAIN_ID=71`` and
``ROS_LOCALHOST_ONLY=1``, or ``--allow-non-isolated`` is passed. It publishes
Twist only: no SDK, no DDS command transport, no robot.

Keys: **w** forward, **s** reverse, **a** left turn, **d** right turn,
**space**/**x** stop, **q** quit.

A terminal reports key presses, not key-up. Each press is therefore held for
``--hold-s`` and the command is re-published at ``--rate`` during the hold, then
zero is published. A key press cannot latch motion. ``--script`` runs a fixed
key sequence without a TTY for testing.
"""
import argparse
import os
import select
import sys
import termios
import time
import tty

ACTIONS = {'w': (1.0, 0.0), 's': (-1.0, 0.0), 'a': (0.0, 1.0), 'd': (0.0, -1.0)}
STOP = (0.0, 0.0)
LABELS = {'w': 'forward', 's': 'reverse', 'a': 'left turn', 'd': 'right turn',
          ' ': 'stop', 'x': 'stop', 'q': 'quit'}


def _label(key):
    return LABELS.get(key.lower(), '?')


def action_for_key(key):
    key = key.lower()
    if key in ACTIONS:
        return ACTIONS[key]
    if key in (' ', 'x'):
        return STOP
    if key == 'q':
        return 'quit'
    return None


def parse_script(text):
    return [key for key in text.lower() if key in 'wasdxq']


class KeyHold:
    """Bounded-hold state: a press moves for ``hold_s`` and then stops."""

    def __init__(self, hold_s):
        self.hold_s = float(hold_s)
        self.command = None
        self.until = 0.0

    def press(self, action, now):
        if action == STOP:
            self.stop()
            return
        self.command = action
        self.until = now + self.hold_s

    def stop(self):
        self.command = None
        self.until = 0.0

    def current(self, now):
        if self.command is None or now >= self.until:
            self.command = None
            return STOP
        return self.command


def check_isolation(environ, allow_non_isolated):
    if allow_non_isolated:
        return
    if environ.get('ROS_DOMAIN_ID') != '71' or environ.get('ROS_LOCALHOST_ONLY') != '1':
        raise SystemExit('refusing: set ROS_DOMAIN_ID=71 ROS_LOCALHOST_ONLY=1, '
                         'or pass --allow-non-isolated')


def _publish(publisher, twist, command, speed, turn):
    twist.linear.x = command[0] * speed
    twist.angular.z = command[1] * turn
    publisher.publish(twist)


def _run_script(keys, publisher, twist, args):
    for key in keys:
        action = action_for_key(key)
        if action is None:
            continue
        print(f'  {key!r}: {_label(key)}', flush=True)
        if action == 'quit':
            break
        if action == STOP:
            _publish(publisher, twist, STOP, args.speed, args.turn)
            time.sleep(1.0 / args.rate)
            continue
        end = time.monotonic() + args.hold_s
        while time.monotonic() < end:
            _publish(publisher, twist, action, args.speed, args.turn)
            time.sleep(1.0 / args.rate)
        _publish(publisher, twist, STOP, args.speed, args.turn)
        time.sleep(1.0 / args.rate)


def _run_keyboard(publisher, twist, args):
    if not sys.stdin.isatty():
        raise SystemExit('keyboard mode needs a TTY; use --script for testing')
    fd = sys.stdin.fileno()
    previous = termios.tcgetattr(fd)
    hold = KeyHold(args.hold_s)
    try:
        tty.setcbreak(fd)
        while True:
            ready, _, _ = select.select([sys.stdin], [], [], 1.0 / args.rate)
            if ready:
                key = sys.stdin.read(1)
                action = action_for_key(key)
                if action is not None:
                    print(f'  {key!r}: {_label(key)}', flush=True)
                if action == 'quit':
                    break
                if action == STOP:
                    hold.stop()
                elif action is not None:
                    hold.press(action, time.monotonic())
            _publish(publisher, twist, hold.current(time.monotonic()), args.speed, args.turn)
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, previous)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--topic', default='/cmd_vel', help='geometry_msgs/Twist topic')
    parser.add_argument('--speed', type=float, default=0.15, help='forward/reverse speed (m/s)')
    parser.add_argument('--turn', type=float, default=0.3, help='turn rate (rad/s)')
    parser.add_argument('--hold-s', type=float, default=0.25,
                        help='how long a key press requests motion before zero')
    parser.add_argument('--rate', type=float, default=10.0, help='publish rate (Hz)')
    parser.add_argument('--script', help='test key sequence, e.g. "wasd" (no TTY needed)')
    parser.add_argument('--allow-non-isolated', action='store_true',
                        help='allow running outside ROS_DOMAIN_ID=71 / localhost (supervised hardware only)')
    args = parser.parse_args(argv)
    if args.rate <= 0 or args.hold_s < 0 or args.speed < 0 or args.turn < 0:
        parser.error('rate must be > 0; speed, turn and hold-s must be >= 0')
    check_isolation(os.environ, args.allow_non_isolated)

    import rclpy
    from geometry_msgs.msg import Twist
    from rclpy.qos import QoSProfile, ReliabilityPolicy

    rclpy.init()
    node = rclpy.create_node('ultron_wasd_teleop')
    publisher = node.create_publisher(
        Twist, args.topic, QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE))
    twist = Twist()
    print(f'wasd_teleop: topic={args.topic}, speed={args.speed}, turn={args.turn}, '
          f'hold={args.hold_s}s, isolated={not args.allow_non_isolated}', flush=True)
    try:
        if args.script is not None:
            _run_script(parse_script(args.script), publisher, twist, args)
        else:
            _run_keyboard(publisher, twist, args)
    except KeyboardInterrupt:
        pass
    finally:
        _publish(publisher, twist, STOP, args.speed, args.turn)
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
