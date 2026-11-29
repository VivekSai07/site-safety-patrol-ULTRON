"""The B2 motion bridge's decision logic (src/ultron/motion_bridge.py), with a fake SDK and a fake clock:
it must never send without a fresh remote and an enable, and must go silent the moment the remote is used."""
import math
import struct
import unittest

from ultron.motion import B2SdkTransport
from ultron.motion_bridge import (DISABLED, ENABLED, NO_CONTROLLER, TAKEN_OVER, MotionBridgeLogic, Settings,
                                  clamp, parse_wireless_remote)


class FakeSportClient:
    def __init__(self):
        self.calls = []

    def Move(self, vx, vy, vyaw):
        self.calls.append(('Move', round(vx, 3), round(vy, 3), round(vyaw, 3)))
        return 0

    def StopMove(self):
        self.calls.append(('StopMove',))
        return 0


class BridgeTest(unittest.TestCase):
    def assertStopAfterMoves(self, calls, move):
        """Moves only while the last command is fresh (0.3 s at 20 Hz: 6 or 7 ticks), then one stop, then nothing."""
        self.assertEqual(calls[-1], ('StopMove',))
        self.assertTrue(set(calls[:-1]) == {move} and 6 <= len(calls) - 1 <= 7, calls)


class Rig:
    """The logic plus what the node does with its actions, on a fake clock."""

    def __init__(self, **settings):
        self.logic = MotionBridgeLogic(Settings(**settings))
        self.client = FakeSportClient()
        self.transport = B2SdkTransport(self.client)
        self.now, self.takeovers, self.states = 0.0, [], []

    def run(self, actions):
        for action in actions:
            if action[0] == 'stop':
                self.client.StopMove()
            elif action[0] == 'move':
                self.transport.send(action[1], state_age_s=self.logic.controller_age(self.now), operator_enabled=True)
            elif action[0] == 'takeover':
                self.takeovers.append(action[1])
            elif action[0] == 'state':
                self.states.append(action[1])

    def remote(self, lx=0.0, ly=0.0, rx=0.0, ry=0.0, keys=0):
        self.run(self.logic.on_controller(lx, ly, rx, ry, keys, self.now))

    def cmd(self, vx, vy=0.0, wz=0.0):
        self.run(self.logic.on_cmd(vx, vy, wz, self.now))

    def enable(self, flag=True):
        self.run(self.logic.on_enable(flag, self.now))

    def step(self, seconds=0.05, remote=True, cmd=None):
        """Advance the clock; the remote reports idle and Nav2 sends `cmd` each step, as live."""
        self.now += seconds
        if remote:
            self.remote()
        if cmd is not None:
            self.cmd(*cmd)
        self.run(self.logic.tick(self.now))

    def moves(self):
        return [c for c in self.client.calls if c[0] == 'Move']

    def stops(self):
        return [c for c in self.client.calls if c[0] == 'StopMove']


class NoControllerTest(unittest.TestCase):
    def test_without_controller_state_nothing_is_ever_sent_and_enable_is_refused(self):
        rig = Rig()
        rig.enable()
        for _ in range(40):
            rig.step(remote=False, cmd=(0.3, 0.0, 0.2))
        self.assertEqual(rig.client.calls, [])
        self.assertEqual(rig.logic.state, NO_CONTROLLER)

    def test_controller_state_older_than_half_a_second_does_not_allow_enabling(self):
        rig = Rig()
        rig.remote()
        rig.now += 0.6
        rig.enable()
        self.assertNotEqual(rig.logic.state, ENABLED)

    def test_a_controller_that_falls_silent_while_driving_stops_the_robot_once(self):
        rig = Rig()
        rig.remote()
        rig.enable()
        rig.step(cmd=(0.2, 0.0, 0.0))
        for _ in range(20):
            rig.step(remote=False, cmd=(0.2, 0.0, 0.0))
        self.assertEqual(len(rig.stops()), 1)
        self.assertEqual(rig.logic.state, NO_CONTROLLER)


class EnableTest(unittest.TestCase):
    def test_disabled_until_enabled_then_fresh_commands_move(self):
        rig = Rig()
        rig.remote()
        self.assertEqual(rig.logic.state, DISABLED)
        rig.step(cmd=(0.2, 0.0, 0.1))
        self.assertEqual(rig.client.calls, [])          # not enabled: nothing
        rig.enable()
        rig.step(cmd=(0.2, 0.0, 0.1))
        self.assertEqual(rig.moves(), [('Move', 0.2, 0.0, 0.1)])
        self.assertEqual(rig.logic.state, ENABLED)

    def test_a_command_from_before_the_enable_does_not_move(self):
        rig = Rig()
        rig.remote()
        rig.cmd(0.2)
        rig.enable()
        rig.step()
        self.assertEqual(rig.client.calls, [])

    def test_disable_stops_a_moving_robot(self):
        rig = Rig()
        rig.remote()
        rig.enable()
        rig.step(cmd=(0.2, 0.0, 0.0))
        rig.enable(False)
        rig.step(cmd=(0.2, 0.0, 0.0))
        self.assertEqual((len(rig.moves()), len(rig.stops()), rig.logic.state), (1, 1, DISABLED))


class StaleTest(BridgeTest):
    def test_a_stale_command_means_one_stop_then_silence_until_a_fresh_one(self):
        rig = Rig()
        rig.remote()
        rig.enable()
        rig.step(cmd=(0.2, 0.0, 0.0))
        for _ in range(20):                       # Nav2 went quiet for a second
            rig.step()
        # Moves repeat while the last command is fresh (0.3 s at 20 Hz), then one stop, then nothing
        self.assertStopAfterMoves(rig.client.calls, ('Move', 0.2, 0.0, 0.0))
        rig.step(cmd=(0.1, 0.0, 0.0))             # fresh again: moves again
        self.assertEqual(rig.moves()[-1], ('Move', 0.1, 0.0, 0.0))

    def test_no_stop_when_it_never_moved(self):
        rig = Rig()
        rig.remote()
        rig.enable()
        for _ in range(20):
            rig.step()
        self.assertEqual(rig.client.calls, [])


class TakeoverTest(unittest.TestCase):
    def test_a_stick_latches_takeover_one_stop_then_nothing_even_while_nav2_keeps_sending(self):
        rig = Rig()
        rig.remote()
        rig.enable()
        rig.step(cmd=(0.3, 0.0, 0.0))
        rig.remote(ly=0.6)                        # the operator pushes the stick
        for _ in range(40):
            rig.step(cmd=(0.3, 0.0, 0.0))
        self.assertEqual(rig.client.calls, [('Move', 0.3, 0.0, 0.0), ('StopMove',)])
        self.assertEqual(rig.logic.state, TAKEN_OVER)
        self.assertEqual(rig.takeovers, ['remote controller used'])   # dashboard pause + goal cancel once

    def test_a_key_press_takes_over_and_without_motion_no_stop_is_sent(self):
        rig = Rig()
        rig.remote()
        rig.enable()
        rig.remote(keys=1 << 8)                   # A
        self.assertEqual((rig.logic.state, rig.client.calls), (TAKEN_OVER, []))

    def test_a_stick_inside_the_deadband_is_not_a_takeover(self):
        rig = Rig(deadband=0.1)
        rig.remote()
        rig.enable()
        rig.remote(lx=0.05, ry=-0.08)
        rig.step(remote=False, cmd=(0.2, 0.0, 0.0))
        self.assertEqual(rig.logic.state, ENABLED)

    def test_garbage_from_the_remote_counts_as_the_operator(self):
        rig = Rig()
        rig.remote()
        rig.enable()
        rig.remote(lx=float('nan'))
        self.assertEqual(rig.logic.state, TAKEN_OVER)


class ReenableTest(unittest.TestCase):
    def taken_over(self):
        rig = Rig()
        rig.remote()
        rig.enable()
        rig.step(cmd=(0.2, 0.0, 0.0))
        rig.remote(rx=0.9)
        return rig

    def test_re_enable_needs_two_idle_seconds_and_a_new_enable(self):
        rig = self.taken_over()
        for _ in range(20):                       # 1 s of an idle remote
            rig.step(cmd=(0.2, 0.0, 0.0))
        rig.enable()
        self.assertEqual(rig.logic.state, TAKEN_OVER)
        for _ in range(25):                       # now 2.25 s idle: still nothing without a new enable
            rig.step(cmd=(0.2, 0.0, 0.0))
        self.assertEqual(rig.logic.state, TAKEN_OVER)
        calls = len(rig.client.calls)
        rig.enable()
        self.assertEqual(rig.logic.state, ENABLED)
        rig.step(cmd=(0.2, 0.0, 0.0))
        self.assertEqual(len(rig.client.calls), calls + 1)

    def test_enable_is_refused_while_a_stick_is_held(self):
        rig = Rig()
        rig.remote(ly=0.5)
        rig.enable()
        self.assertNotEqual(rig.logic.state, ENABLED)

    def test_stick_use_during_the_idle_wait_restarts_it(self):
        rig = self.taken_over()
        for _ in range(30):
            rig.step()
        rig.remote(lx=-0.4)
        rig.step()
        rig.enable()
        self.assertEqual(rig.logic.state, TAKEN_OVER)


class LimitsTest(BridgeTest):
    def test_commands_are_clamped_keeping_direction(self):
        self.assertEqual(clamp(3.0, 4.0, 2.0, 0.5, 0.8), (0.3, 0.4, 0.8))
        vx, vy, wz = clamp(1.0, 0.0, -5.0, 0.3, 0.5)
        self.assertEqual((round(vx, 6), vy, wz), (0.3, 0.0, -0.5))
        self.assertEqual(clamp(0.1, 0.0, 0.0, 9.0, 9.0), (0.1, 0.0, 0.0))   # settings above motion.py's are cut
        self.assertEqual(clamp(9.0, 0.0, 9.0, 9.0, 9.0), (0.5, 0.0, 0.8))

    def test_non_finite_commands_are_dropped_and_do_not_refresh(self):
        for bad in (float('nan'), float('inf'), None, 'x'):
            self.assertIsNone(clamp(bad, 0.0, 0.0))
        rig = Rig()
        rig.remote()
        rig.enable()
        rig.step(cmd=(0.2, 0.0, 0.0))
        for _ in range(20):
            rig.step(cmd=(float('nan'), 0.0, 0.0))
        # treated as silence: the last good command runs out (0.3 s), one stop, nothing after
        self.assertStopAfterMoves(rig.client.calls, ('Move', 0.2, 0.0, 0.0))

    def test_a_driving_bridge_sends_clamped_moves(self):
        rig = Rig(max_linear=0.3, max_yaw=0.5)
        rig.remote()
        rig.enable()
        rig.step(cmd=(2.0, 0.0, -3.0))
        self.assertEqual(rig.moves(), [('Move', 0.3, 0.0, -0.5)])


class ShutdownTest(unittest.TestCase):
    def test_shutdown_stops_a_moving_robot_and_nothing_else(self):
        rig = Rig()
        rig.remote()
        rig.enable()
        rig.step(cmd=(0.2, 0.0, 0.0))
        rig.run(rig.logic.shutdown())
        self.assertEqual(rig.stops(), [('StopMove',)])
        idle = Rig()
        idle.remote()
        idle.run(idle.logic.shutdown())
        self.assertEqual(idle.client.calls, [])

    def test_a_failed_send_disables(self):
        rig = Rig()
        rig.remote()
        rig.enable()
        rig.run(rig.logic.fault(rig.now, 'SDK error 3102'))
        rig.step(cmd=(0.2, 0.0, 0.0))
        self.assertEqual((rig.logic.state, rig.client.calls), (DISABLED, []))


class RemoteBytesTest(unittest.TestCase):
    def test_wireless_remote_layout_from_the_sdk_example(self):
        data = bytearray(40)
        data[2], data[3] = 0b0000_0001, 0b0000_0010          # R1; B
        struct.pack_into('<3f', data, 4, 0.25, -0.5, 0.75)    # lx, rx, ry
        struct.pack_into('<f', data, 20, -1.0)                # ly
        lx, ly, rx, ry, keys = parse_wireless_remote(list(data))
        self.assertEqual((lx, ly, rx, ry, keys), (0.25, -1.0, -0.5, 0.75, 0x0201))
        with self.assertRaises(ValueError):
            parse_wireless_remote(b'\0' * 10)
        self.assertTrue(all(math.isfinite(v) for v in (lx, ly, rx, ry)))


if __name__ == '__main__':
    unittest.main()


class LocalizationGateTest(unittest.TestCase):
    """require_localization: enable only with a fresh VALID state; leaving VALID or going silent disables."""

    def loc(self, rig, valid=True, reason='VALID'):
        rig.run(rig.logic.on_localization(valid, reason, rig.now))

    def test_enable_is_refused_without_a_localization_state(self):
        rig = Rig(require_localization=True)
        rig.remote()
        rig.enable()
        self.assertEqual(rig.logic.state, DISABLED)
        for _ in range(10):
            rig.step(cmd=(0.2, 0.0, 0.0))
        self.assertEqual(rig.client.calls, [])

    def test_enable_is_refused_while_localization_is_not_valid(self):
        rig = Rig(require_localization=True)
        rig.remote()
        self.loc(rig, False, 'LOST: scans do not match the map')
        rig.enable()
        self.assertEqual(rig.logic.state, DISABLED)

    def test_losing_localization_while_driving_stops_once_and_needs_a_new_enable(self):
        rig = Rig(require_localization=True)
        rig.remote()
        self.loc(rig)
        rig.enable()
        self.assertEqual(rig.logic.state, ENABLED)
        rig.step(cmd=(0.2, 0.0, 0.0))
        self.assertTrue(rig.moves())
        self.loc(rig, False, 'DEGRADED: score 0.3')
        self.assertEqual(rig.logic.state, DISABLED)
        self.assertEqual(len(rig.stops()), 1)
        self.loc(rig)  # VALID again: still disabled until the operator enables
        moves = len(rig.moves())
        for _ in range(10):
            rig.step(cmd=(0.2, 0.0, 0.0))
            self.loc(rig)
        self.assertEqual(len(rig.moves()), moves)
        self.assertEqual(rig.logic.state, DISABLED)

    def test_a_silent_localization_state_disables_while_driving(self):
        rig = Rig(require_localization=True, localization_timeout=1.0)
        rig.remote()
        self.loc(rig)
        rig.enable()
        for _ in range(30):  # 1.5 s of commands, no localization update
            rig.step(cmd=(0.2, 0.0, 0.0))
        self.assertEqual(rig.logic.state, DISABLED)
        self.assertEqual(len(rig.stops()), 1)

    def test_without_the_gate_localization_is_ignored(self):
        rig = Rig()
        rig.remote()
        rig.enable()
        self.assertEqual(rig.logic.state, ENABLED)
