import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest

from ultron.autonomy.cmd_vel_bridge import (
    APPROVED_SDK_REVISION,
    RC_MAX_AGE_S,
    RcGuardedSportClient,
    RcPriority,
    RecordingSportClient,
    ZeroStopSportClient,
    resolve_mode,
    sdk_revision,
)


def args(**overrides):
    base = dict(real=False, enable_motion=False, interface=None, domain=None,
                rc_topic=None, sdk_path=None, record=None, sdk_revision=APPROVED_SDK_REVISION)
    base.update(overrides)
    return SimpleNamespace(**base)


class ResolveModeTest(unittest.TestCase):
    def test_refuses_without_an_output(self):
        with self.assertRaises(SystemExit):
            resolve_mode(args())

    def test_record_mode_needs_only_a_log(self):
        self.assertEqual(resolve_mode(args(record='stand-in.jsonl')), ('record', None))

    def test_real_requires_every_explicit_input(self):
        complete = dict(real=True, enable_motion=True, interface='eno1', domain=0,
                        rc_topic='/ultron/rc_active', sdk_path='/tmp/sdk')
        for missing in ('enable_motion', 'interface', 'domain', 'rc_topic', 'sdk_path'):
            broken = dict(complete)
            broken[missing] = False if missing == 'enable_motion' else None
            with self.subTest(missing=missing):
                with self.assertRaises(SystemExit):
                    resolve_mode(args(**broken), revision_getter=lambda _: APPROVED_SDK_REVISION)

    def test_real_refuses_wrong_or_unknown_revision(self):
        complete = args(real=True, enable_motion=True, interface='eno1', domain=0,
                        rc_topic='/ultron/rc_active', sdk_path='/tmp/sdk')
        for revision in ('deadbeef', None):
            with self.subTest(revision=revision):
                with self.assertRaises(SystemExit):
                    resolve_mode(complete, revision_getter=lambda _, r=revision: r)

    def test_real_accepts_the_approved_revision(self):
        complete = args(real=True, enable_motion=True, interface='eno1', domain=0,
                        rc_topic='/ultron/rc_active', sdk_path='/tmp/sdk')
        self.assertEqual(
            resolve_mode(complete, revision_getter=lambda _: APPROVED_SDK_REVISION),
            ('real', APPROVED_SDK_REVISION))

    def test_sdk_revision_is_none_outside_a_checkout(self):
        with tempfile.TemporaryDirectory() as tmp:
            self.assertIsNone(sdk_revision(tmp))


class RcPriorityTest(unittest.TestCase):
    def setUp(self):
        self.now = [10.0]
        self.priority = RcPriority(clock=lambda: self.now[0])

    def test_default_is_inhibit(self):
        self.assertFalse(self.priority.clear())

    def test_active_rc_inhibits(self):
        self.priority.update(True)
        self.assertFalse(self.priority.clear())

    def test_clear_rc_allows_only_while_fresh(self):
        self.priority.update(False)
        self.assertTrue(self.priority.clear())
        self.now[0] += RC_MAX_AGE_S + 0.01
        self.assertFalse(self.priority.clear())

    def test_going_active_again_inhibits(self):
        self.priority.update(False)
        self.priority.update(True)
        self.assertFalse(self.priority.clear())


class FakeClient:
    def __init__(self):
        self.calls = []
        self.move_code = 0
        self.stop_code = 0

    def Move(self, vx, vy, yaw):
        self.calls.append(('Move', vx, vy, yaw))
        return self.move_code

    def StopMove(self):
        self.calls.append(('StopMove',))
        return self.stop_code


class ZeroStopSportClientTest(unittest.TestCase):
    def test_zero_move_is_sent_before_stopmove(self):
        raw = FakeClient()
        raw.stop_code = -1
        guard = ZeroStopSportClient(raw)
        self.assertEqual(guard.StopMove(), 0)
        self.assertEqual(raw.calls, [('Move', 0.0, 0.0, 0.0), ('StopMove',)])

    def test_zero_move_send_failure_is_not_hidden(self):
        raw = FakeClient()
        raw.move_code = -1
        raw.stop_code = -1
        guard = ZeroStopSportClient(raw)
        self.assertNotEqual(guard.StopMove(), 0)


class RcGuardedSportClientTest(unittest.TestCase):
    def test_inhibits_and_stops_until_rc_is_clear(self):
        raw = FakeClient()
        priority = RcPriority()
        guard = RcGuardedSportClient(raw, priority)
        with self.assertRaises(RuntimeError):
            guard.Move(0.1, 0.0, 0.0)
        self.assertEqual(raw.calls, [('StopMove',)])
        priority.update(False)
        self.assertEqual(guard.Move(0.1, 0.0, 0.0), 0)
        self.assertEqual(raw.calls[-1], ('Move', 0.1, 0.0, 0.0))


class RecordingSportClientTest(unittest.TestCase):
    def test_writes_move_and_stopmove_as_jsonl(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / 'stand-in.jsonl'
            with path.open('x') as handle:
                client = RecordingSportClient(handle)
                self.assertEqual(client.Move(0.2, 0.0, -0.1), 0)
                self.assertEqual(client.StopMove(), 0)
            rows = [json.loads(line) for line in path.read_text().splitlines()]
        self.assertEqual([row['method'] for row in rows], ['Move', 'StopMove'])
        self.assertEqual(rows[0]['args'], [0.2, 0.0, -0.1])


if __name__ == '__main__':
    unittest.main()
