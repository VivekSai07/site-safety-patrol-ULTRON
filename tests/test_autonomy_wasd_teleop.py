import unittest

from ultron.autonomy.wasd_teleop import (
    KeyHold,
    action_for_key,
    check_isolation,
    parse_script,
)


class ActionTest(unittest.TestCase):
    def test_mapping(self):
        self.assertEqual(action_for_key('w'), (1.0, 0.0))
        self.assertEqual(action_for_key('S'), (-1.0, 0.0))
        self.assertEqual(action_for_key('a'), (0.0, 1.0))
        self.assertEqual(action_for_key('d'), (0.0, -1.0))
        self.assertEqual(action_for_key(' '), (0.0, 0.0))
        self.assertEqual(action_for_key('x'), (0.0, 0.0))
        self.assertEqual(action_for_key('q'), 'quit')
        self.assertIsNone(action_for_key('z'))

    def test_parse_script_keeps_only_command_keys(self):
        self.assertEqual(parse_script('w a,s d!').__class__, list)
        self.assertEqual(parse_script('w a,s d!'), ['w', 'a', 's', 'd'])
        self.assertEqual(parse_script('WXq'), ['w', 'x', 'q'])


class KeyHoldTest(unittest.TestCase):
    def test_hold_then_zero(self):
        hold = KeyHold(0.25)
        hold.press((1.0, 0.0), 10.0)
        self.assertEqual(hold.current(10.1), (1.0, 0.0))
        self.assertEqual(hold.current(10.26), (0.0, 0.0))
        self.assertEqual(hold.current(10.3), (0.0, 0.0))

    def test_stop_clears(self):
        hold = KeyHold(0.25)
        hold.press((0.0, 1.0), 10.0)
        hold.stop()
        self.assertEqual(hold.current(10.01), (0.0, 0.0))

    def test_press_refreshes_the_hold(self):
        hold = KeyHold(0.25)
        hold.press((1.0, 0.0), 10.0)
        hold.press((1.0, 0.0), 10.2)
        self.assertEqual(hold.current(10.4), (1.0, 0.0))
        self.assertEqual(hold.current(10.46), (0.0, 0.0))


class IsolationTest(unittest.TestCase):
    def test_isolated_is_allowed(self):
        check_isolation({'ROS_DOMAIN_ID': '71', 'ROS_LOCALHOST_ONLY': '1'}, False)

    def test_non_isolated_is_refused(self):
        with self.assertRaises(SystemExit):
            check_isolation({'ROS_DOMAIN_ID': '0', 'ROS_LOCALHOST_ONLY': '0'}, False)

    def test_explicit_override_is_allowed(self):
        check_isolation({'ROS_DOMAIN_ID': '0', 'ROS_LOCALHOST_ONLY': '0'}, True)


if __name__ == '__main__':
    unittest.main()
