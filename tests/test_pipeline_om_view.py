import unittest

from ultron.autonomy.navigation_contract import NavigationResult
from ultron.pipeline.om_view import OmViewNavigator
from ultron.pipeline.types import ViewRequest


def request():
    return ViewRequest("LAD-001", "front", 0, 1.0, 2.0, 3.5, "rungs not seen")


class OmViewNavigatorTest(unittest.TestCase):
    def navigator(self, answer):
        sent = []
        navigator = OmViewNavigator(lambda goal: sent.append(goal) or answer(goal), {}, "PATROL-1", "hall", 3,
                                    clock=lambda: 100.0)
        return navigator, sent

    def test_goal_carries_map_object_and_view(self):
        navigator, sent = self.navigator(lambda goal: NavigationResult(goal.goal_id, "REACHED", "", 1.0,
                                                                       capture_ready=True))
        self.assertTrue(navigator.go_to(request()))
        goal = sent[0]
        self.assertEqual((goal.map_id, goal.map_version, goal.asset_id, goal.mission_id), ("hall", 3, "LAD-001", "PATROL-1"))
        self.assertEqual((goal.x, goal.y, goal.frame_id), (1.0, 2.0, "map"))
        self.assertAlmostEqual(goal.yaw, 3.5 - 2 * 3.141592653589793)
        self.assertIn("front view of LAD-001", goal.reason)

    def test_capture_only_once_settled_at_the_view(self):
        for status, settled in (("REACHED", False), ("FAILED", True), ("REJECTED", False)):
            navigator, _ = self.navigator(lambda goal: NavigationResult(goal.goal_id, status, "", 1.0,
                                                                        capture_ready=settled))
            self.assertFalse(navigator.go_to(request()), status)
        navigator, _ = self.navigator(lambda goal: None)
        self.assertFalse(navigator.go_to(request()))
        self.assertEqual(navigator.results, [None])


if __name__ == "__main__":
    unittest.main()
