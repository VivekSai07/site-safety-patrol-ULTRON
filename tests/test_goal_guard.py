"""Real-robot goal safety (src/ultron/dashboard/goal_guard.py): the goal cell check and the localization gate."""
from types import SimpleNamespace
import math
import unittest

import numpy as np

from ultron.dashboard.goal_guard import LocalizationGate, goal_cell_problem, scan_endpoints


def room(size=60, res=0.05):
    """A square room: free inside, walls (100) on the border, unknown (-1) outside a margin."""
    cells = np.full((size, size), -1, dtype=np.int16)
    cells[5:-5, 5:-5] = 0
    cells[5, 5:-5] = cells[-6, 5:-5] = cells[5:-5, 5] = cells[5:-5, -6] = 100
    return cells, res, (0.0, 0.0)


def grid_msg(cells, res, origin):
    h, w = cells.shape
    info = SimpleNamespace(width=w, height=h, resolution=res, origin=SimpleNamespace(
        position=SimpleNamespace(x=origin[0], y=origin[1], z=0.0),
        orientation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0)))
    return SimpleNamespace(header=SimpleNamespace(frame_id='map'), info=info, data=cells.ravel().tolist())


class GoalCellTest(unittest.TestCase):
    def test_free_centre_is_accepted(self):
        cells, res, origin = room()
        self.assertIsNone(goal_cell_problem(cells, res, origin, 1.5, 1.5, 0.6))

    def test_rejections(self):
        cells, res, origin = room()
        cases = {(100.0, 100.0): 'outside the map', (-0.1, 1.5): 'outside the map', (0.1, 0.1): 'unknown',
                 (0.27, 1.5): 'occupied', (0.6, 1.5): 'obstacle within', (math.nan, 1.0): 'not a finite'}
        for (x, y), expected in cases.items():
            with self.subTest(x=x, y=y):
                self.assertIn(expected, goal_cell_problem(cells, res, origin, x, y, 0.6))

    def test_no_map_is_a_rejection_and_zero_clearance_checks_only_the_cell(self):
        cells, res, origin = room()
        self.assertEqual(goal_cell_problem(None, res, origin, 1.0, 1.0, 0.6), 'no map yet')
        self.assertIsNone(goal_cell_problem(cells, res, origin, 0.35, 1.5, 0.0))


class LocalizationGateTest(unittest.TestCase):
    def setUp(self):
        cells, res, origin = room()
        self.gate = LocalizationGate()
        self.gate.update_map(grid_msg(cells, res, origin))
        # a 360-degree scan from the room centre (1.5, 1.5) to walls 1.2 m away (square room: ranges by angle)
        angles = np.linspace(-math.pi, math.pi, 360, endpoint=False)
        half = 1.5 - 0.275
        self.ranges = [half / max(abs(math.cos(a)), abs(math.sin(a))) for a in angles]
        self.points = scan_endpoints(self.ranges, -math.pi, 2 * math.pi / 360, 0.1, 10.0)

    def feed(self, t0, n, pose):
        for i in range(n):
            self.gate.update_scan(t0 + 0.1 * i, pose, self.points)
            self.gate.tick(t0 + 0.1 * i)

    def test_valid_only_after_consecutive_matching_scans(self):
        self.assertFalse(self.gate.ok()[0])
        self.feed(0.0, 4, (1.5, 1.5, 0.0))
        self.assertFalse(self.gate.ok()[0])
        self.feed(0.4, 2, (1.5, 1.5, 0.0))
        self.assertEqual(self.gate.ok(), (True, 'VALID'))

    def test_a_wrong_pose_is_not_valid(self):
        self.feed(0.0, 10, (1.5, 1.5, 0.0))
        self.feed(1.0, 10, (1.0, 1.9, 0.6))  # a jump, then a pose whose scan misses the walls
        self.assertFalse(self.gate.ok()[0])

    def test_stale_when_scans_stop(self):
        self.feed(0.0, 10, (1.5, 1.5, 0.0))
        self.assertTrue(self.gate.ok()[0])
        self.gate.tick(0.9 + 2.1)
        ok, why = self.gate.ok()
        self.assertFalse(ok)
        self.assertIn('STALE', why)

    def test_no_pose_or_no_map_is_never_valid(self):
        self.feed(0.0, 10, None)
        self.assertFalse(self.gate.ok()[0])
        gate = LocalizationGate()
        for i in range(10):
            gate.update_scan(0.1 * i, (1.5, 1.5, 0.0), self.points)
        self.assertFalse(gate.ok()[0])


if __name__ == '__main__':
    unittest.main()
