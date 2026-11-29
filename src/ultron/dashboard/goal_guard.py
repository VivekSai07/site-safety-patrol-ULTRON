"""Real-robot goal safety for scripts/dashboard_bridge.py. No ROS dependency.

Two checks before a dashboard goal reaches Nav2, and while it runs:
  - goal_cell_problem: the goal must lie on the map, on a known free cell, with no occupied cell within the
    robot's clearance. Nav2 would otherwise accept such a goal and fail only later (planner), after
    possibly driving towards it.
  - LocalizationGate: the scan-to-map match of ultron.autonomy.localization_state (the simulation's
    LocalizationMonitor), run on the real robot's /scan against the /map slam_toolbox publishes. The pose is
    VALID only after consecutive scans agree with the map; it turns STALE when scans or the pose stop, and
    DEGRADED / LOST when they stop matching. Goals are refused, and the running goal stopped, unless VALID.

The match score measures consistency with the map, not accuracy: a symmetric room can still produce a
confident wrong pose. It is a gate against dropouts and gross mislocalization, not a certificate.
"""
import math

import numpy as np

from ultron.autonomy.live_grid import LiveMapMatcher
from ultron.autonomy.localization_state import LocalizationMonitor

OCCUPIED = 65  # Nav2's occupied threshold (0.65) on the 0..100 scale

# Real-robot defaults. The ages allow the B2 recording's lidar gaps (up to 1.3 s between /scan_cloud
# messages on all_20261128_214907, plus processing); scores on that recording's own saved map were 0.9-0.98.
REAL_LOCALIZATION = dict(
    scan_age_limit_s=2.0, pose_age_limit_s=2.0, match_tolerance_m=0.15,
    score_valid_min=0.6, score_lost_max=0.35, valid_consecutive=5, recover_consecutive=10,
    lost_consecutive=5, degraded_timeout_s=3.0, jump_threshold_m=0.5, jump_threshold_rad=0.35)


def goal_cell_problem(cells, resolution, origin_xy, x, y, clearance_m):
    """None when (x, y) is a known free cell with no occupied cell within clearance_m, else the reason.

    cells: (height, width) array in OccupancyGrid order (row 0 at origin y), -1 unknown, 0..100."""
    if cells is None:
        return 'no map yet'
    if not (math.isfinite(x) and math.isfinite(y)):
        return 'goal is not a finite position'
    height, width = cells.shape
    col = math.floor((x - origin_xy[0]) / resolution)
    row = math.floor((y - origin_xy[1]) / resolution)
    if not (0 <= row < height and 0 <= col < width):
        return f'outside the map ({x:.2f}, {y:.2f})'
    value = int(cells[row, col])
    if value < 0:
        return 'unknown cell (not mapped)'
    if value >= OCCUPIED:
        return 'occupied cell'
    k = max(0, int(math.ceil(clearance_m / resolution)))
    r0, r1, c0, c1 = max(0, row - k), min(height, row + k + 1), max(0, col - k), min(width, col + k + 1)
    rows, cols = np.mgrid[r0:r1, c0:c1]
    near = (rows - row) ** 2 + (cols - col) ** 2 <= k * k
    if (cells[r0:r1, c0:c1][near] >= OCCUPIED).any():
        return f'obstacle within {clearance_m:.2f} m'
    return None


def scan_endpoints(ranges, angle_min, angle_increment, range_min, range_max, mount=(0.0, 0.0, 0.0)):
    """2D scan endpoints in the base frame; mount = (x, y, yaw) of the scan frame in the base frame."""
    r = np.asarray(ranges, dtype=float)
    a = angle_min + np.arange(len(r)) * angle_increment
    ok = np.isfinite(r) & (r >= range_min) & (r <= range_max)
    x, y, yaw = mount
    a = a[ok] + yaw
    return np.column_stack((x + r[ok] * np.cos(a), y + r[ok] * np.sin(a)))


class LocalizationGate:
    """LocalizationMonitor on the live /map. Feed it maps, scored scans and ticks; ask `ok()`."""

    def __init__(self, params=None, map_id='live', map_version=1):
        self.p = dict(REAL_LOCALIZATION, **(params or {}))
        self.monitor = LocalizationMonitor(self.p, map_id, map_version)
        self.matcher = None

    def update_map(self, grid_msg):
        try:
            self.matcher = LiveMapMatcher(grid_msg, self.p['match_tolerance_m'])
        except ValueError:  # an empty or rotated grid: keep scoring against the previous one, if any
            pass

    def update_scan(self, stamp, pose, endpoints_base):
        """One scan at `stamp` (s); pose = (x, y, yaw) of base_link in map at that stamp, or None."""
        if self.matcher is None:
            pose = None  # nothing to match against yet: counts as no pose
        return self.monitor.update_scan(stamp, pose, endpoints_base, self.matcher)

    def tick(self, now):
        return self.monitor.tick(now)

    @property
    def state(self):
        return self.monitor.state

    def ok(self):
        if self.monitor.state == 'VALID':
            return True, 'VALID'
        return False, f'{self.monitor.state}: {self.monitor.reason}'

    def snapshot(self, now):
        return self.monitor.snapshot(now)
