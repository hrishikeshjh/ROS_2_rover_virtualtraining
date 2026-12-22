"""Unit tests for frontier exploration, battery docking, and person safety logic."""

from pathlib import Path
import sys
import unittest

_PKG_ROOT = Path(__file__).resolve().parents[1]
if str(_PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(_PKG_ROOT))

from rover_mission.frontier_core import (  # noqa: E402
    battery_should_dock,
    compute_person_safety_factor,
    find_frontiers,
    select_best_frontier,
)


class TestAutonomyModules(unittest.TestCase):
    def test_find_and_select_frontiers(self):
        # 20x20 grid: left half free (0), right half unknown (-1), top border occupied (100)
        w, h = 20, 20
        grid = [-1] * (w * h)
        for gy in range(h):
            for gx in range(10):
                grid[gy * w + gx] = 0
        for gx in range(w):
            grid[gx] = 100
        frontiers = find_frontiers(grid, w, h, resolution=0.1, origin_x=0.0, origin_y=0.0, min_cells=4, obstacle_clearance_cells=2)
        self.assertEqual(len(frontiers), 1)
        fx, fy, size = frontiers[0]
        self.assertGreaterEqual(size, 10)
        self.assertAlmostEqual(fx, 0.95, delta=0.15)
        self.assertGreater(fy, 0.25)

        chosen = select_best_frontier(frontiers, robot_xy=(0.2, 0.2))
        self.assertIsNotNone(chosen)
        # Blacklisting excludes it
        self.assertIsNone(select_best_frontier(frontiers, robot_xy=(0.2, 0.2), blacklisted=[(fx, fy)], blacklist_radius=0.5))

    def test_battery_dock_threshold(self):
        self.assertFalse(battery_should_dock(0.85, 0.20))
        self.assertTrue(battery_should_dock(0.20, 0.20))
        self.assertTrue(battery_should_dock(0.05, 0.20))
        self.assertFalse(battery_should_dock(float('nan'), 0.20))
        self.assertFalse(battery_should_dock(-0.1, 0.20))

    def test_person_safety_factor(self):
        self.assertAlmostEqual(compute_person_safety_factor(None), 1.0)
        self.assertAlmostEqual(compute_person_safety_factor(3.0, 0.55, 1.80), 1.0)
        self.assertAlmostEqual(compute_person_safety_factor(0.40, 0.55, 1.80), 0.0)
        mid = compute_person_safety_factor(1.175, 0.55, 1.80)
        self.assertAlmostEqual(mid, 0.5, places=3)


if __name__ == '__main__':
    unittest.main()
