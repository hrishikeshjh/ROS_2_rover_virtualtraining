"""Unit tests for multi-robot fleet task assignment and safety separation."""

from pathlib import Path
import sys
import unittest

_PKG_ROOT = Path(__file__).resolve().parents[1]
if str(_PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(_PKG_ROOT))

from rover_mission.fleet_dispatcher import (  # noqa: E402
    assign_closest_rover,
    check_inter_robot_separation,
)


class TestFleetDispatcher(unittest.TestCase):
    def test_assign_closest_idle_rover(self):
        pos = {'rover_1': (-6.5, -4.5), 'rover_2': (6.5, 5.0)}
        self.assertEqual(assign_closest_rover(pos, [], (5.0, 4.0)), 'rover_2')
        self.assertEqual(assign_closest_rover(pos, ['rover_2'], (5.0, 4.0)), 'rover_1')
        self.assertIsNone(assign_closest_rover(pos, ['rover_1', 'rover_2'], (0.0, 0.0)))

    def test_separation_guard(self):
        self.assertTrue(check_inter_robot_separation((0.0, 0.0), (1.2, 0.0), min_separation_m=0.85))
        self.assertFalse(check_inter_robot_separation((0.0, 0.0), (0.5, 0.2), min_separation_m=0.85))


if __name__ == '__main__':
    unittest.main()
