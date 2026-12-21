"""Unit tests for rover_mission metrics and geometry helpers."""

import json
import math
from pathlib import Path
import sys
import tempfile
import unittest

# Allow direct execution even without colcon overlay sourced.
_PKG_ROOT = Path(__file__).resolve().parents[1]
if str(_PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(_PKG_ROOT))

from rover_mission.metrics_core import (  # noqa: E402
    MissionTracker,
    compute_min_clearance,
    compute_path_efficiency,
    compute_path_length,
    euclidean_distance_2d,
    yaw_to_quaternion,
)


class TestMissionMetrics(unittest.TestCase):
    def test_yaw_to_quaternion_cardinals(self):
        qx, qy, qz, qw = yaw_to_quaternion(0.0)
        self.assertAlmostEqual(qx, 0.0)
        self.assertAlmostEqual(qy, 0.0)
        self.assertAlmostEqual(qz, 0.0)
        self.assertAlmostEqual(qw, 1.0)

        _, _, qz90, qw90 = yaw_to_quaternion(math.pi / 2.0)
        self.assertAlmostEqual(qz90, math.sqrt(0.5), places=6)
        self.assertAlmostEqual(qw90, math.sqrt(0.5), places=6)

        _, _, qz180, qw180 = yaw_to_quaternion(math.pi)
        self.assertAlmostEqual(abs(qz180), 1.0, places=6)
        self.assertAlmostEqual(qw180, 0.0, places=6)

    def test_euclidean_distance_and_path_length(self):
        self.assertAlmostEqual(euclidean_distance_2d((0.0, 0.0), (3.0, 4.0)), 5.0)
        self.assertAlmostEqual(compute_path_length([]), 0.0)
        self.assertAlmostEqual(compute_path_length([(1.0, 2.0)]), 0.0)
        self.assertAlmostEqual(
            compute_path_length([(0.0, 0.0), (3.0, 0.0), (3.0, 4.0)]),
            7.0,
        )

    def test_min_clearance_filters_invalid_and_out_of_bounds(self):
        ranges = [
            float('inf'),
            float('-inf'),
            float('nan'),
            0.05,   # below range_min
            0.15,   # equal to range_min (excluded)
            1.42,
            0.68,
            12.0,   # equal to range_max (excluded)
            15.0,   # above range_max
        ]
        self.assertAlmostEqual(
            compute_min_clearance(ranges, range_min=0.15, range_max=12.0),
            0.68,
        )
        self.assertIsNone(
            compute_min_clearance([float('inf'), float('nan'), 0.1, 13.0], 0.15, 12.0)
        )

    def test_path_efficiency_ratio(self):
        self.assertAlmostEqual(compute_path_efficiency(11.0, 10.0), 1.1)
        self.assertIsNone(compute_path_efficiency(5.0, 0.0))
        self.assertIsNone(compute_path_efficiency(5.0, float('nan')))
        self.assertIsNone(compute_path_efficiency(-1.0, 5.0))

    def test_mission_tracker_summary_and_exports(self):
        tracker = MissionTracker()

        # Goal 1: straight 4 m planned, 4.4 m actual, min clearance 0.55 m
        tracker.record_odom(0.0, 0.0)
        tracker.start_goal()
        tracker.record_plan([(0.0, 0.0), (4.0, 0.0)])
        tracker.record_scan([float('inf'), 0.80, 0.55, 2.0], range_min=0.15, range_max=12.0)
        tracker.record_odom(2.0, 0.6)
        tracker.record_odom(4.0, 0.0)
        g1 = tracker.finish_goal('lap1_kitchen', True, 12.5, straight_line_m=4.0, reason='succeeded')
        self.assertTrue(g1.succeeded)
        self.assertAlmostEqual(g1.min_clearance_m, 0.55)

        # Goal 2: failed attempt after 1 m detour (also receives a short stale tail plan first)
        tracker.start_goal()
        tracker.record_plan([(3.9, 0.0), (4.0, 0.0)])  # stale tail from Goal 1 (0.1 m)
        tracker.record_plan([(4.0, 0.0), (4.0, 2.0)])  # real Goal 2 plan (2.0 m)
        tracker.record_scan([0.32, float('nan')], range_min=0.15, range_max=12.0)
        tracker.record_odom(4.0, 1.0)
        tracker.finish_goal('lap1_study', False, 8.0, straight_line_m=2.0, attempts=2, reason='failed')

        summary = tracker.summary()
        self.assertEqual(summary['goals_attempted'], 2)
        self.assertEqual(summary['goals_succeeded'], 1)
        self.assertAlmostEqual(summary['success_rate'], 0.5)
        self.assertAlmostEqual(summary['min_clearance_m'], 0.32)
        self.assertAlmostEqual(summary['total_planned_distance_m'], 6.0)
        self.assertAlmostEqual(summary['total_elapsed_s'], 20.5)
        self.assertGreater(summary['total_distance_m'], 5.0)
        self.assertIsNotNone(summary['path_efficiency'])

        with tempfile.TemporaryDirectory() as tmpdir:
            json_path = tracker.export_json(Path(tmpdir) / 'out.json')
            csv_path = tracker.export_csv(Path(tmpdir) / 'out.csv')

            loaded = json.loads(json_path.read_text(encoding='utf-8'))
            self.assertEqual(loaded['goals_attempted'], 2)
            self.assertEqual(len(loaded['goals']), 2)

            csv_lines = csv_path.read_text(encoding='utf-8').strip().splitlines()
            self.assertEqual(len(csv_lines), 3)  # header + 2 goal rows


if __name__ == '__main__':
    unittest.main()
