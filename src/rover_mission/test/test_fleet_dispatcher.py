"""Unit tests for multi-robot fleet task assignment, control, and safety separation."""

import math
from pathlib import Path
import sys
import unittest

_PKG_ROOT = Path(__file__).resolve().parents[1]
if str(_PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(_PKG_ROOT))

from rover_mission.fleet_dispatcher import (  # noqa: E402
    FleetTask,
    apply_separation_guard,
    assign_closest_rover,
    check_inter_robot_separation,
    compute_goal_twist,
    min_pair_separation,
    odom_to_world,
    parse_fleet_task,
    parse_rover_spawns,
    resolve_goal,
    world_to_odom,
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

    def test_parse_fleet_task_formats(self):
        tasks = parse_fleet_task('{"tasks": [{"x": 1, "y": 2}, {"id": "pin", "x": 3, "y": 4, "rover": "rover_2", "frame": "local"}]}')
        self.assertEqual(len(tasks), 2)
        self.assertEqual(tasks[0], FleetTask('task_1', 1.0, 2.0, 'world', None))
        self.assertEqual(tasks[1], FleetTask('pin', 3.0, 4.0, 'local', 'rover_2'))
        self.assertEqual(parse_fleet_task('[{"x": 0, "y": 0}]')[0].task_id, 'task_1')
        self.assertEqual(parse_fleet_task('{"x": 5.5, "y": -2.5}')[0].task_id, 'task_1')
        with self.assertRaises(ValueError):
            parse_fleet_task('[]')
        with self.assertRaises(ValueError):
            parse_fleet_task('{"tasks": [{"x": 1}]}')
        with self.assertRaises(ValueError):
            parse_fleet_task('{"x": 1, "y": 2, "frame": "mars"}')

    def test_parse_rover_spawns(self):
        spawns = parse_rover_spawns(['rover_1:-6.5,-4.5,0.0', 'rover_2:6.5,5.0,3.14159'])
        self.assertEqual(spawns['rover_1'], (-6.5, -4.5, 0.0))
        self.assertAlmostEqual(spawns['rover_2'][2], 3.14159)
        with self.assertRaises(ValueError):
            parse_rover_spawns(['rover_1:1,2'])

    def test_odom_world_roundtrip_rotated_spawn(self):
        spawn2 = (6.5, 5.0, math.pi)
        # rover_2 faces -x in world; moving +1 m in its odom frame moves -x in world
        world = odom_to_world(spawn2, (1.0, 0.0))
        self.assertAlmostEqual(world[0], 5.5, places=6)
        self.assertAlmostEqual(world[1], 5.0, places=6)
        back = world_to_odom(spawn2, world)
        self.assertAlmostEqual(back[0], 1.0, places=6)
        self.assertAlmostEqual(back[1], 0.0, places=6)

    def test_resolve_goal_local_and_world(self):
        spawn2 = (6.5, 5.0, math.pi)
        goal_odom, goal_world = resolve_goal(FleetTask('t', -3.0, 0.0, 'local', 'rover_2'), spawn2)
        self.assertEqual(goal_odom, (-3.0, 0.0))
        self.assertAlmostEqual(goal_world[0], 9.5, places=6)
        goal_odom, goal_world = resolve_goal(FleetTask('t', 0.0, 3.5, 'world'), (-6.5, -4.5, 0.0))
        self.assertEqual(goal_world, (0.0, 3.5))
        self.assertEqual(goal_odom, (6.5, 8.0))

    def test_compute_goal_twist(self):
        lin, ang, done = compute_goal_twist((0.0, 0.0), 0.0, (0.1, 0.05))
        self.assertTrue(done)
        self.assertEqual((lin, ang), (0.0, 0.0))
        # Goal behind: rotate in place (either direction), no forward motion
        lin, ang, done = compute_goal_twist((0.0, 0.0), 0.0, (-2.0, 0.0))
        self.assertFalse(done)
        self.assertEqual(lin, 0.0)
        self.assertGreater(abs(ang), 0.5)
        # Goal ahead: forward motion with clamped speed
        lin, ang, done = compute_goal_twist((0.0, 0.0), 0.0, (5.0, 0.0), max_linear=0.35)
        self.assertFalse(done)
        self.assertAlmostEqual(lin, 0.35, places=6)
        self.assertAlmostEqual(ang, 0.0, places=6)
        # Heading error stays within [-pi, pi] wrap boundaries
        lin, ang, done = compute_goal_twist((0.0, 0.0), 3.10, (1.0, -0.05), align_threshold_rad=0.55)
        self.assertFalse(done)
        self.assertGreater(ang, 0.0)

    def test_separation_guard_zeroes_close_pair(self):
        cmds = {'rover_1': (0.3, 0.1), 'rover_2': (0.3, -0.1)}
        guarded, safe = apply_separation_guard(cmds, {'rover_1': (0.0, 0.0), 'rover_2': (0.5, 0.0)})
        self.assertFalse(safe)
        self.assertEqual(guarded['rover_1'], (0.0, 0.0))
        self.assertEqual(guarded['rover_2'], (0.0, 0.0))
        guarded, safe = apply_separation_guard(cmds, {'rover_1': (0.0, 0.0), 'rover_2': (2.0, 0.0)})
        self.assertTrue(safe)
        self.assertEqual(guarded, cmds)

    def test_min_pair_separation(self):
        self.assertIsNone(min_pair_separation({'rover_1': (0.0, 0.0)}))
        self.assertAlmostEqual(
            min_pair_separation({'rover_1': (0.0, 0.0), 'rover_2': (3.0, 4.0)}), 5.0
        )


if __name__ == '__main__':
    unittest.main()
