"""Autonomous frontier-based exploration node for unknown indoor environments."""

import argparse
import math
from pathlib import Path
import subprocess
import sys
import time
from typing import List, Optional, Tuple

from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from nav_msgs.msg import OccupancyGrid, Odometry
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from rover_mission.frontier_core import find_frontiers, select_best_frontier
from rover_mission.metrics_core import yaw_to_quaternion


class FrontierObserver(Node):
    """Caches the latest /map occupancy grid and /odometry/filtered pose."""

    def __init__(self) -> None:
        super().__init__('frontier_observer')
        if not self.has_parameter('use_sim_time'):
            self.declare_parameter('use_sim_time', True)
        self.map_msg: Optional[OccupancyGrid] = None
        self.robot_xy: Tuple[float, float] = (0.0, 0.0)
        map_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.create_subscription(OccupancyGrid, '/map', self._map_cb, map_qos)
        self.create_subscription(Odometry, '/odometry/filtered', self._odom_cb, 10)

    def _map_cb(self, msg: OccupancyGrid) -> None:
        self.map_msg = msg

    def _odom_cb(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        self.robot_xy = (float(p.x), float(p.y))


def _make_goal(stamp, frame_id: str, x: float, y: float, yaw: float) -> PoseStamped:
    pose = PoseStamped()
    pose.header.frame_id = frame_id
    pose.header.stamp = stamp
    pose.pose.position.x = float(x)
    pose.pose.position.y = float(y)
    qx, qy, qz, qw = yaw_to_quaternion(yaw)
    pose.pose.orientation.x = qx
    pose.pose.orientation.y = qy
    pose.pose.orientation.z = qz
    pose.pose.orientation.w = qw
    return pose


def parse_args(argv: List[str]) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description='Autonomous frontier explorer for slam_toolbox + Nav2.')
    parser.add_argument('--max-goals', type=int, default=18, help='Maximum frontier goals to visit.')
    parser.add_argument('--min-cells', type=int, default=6, help='Minimum cells per frontier cluster.')
    parser.add_argument('--goal-timeout', type=float, default=35.0, help='Per-frontier timeout (s).')
    parser.add_argument('--save-map', type=Path, default=None, help='Optional output prefix for map_saver_cli.')
    parser.add_argument('--use-sim-time', action=argparse.BooleanOptionalAction, default=True)
    return parser.parse_args(argv)


def main(argv=None) -> int:
    raw_args = sys.argv[1:] if argv is None else argv
    args = parse_args(rclpy.utilities.remove_ros_args(args=raw_args))

    rclpy.init(args=raw_args)
    nav = BasicNavigator()
    nav.set_parameters([rclpy.parameter.Parameter('use_sim_time', rclpy.Parameter.Type.BOOL, args.use_sim_time)])
    obs = FrontierObserver()
    obs.set_parameters([rclpy.parameter.Parameter('use_sim_time', rclpy.Parameter.Type.BOOL, args.use_sim_time)])
    executor = SingleThreadedExecutor()
    executor.add_node(obs)

    def spin_wait(dur: float) -> None:
        end = time.monotonic() + dur
        while time.monotonic() < end:
            executor.spin_once(timeout_sec=0.05)

    try:
        nav.get_logger().info('Waiting for initial /map and Nav2 navigation server...')
        t0 = time.monotonic()
        while obs.map_msg is None and time.monotonic() - t0 < 25.0:
            executor.spin_once(timeout_sec=0.1)
        if obs.map_msg is None:
            nav.get_logger().error('No /map received; aborting frontier exploration.')
            return 1

        blacklisted: List[Tuple[float, float]] = []
        visited = 0
        succeeded = 0

        for step in range(1, args.max_goals + 1):
            spin_wait(0.4)
            m = obs.map_msg
            frontiers = find_frontiers(
                list(m.data),
                m.info.width,
                m.info.height,
                m.info.resolution,
                m.info.origin.position.x,
                m.info.origin.position.y,
                min_cells=args.min_cells,
            )
            target = select_best_frontier(frontiers, obs.robot_xy, blacklisted)
            if target is None:
                nav.get_logger().info(f'Exploration complete! No remaining reachable frontiers ({step - 1} steps).')
                break

            fx, fy, fsize = target
            yaw = math.atan2(fy - obs.robot_xy[1], fx - obs.robot_xy[0])
            nav.get_logger().info(
                f'[Frontier {step}/{args.max_goals}] ({fx:.2f}, {fy:.2f}) size={fsize} cells | '
                f'candidates={len(frontiers)}'
            )
            nav.goToPose(_make_goal(nav.get_clock().now().to_msg(), m.header.frame_id or 'map', fx, fy, yaw))
            visited += 1
            start_t = time.monotonic()
            timed_out = False
            while not nav.isTaskComplete():
                executor.spin_once(timeout_sec=0.1)
                if time.monotonic() - start_t > args.goal_timeout:
                    nav.cancelTask()
                    timed_out = True
                    break

            res = nav.getResult()
            if not timed_out and res == TaskResult.SUCCEEDED:
                succeeded += 1
                nav.get_logger().info(f'Reached frontier ({fx:.2f}, {fy:.2f}).')
            else:
                blacklisted.append((fx, fy))
                nav.get_logger().warn(f'Blacklisting frontier ({fx:.2f}, {fy:.2f}) (timed_out={timed_out}, res={res}).')

        nav.get_logger().info(f'Frontier summary: {succeeded}/{visited} reached, {len(blacklisted)} blacklisted.')

        if args.save_map is not None:
            args.save_map.parent.mkdir(parents=True, exist_ok=True)
            res = subprocess.run(
                ['ros2', 'run', 'nav2_map_server', 'map_saver_cli', '-f', str(args.save_map),
                 '--ros-args', '-p', f'use_sim_time:={str(args.use_sim_time).lower()}'],
                capture_output=True, text=True, timeout=30,
            )
            nav.get_logger().info(f'map_saver_cli exit={res.returncode}: {args.save_map}')
            if res.returncode != 0:
                nav.get_logger().error(res.stderr)
    except KeyboardInterrupt:
        nav.cancelTask()
    finally:
        executor.remove_node(obs)
        obs.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
