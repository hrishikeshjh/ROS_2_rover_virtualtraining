"""Multi-waypoint patrol controller using nav2_simple_commander with metrics export."""

import argparse
from datetime import datetime
from pathlib import Path
import sys
import time
from typing import Any, Dict, List, Tuple

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from nav_msgs.msg import Odometry, Path as NavPath
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
import yaml

from rover_mission.metrics_core import (
    MissionTracker,
    euclidean_distance_2d,
    yaw_to_quaternion,
)


def make_pose_stamped(
    stamp,
    frame_id: str,
    x: float,
    y: float,
    yaw: float,
) -> PoseStamped:
    """Create a planar PoseStamped message in frame_id."""
    qx, qy, qz, qw = yaw_to_quaternion(yaw)
    pose = PoseStamped()
    pose.header.frame_id = frame_id
    pose.header.stamp = stamp
    pose.pose.position.x = float(x)
    pose.pose.position.y = float(y)
    pose.pose.position.z = 0.0
    pose.pose.orientation.x = qx
    pose.pose.orientation.y = qy
    pose.pose.orientation.z = qz
    pose.pose.orientation.w = qw
    return pose


def load_mission_config(yaml_path: Path) -> Tuple[str, Dict[str, float], List[Dict[str, Any]]]:
    """Load frame_id, initial_pose, and waypoints list from YAML."""
    data = yaml.safe_load(Path(yaml_path).read_text(encoding='utf-8'))
    if not isinstance(data, dict) or 'waypoints' not in data:
        raise ValueError(f'Invalid waypoints YAML: {yaml_path}')
    frame_id = str(data.get('frame_id', 'map'))
    initial_pose = data.get('initial_pose', {'x': 0.0, 'y': 0.0, 'yaw': 0.0})
    waypoints = list(data['waypoints'])
    if not waypoints:
        raise ValueError('Waypoints list is empty.')
    return frame_id, initial_pose, waypoints


class MissionTelemetryNode(Node):
    """Lightweight subscriber feeding live odom/plan/scan into MissionTracker."""

    def __init__(self, tracker: MissionTracker) -> None:
        super().__init__('rover_mission_telemetry')
        if not self.has_parameter('use_sim_time'):
            self.declare_parameter('use_sim_time', True)
        self.tracker = tracker
        self.last_xy: Tuple[float, float] = (0.0, 0.0)
        self.create_subscription(Odometry, '/odometry/filtered', self._odom_cb, 20)
        self.create_subscription(NavPath, '/plan', self._plan_cb, 10)
        self.create_subscription(LaserScan, '/scan', self._scan_cb, qos_profile_sensor_data)

    def _odom_cb(self, msg: Odometry) -> None:
        pos = msg.pose.pose.position
        self.last_xy = (float(pos.x), float(pos.y))
        self.tracker.record_odom(pos.x, pos.y)

    def _plan_cb(self, msg: NavPath) -> None:
        points = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]
        self.tracker.record_plan(points)

    def _scan_cb(self, msg: LaserScan) -> None:
        self.tracker.record_scan(
            msg.ranges,
            range_min=msg.range_min,
            range_max=msg.range_max,
        )


def parse_args(argv: List[str]) -> argparse.Namespace:
    default_waypoints = (
        Path(get_package_share_directory('rover_mission')) / 'config' / 'waypoints.yaml'
    )
    parser = argparse.ArgumentParser(
        description='Run multi-waypoint patrol mission using Nav2 BasicNavigator.'
    )
    parser.add_argument(
        '--waypoints',
        type=Path,
        default=default_waypoints,
        help='Path to waypoints YAML file.',
    )
    parser.add_argument(
        '--laps',
        type=int,
        default=1,
        help='Number of patrol laps (0 runs continuously until Ctrl+C).',
    )
    parser.add_argument(
        '--retries',
        type=int,
        default=1,
        help='Number of retries per failed waypoint before skipping.',
    )
    parser.add_argument(
        '--skip-initial-pose',
        action='store_true',
        help='Do not publish an initial pose estimate before waiting for Nav2.',
    )
    parser.add_argument(
        '--keep-nav2-active',
        action='store_true',
        help='Do not call lifecycleShutdown() when patrol exits (avoids stalling shared stacks).',
    )
    parser.add_argument(
        '--use-sim-time',
        action=argparse.BooleanOptionalAction,
        default=True,
        help='Use simulation (/clock) time (default: true; pass --no-use-sim-time for hardware).',
    )
    parser.add_argument(
        '--output-prefix',
        type=Path,
        default=None,
        help='Prefix for exported JSON/CSV metrics files.',
    )
    return parser.parse_args(argv)


def _format_result_reason(result: TaskResult) -> str:
    if result == TaskResult.SUCCEEDED:
        return 'succeeded'
    if result == TaskResult.CANCELED:
        return 'canceled'
    if result == TaskResult.FAILED:
        return 'failed'
    return 'unknown'


def main(argv=None) -> int:
    raw_args = sys.argv[1:] if argv is None else argv
    ros_args = rclpy.utilities.remove_ros_args(args=raw_args)
    args = parse_args(ros_args)

    frame_id, initial_pose, waypoints = load_mission_config(args.waypoints)
    stamp = datetime.now().strftime('%Y%m%d_%H%M%S')
    output_prefix = args.output_prefix or Path(f'mission_metrics_{stamp}')

    rclpy.init(args=raw_args)
    navigator = BasicNavigator()
    navigator.set_parameters([
        rclpy.parameter.Parameter('use_sim_time', rclpy.Parameter.Type.BOOL, args.use_sim_time)
    ])

    tracker = MissionTracker()
    telemetry = MissionTelemetryNode(tracker)
    telemetry.set_parameters([
        rclpy.parameter.Parameter('use_sim_time', rclpy.Parameter.Type.BOOL, args.use_sim_time)
    ])
    executor = SingleThreadedExecutor()
    executor.add_node(telemetry)

    def pump_telemetry() -> None:
        executor.spin_once(timeout_sec=0.05)

    try:
        if not args.skip_initial_pose:
            init_msg = make_pose_stamped(
                navigator.get_clock().now().to_msg(),
                frame_id,
                initial_pose['x'],
                initial_pose['y'],
                initial_pose.get('yaw', 0.0),
            )
            navigator.setInitialPose(init_msg)
            navigator.get_logger().info(
                f"Initial pose set to ({initial_pose['x']:.2f}, {initial_pose['y']:.2f}) in {frame_id}"
            )

        navigator.waitUntilNav2Active()
        navigator.get_logger().info(
            f'Nav2 active. Starting patrol: {len(waypoints)} waypoints, laps={args.laps or "infinite"}'
        )

        lap = 0
        while args.laps == 0 or lap < args.laps:
            lap += 1
            for wp in waypoints:
                name = f"lap{lap}_{wp.get('name', 'waypoint')}"
                goal_x = float(wp['x'])
                goal_y = float(wp['y'])
                goal_yaw = float(wp.get('yaw', 0.0))

                pump_telemetry()
                straight_line = euclidean_distance_2d(telemetry.last_xy, (goal_x, goal_y))
                tracker.start_goal()
                start_t = time.monotonic()

                succeeded = False
                reason = 'failed'
                attempts = 0
                max_attempts = max(1, args.retries + 1)

                while attempts < max_attempts and not succeeded:
                    attempts += 1
                    goal_pose = make_pose_stamped(
                        navigator.get_clock().now().to_msg(),
                        frame_id,
                        goal_x,
                        goal_y,
                        goal_yaw,
                    )
                    navigator.get_logger().info(
                        f'Navigating to {name} ({goal_x:.2f}, {goal_y:.2f}, yaw={goal_yaw:.2f}) '
                        f'[attempt {attempts}/{max_attempts}]'
                    )
                    navigator.goToPose(goal_pose)

                    while not navigator.isTaskComplete():
                        pump_telemetry()

                    result = navigator.getResult()
                    reason = _format_result_reason(result)
                    succeeded = result == TaskResult.SUCCEEDED
                    if not succeeded:
                        navigator.get_logger().warn(f'Goal {name} {reason} on attempt {attempts}.')

                elapsed = time.monotonic() - start_t
                record = tracker.finish_goal(
                    name=name,
                    succeeded=succeeded,
                    elapsed_s=elapsed,
                    straight_line_m=straight_line,
                    attempts=attempts,
                    reason=reason,
                )
                navigator.get_logger().info(
                    f"Completed {name}: {record.reason} in {record.elapsed_s:.1f}s "
                    f"(dist={record.actual_distance_m:.2f} m)"
                )

    except KeyboardInterrupt:
        navigator.get_logger().info('Patrol interrupted by user; canceling active Nav2 task.')
        navigator.cancelTask()
    finally:
        summary = tracker.summary()
        json_path = tracker.export_json(output_prefix.with_suffix('.json'))
        csv_path = tracker.export_csv(output_prefix.with_suffix('.csv'))
        navigator.get_logger().info(
            f"Mission summary: {summary['goals_succeeded']}/{summary['goals_attempted']} goals "
            f"({summary['success_rate'] * 100:.1f}%), dist={summary['total_distance_m']} m, "
            f"eff={summary['path_efficiency']}, min_clearance={summary['min_clearance_m']} m"
        )
        navigator.get_logger().info(f'Exported metrics to {json_path} and {csv_path}')
        executor.remove_node(telemetry)
        telemetry.destroy_node()
        if not args.keep_nav2_active:
            navigator.lifecycleShutdown()
        if rclpy.ok():
            rclpy.shutdown()

    return 0


if __name__ == '__main__':
    raise SystemExit(main())
