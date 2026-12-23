"""Battery monitor and autonomous return-to-dock manager."""

import argparse
import sys
import time
from typing import List, Optional

from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from sensor_msgs.msg import BatteryState
from std_msgs.msg import String

from rover_mission.frontier_core import battery_should_dock
from rover_mission.metrics_core import yaw_to_quaternion


class BatteryStateObserver(Node):
    """Monitors /battery_state and publishes docking status transitions."""

    def __init__(self) -> None:
        super().__init__('battery_dock_observer')
        if not self.has_parameter('use_sim_time'):
            self.declare_parameter('use_sim_time', True)
        self.soc: Optional[float] = None
        self.voltage: Optional[float] = None
        self.create_subscription(BatteryState, '/battery_state', self._bat_cb, 10)
        self.status_pub = self.create_publisher(String, '/dock_status', 10)

    def _bat_cb(self, msg: BatteryState) -> None:
        # Prefer charge / capacity when finite and valid to avoid negative/scaled percentage quirks.
        cap = float(msg.capacity)
        chg = float(msg.charge)
        if cap > 0.0 and 0.0 <= chg <= cap * 1.05:
            pct = min(1.0, max(0.0, chg / cap))
        else:
            pct = float(msg.percentage)
            if pct > 1.0:
                pct /= 100.0
            pct = min(1.0, max(0.0, pct))
        self.soc = pct
        self.voltage = float(msg.voltage)

    def publish_status(self, state: str) -> None:
        out = String()
        out.data = state
        self.status_pub.publish(out)


def parse_args(argv: List[str]) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description='Monitor /battery_state and return to charging dock when low.')
    parser.add_argument('--low-threshold', type=float, default=0.20, help='SOC fraction trigger (0.0-1.0).')
    # Charging dock tower front sits at gz (-5.76, -2.50) ~= map (-1.56, 0.0).
    # Stand off 0.51 m east of tower face (outside inflation_radius=0.45 m) for clean Nav2 arrival.
    parser.add_argument('--dock-x', type=float, default=-1.05, help='Dock pose X in map frame.')
    parser.add_argument('--dock-y', type=float, default=0.0, help='Dock pose Y in map frame.')
    parser.add_argument('--dock-yaw', type=float, default=3.14159, help='Dock pose yaw in map frame (rad).')
    parser.add_argument('--timeout', type=float, default=45.0, help='Max wait for battery reading (s).')
    parser.add_argument('--use-sim-time', action=argparse.BooleanOptionalAction, default=True)
    return parser.parse_args(argv)


def main(argv=None) -> int:
    raw_args = sys.argv[1:] if argv is None else argv
    args = parse_args(rclpy.utilities.remove_ros_args(args=raw_args))

    rclpy.init(args=raw_args)
    nav = BasicNavigator()
    nav.set_parameters([rclpy.parameter.Parameter('use_sim_time', rclpy.Parameter.Type.BOOL, args.use_sim_time)])
    obs = BatteryStateObserver()
    obs.set_parameters([rclpy.parameter.Parameter('use_sim_time', rclpy.Parameter.Type.BOOL, args.use_sim_time)])
    ex = SingleThreadedExecutor()
    ex.add_node(obs)

    docked = False
    try:
        obs.publish_status('MONITORING')
        obs.get_logger().info(
            f'Monitoring /battery_state (auto-dock threshold={args.low_threshold*100:.0f}%, '
            f'dock=({args.dock_x:.2f}, {args.dock_y:.2f}))'
        )
        t_start = time.monotonic()
        while rclpy.ok() and not docked:
            ex.spin_once(timeout_sec=0.1)
            if obs.soc is None:
                if time.monotonic() - t_start > args.timeout:
                    obs.get_logger().error('Timed out waiting for /battery_state.')
                    return 1
                continue
            if battery_should_dock(obs.soc, args.low_threshold):
                obs.publish_status('RETURNING_TO_DOCK')
                obs.get_logger().warn(
                    f'Low battery ({obs.soc*100:.1f}%, {obs.voltage:.2f} V) — returning to charging dock!'
                )
                nav.waitUntilNav2Active()
                goal = PoseStamped()
                goal.header.frame_id = 'map'
                goal.header.stamp = nav.get_clock().now().to_msg()
                goal.pose.position.x = args.dock_x
                goal.pose.position.y = args.dock_y
                qx, qy, qz, qw = yaw_to_quaternion(args.dock_yaw)
                goal.pose.orientation.x, goal.pose.orientation.y = qx, qy
                goal.pose.orientation.z, goal.pose.orientation.w = qz, qw
                nav.goToPose(goal)
                while not nav.isTaskComplete():
                    ex.spin_once(timeout_sec=0.1)
                if nav.getResult() == TaskResult.SUCCEEDED:
                    obs.publish_status('DOCKED_CHARGING')
                    obs.get_logger().info('Arrived at charging dock! Status: DOCKED_CHARGING.')
                    docked = True
                else:
                    obs.publish_status('DOCK_FAILED')
                    obs.get_logger().error('Failed to reach charging dock.')
                    return 2
    except KeyboardInterrupt:
        nav.cancelTask()
    finally:
        ex.remove_node(obs)
        obs.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
