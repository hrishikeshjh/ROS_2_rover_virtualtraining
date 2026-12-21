"""Standalone ROS 2 node logging odometry, planned path, and scan clearance metrics."""

from datetime import datetime
from pathlib import Path
import time

from nav_msgs.msg import Odometry, Path as NavPath
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

from rover_mission.metrics_core import MissionTracker


class MetricsLoggerNode(Node):
    """Subscribes to /odometry/filtered, /plan, and /scan and exports JSON/CSV metrics."""

    def __init__(self) -> None:
        super().__init__('rover_metrics_logger')
        if not self.has_parameter('use_sim_time'):
            self.declare_parameter('use_sim_time', True)
        self.declare_parameter('output_prefix', '')
        self.declare_parameter('odom_topic', '/odometry/filtered')
        self.declare_parameter('plan_topic', '/plan')
        self.declare_parameter('scan_topic', '/scan')

        odom_topic = self.get_parameter('odom_topic').get_parameter_value().string_value
        plan_topic = self.get_parameter('plan_topic').get_parameter_value().string_value
        scan_topic = self.get_parameter('scan_topic').get_parameter_value().string_value
        configured_prefix = self.get_parameter('output_prefix').get_parameter_value().string_value
        if configured_prefix:
            self.output_prefix = Path(configured_prefix)
        else:
            stamp = datetime.now().strftime('%Y%m%d_%H%M%S')
            self.output_prefix = Path(f'mission_metrics_{stamp}')

        self.tracker = MissionTracker()
        self._start_wall = time.monotonic()

        self.create_subscription(Odometry, odom_topic, self._odom_cb, 20)
        self.create_subscription(NavPath, plan_topic, self._plan_cb, 10)
        self.create_subscription(LaserScan, scan_topic, self._scan_cb, qos_profile_sensor_data)
        self.create_timer(5.0, self._log_status)

        self.get_logger().info(
            f'Metrics logger active (odom={odom_topic}, plan={plan_topic}, scan={scan_topic})'
        )

    def _odom_cb(self, msg: Odometry) -> None:
        pos = msg.pose.pose.position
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

    def _log_status(self) -> None:
        clearance = (
            f'{self.tracker.min_clearance_m:.2f} m'
            if self.tracker.min_clearance_m is not None
            else 'n/a'
        )
        self.get_logger().info(
            f'Distance: {self.tracker.total_distance_m:.2f} m | Min clearance: {clearance}'
        )

    def save_report(self) -> None:
        elapsed = time.monotonic() - self._start_wall
        self.tracker._total_elapsed_s = max(self.tracker._total_elapsed_s, elapsed)
        json_path = self.tracker.export_json(self.output_prefix.with_suffix('.json'))
        csv_path = self.tracker.export_csv(self.output_prefix.with_suffix('.csv'))
        self.get_logger().info(f'Saved metrics to {json_path} and {csv_path}')


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MetricsLoggerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.save_report()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
