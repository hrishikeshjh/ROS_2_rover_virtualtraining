#!/usr/bin/env python3
"""Relay between the v4 autonomy topics and ros2_control diff_drive_controller.

When ``use_ros2_control:=true``, Gazebo's DiffDrive plugin is replaced by
``gz_ros2_control`` + ``diff_drive_controller``. The controller lives in the
controller_manager namespace and exposes ``~/cmd_vel`` and ``~/odom``, while the
rest of the stack (Nav2, EKF, teleop, live checks) uses ``/cmd_vel`` and
``/odom``. This node bridges the two without changing any Nav2 config.
"""

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from geometry_msgs.msg import Twist, TwistStamped
from nav_msgs.msg import Odometry


class ControllerRelay(Node):
    def __init__(self) -> None:
        super().__init__('controller_relay')
        self.declare_parameter('cmd_vel_in', '/cmd_vel')
        self.declare_parameter('cmd_vel_out', '/diff_drive_controller/cmd_vel')
        self.declare_parameter('odom_in', '/diff_drive_controller/odom')
        self.declare_parameter('odom_out', '/odom')

        cmd_in = self.get_parameter('cmd_vel_in').value
        cmd_out = self.get_parameter('cmd_vel_out').value
        odom_in = self.get_parameter('odom_in').value
        odom_out = self.get_parameter('odom_out').value

        self._cmd_pub = self.create_publisher(TwistStamped, cmd_out, 10)
        self._odom_pub = self.create_publisher(Odometry, odom_out, 10)
        self.create_subscription(Twist, cmd_in, self._on_cmd, 10)
        self.create_subscription(Odometry, odom_in, self._on_odom, 10)
        self.get_logger().info(
            f'controller relay: {cmd_in} (Twist) -> {cmd_out} (TwistStamped), {odom_in} -> {odom_out}'
        )

    def _on_cmd(self, msg: Twist) -> None:
        # Current Jazzy ros2_controllers (>= 4.43) subscribe to ~/cmd_vel as TwistStamped.
        stamped = TwistStamped()
        stamped.header.stamp = self.get_clock().now().to_msg()
        stamped.header.frame_id = 'base_footprint'
        stamped.twist = msg
        self._cmd_pub.publish(stamped)

    def _on_odom(self, msg: Odometry) -> None:
        self._odom_pub.publish(msg)


def main() -> int:
    rclpy.init()
    node = ControllerRelay()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
