"""Kidnapped-robot AMCL covariance monitor and spin-in-place auto-recovery node."""

import math
import time
from typing import Sequence, Tuple

from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Empty


def covariance_metrics(cov: Sequence[float]) -> Tuple[float, float]:
    """Return planar position variance trace (xx + yy) and yaw variance."""
    if len(cov) < 36:
        return (0.0, 0.0)
    cov_xy = float(cov[0]) + float(cov[7])
    cov_yaw = float(cov[35])
    if not (math.isfinite(cov_xy) and math.isfinite(cov_yaw)):
        return (math.inf, math.inf)
    return (max(0.0, cov_xy), max(0.0, cov_yaw))


def is_covariance_spiked(
    cov_xy: float,
    cov_yaw: float,
    spike_xy_thresh: float = 0.45,
    spike_yaw_thresh: float = 0.35,
) -> bool:
    return cov_xy >= spike_xy_thresh or cov_yaw >= spike_yaw_thresh


def is_covariance_converged(
    cov_xy: float,
    cov_yaw: float,
    converged_xy_thresh: float = 0.18,
    converged_yaw_thresh: float = 0.15,
) -> bool:
    return cov_xy <= converged_xy_thresh and cov_yaw <= converged_yaw_thresh


class AmclRecoveryNode(Node):
    """Detects AMCL localization uncertainty spikes and performs global relocalization."""

    def __init__(self) -> None:
        super().__init__('amcl_recovery')
        if not self.has_parameter('use_sim_time'):
            self.declare_parameter('use_sim_time', True)
        self.declare_parameter('spike_xy_thresh', 0.45)
        self.declare_parameter('spike_yaw_thresh', 0.35)
        self.declare_parameter('converged_xy_thresh', 0.18)
        self.declare_parameter('converged_yaw_thresh', 0.15)
        self.declare_parameter('spin_speed_rad_s', 0.65)
        self.declare_parameter('max_spin_s', 12.0)
        self.declare_parameter('cooldown_s', 10.0)

        self.spike_xy = float(self.get_parameter('spike_xy_thresh').value)
        self.spike_yaw = float(self.get_parameter('spike_yaw_thresh').value)
        self.conv_xy = float(self.get_parameter('converged_xy_thresh').value)
        self.conv_yaw = float(self.get_parameter('converged_yaw_thresh').value)
        self.spin_speed = float(self.get_parameter('spin_speed_rad_s').value)
        self.max_spin_s = float(self.get_parameter('max_spin_s').value)
        self.cooldown_s = float(self.get_parameter('cooldown_s').value)

        self.state = 'HEALTHY'
        self.recover_started_t = 0.0
        self.last_recover_end_t = -999.0
        self.last_cov = (0.0, 0.0)

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.status_pub = self.create_publisher(String, '/amcl_recovery_status', 10)
        self.reinit_cli = self.create_client(Empty, '/reinitialize_global_localization')
        self.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', self._pose_cb, 10)
        self.timer = self.create_timer(0.1, self._tick)
        self.get_logger().info('AMCL kidnapped-robot recovery monitor active.')

    def _publish_status(self, state: str) -> None:
        self.state = state
        msg = String()
        msg.data = state
        self.status_pub.publish(msg)

    def _pose_cb(self, msg: PoseWithCovarianceStamped) -> None:
        cov_xy, cov_yaw = covariance_metrics(msg.pose.covariance)
        self.last_cov = (cov_xy, cov_yaw)
        now = time.monotonic()

        if self.state != 'RECOVERING':
            if (now - self.last_recover_end_t) >= self.cooldown_s and is_covariance_spiked(
                cov_xy, cov_yaw, self.spike_xy, self.spike_yaw
            ):
                self.get_logger().warn(
                    f'AMCL covariance spike detected (xy={cov_xy:.3f}, yaw={cov_yaw:.3f}) -> RECOVERING'
                )
                self.recover_started_t = now
                self._publish_status('RECOVERING')
                if self.reinit_cli.service_is_ready():
                    self.reinit_cli.call_async(Empty.Request())
        elif is_covariance_converged(cov_xy, cov_yaw, self.conv_xy, self.conv_yaw):
            self.cmd_pub.publish(Twist())
            self.last_recover_end_t = now
            self._publish_status('RECOVERED')
            self.get_logger().info(f'AMCL relocalized cleanly (xy={cov_xy:.3f}, yaw={cov_yaw:.3f}).')

    def _tick(self) -> None:
        if self.state == 'RECOVERING':
            if time.monotonic() - self.recover_started_t > self.max_spin_s:
                self.cmd_pub.publish(Twist())
                self.last_recover_end_t = time.monotonic()
                self._publish_status('RECOVERY_TIMEOUT')
                self.get_logger().warn('AMCL recovery spin reached max_spin_s; stopping.')
                return
            tw = Twist()
            tw.angular.z = self.spin_speed
            self.cmd_pub.publish(tw)
        else:
            msg = String()
            msg.data = self.state
            self.status_pub.publish(msg)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = AmclRecoveryNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.cmd_pub.publish(Twist())
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
