"""Precision AprilTag 36h11 visual-servoing node for charging dock alignment."""

import argparse
import sys
import time
from typing import List

import cv2
from geometry_msgs.msg import Twist
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String

from rover_mission.apriltag_docking_core import compute_dock_twist, detect_apriltag_pose


class AprilTagDockingNode(Node):
    """Aligns the rover cleanly to the charging dock AprilTag using /camera/image."""

    def __init__(self, tag_id: int = 0, target_range_m: float = 0.34, save_pov: str = '') -> None:
        super().__init__('apriltag_docking')
        if not self.has_parameter('use_sim_time'):
            self.declare_parameter('use_sim_time', True)
        self.tag_id = int(tag_id)
        self.target_range_m = float(target_range_m)
        self.save_pov = save_pov
        self.saved_pov = False

        self.fx = 457.0
        self.cx = 320.0
        self.cy = 180.0
        self.aligned = False
        self.last_seen_t = 0.0
        self.last_range = None
        self.last_bearing = None

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.status_pub = self.create_publisher(String, '/apriltag_dock_status', 10)
        self.create_subscription(CameraInfo, '/camera/camera_info', self._info_cb, qos_profile_sensor_data)
        self.create_subscription(Image, '/camera/image', self._img_cb, qos_profile_sensor_data)
        self.get_logger().info(f'AprilTag docking ready (id={self.tag_id}, target_range={self.target_range_m:.2f}m).')

    def _info_cb(self, msg: CameraInfo) -> None:
        if msg.k[0] > 1.0:
            self.fx = float(msg.k[0])
            self.cx = float(msg.k[2])
            self.cy = float(msg.k[5])

    def _pub_status(self, state: str) -> None:
        m = String()
        m.data = state
        self.status_pub.publish(m)

    def _img_cb(self, msg: Image) -> None:
        if self.aligned or msg.encoding != 'rgb8':
            return
        rgb = np.frombuffer(msg.data, dtype=np.uint8).reshape((msg.height, msg.width, 3))
        det = detect_apriltag_pose(rgb, tag_id=self.tag_id, fx=self.fx, cx=self.cx, cy=self.cy)
        tw = Twist()
        if det is None:
            if time.monotonic() - self.last_seen_t > 1.0:
                self._pub_status('SEARCHING')
                tw.angular.z = 0.25
            self.cmd_pub.publish(tw)
            return

        range_m, bearing_rad, pts = det
        self.last_seen_t = time.monotonic()
        self.last_range = range_m
        self.last_bearing = bearing_rad

        if self.save_pov and not self.saved_pov:
            vis = rgb.copy()
            poly = pts.astype(np.int32).reshape((-1, 1, 2))
            cv2.polylines(vis, [poly], True, (16, 185, 129), 3)
            cv2.putText(
                vis,
                f'AprilTag 36h11 ID {self.tag_id} | range={range_m:.3f}m bearing={np.degrees(bearing_rad):+.1f}deg',
                (16, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (16, 185, 129), 2, cv2.LINE_AA,
            )
            cv2.imwrite(self.save_pov, cv2.cvtColor(vis, cv2.COLOR_RGB2BGR))
            self.saved_pov = True

        lin, ang, aligned = compute_dock_twist(range_m, bearing_rad, target_range_m=self.target_range_m)
        tw.linear.x = float(lin)
        tw.angular.z = float(ang)
        self.cmd_pub.publish(tw)
        if aligned:
            self.aligned = True
            self.cmd_pub.publish(Twist())
            self._pub_status('DOCKED_ALIGNED')
            self.get_logger().info(
                f'DOCKED_ALIGNED: range={range_m:.3f}m bearing={np.degrees(bearing_rad):+.2f}deg '
                f'(lat_err={abs(range_m * np.sin(bearing_rad))*100:.1f} cm)'
            )
        else:
            self._pub_status('SERVOING')


def parse_args(argv: List[str]) -> argparse.Namespace:
    p = argparse.ArgumentParser(description='AprilTag 36h11 visual servoing onto charging dock.')
    p.add_argument('--tag-id', type=int, default=0)
    p.add_argument('--target-range', type=float, default=0.34, help='Target camera-to-tag distance (m).')
    p.add_argument('--timeout', type=float, default=25.0)
    p.add_argument('--save-pov', type=str, default='')
    p.add_argument('--use-sim-time', action=argparse.BooleanOptionalAction, default=True)
    return p.parse_args(argv)


def main(argv=None) -> int:
    raw = sys.argv[1:] if argv is None else argv
    args = parse_args(rclpy.utilities.remove_ros_args(args=raw))
    rclpy.init(args=raw)
    node = AprilTagDockingNode(tag_id=args.tag_id, target_range_m=args.target_range, save_pov=args.save_pov)
    node.set_parameters([rclpy.parameter.Parameter('use_sim_time', rclpy.Parameter.Type.BOOL, args.use_sim_time)])
    t0 = time.monotonic()
    try:
        while rclpy.ok() and not node.aligned and (time.monotonic() - t0) < args.timeout:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        node.cmd_pub.publish(Twist())
        ok = node.aligned
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0 if ok else 1


if __name__ == '__main__':
    raise SystemExit(main())
