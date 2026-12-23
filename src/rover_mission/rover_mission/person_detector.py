"""Clothing-agnostic RGB-D person detector wired into Nav2 /speed_limit gating."""

import math
from typing import Optional

from geometry_msgs.msg import Pose, PoseArray, Twist
from nav2_msgs.msg import SpeedLimit
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Float32

from rover_mission.frontier_core import compute_person_safety_factor
from rover_mission.person_detector_core import (
    PersonDetector,
    depth_from_torso_roi,
    speed_limit_percent_from_factor,
)


class PersonDetectorNode(Node):
    """Detects people via ONNX YOLOv8 (or OpenCV HOG fallback) and gates Nav2 speed."""

    def __init__(self) -> None:
        super().__init__('person_detector')
        if not self.has_parameter('use_sim_time'):
            self.declare_parameter('use_sim_time', True)
        self.declare_parameter('backend', 'auto')
        self.declare_parameter('model_path', '')
        self.declare_parameter('conf_threshold', 0.35)
        self.declare_parameter('stop_distance_m', 0.55)
        self.declare_parameter('slow_distance_m', 1.80)
        self.declare_parameter('min_speed_percent', 15.0)
        self.declare_parameter('process_every_n', 2)

        backend = str(self.get_parameter('backend').value)
        model_path = str(self.get_parameter('model_path').value)
        conf_thresh = float(self.get_parameter('conf_threshold').value)
        self.stop_dist = float(self.get_parameter('stop_distance_m').value)
        self.slow_dist = float(self.get_parameter('slow_distance_m').value)
        self.min_speed_pct = float(self.get_parameter('min_speed_percent').value)
        self.process_every_n = max(1, int(self.get_parameter('process_every_n').value))

        self.detector = PersonDetector(
            backend=backend,
            model_path=model_path,
            conf_thresh=conf_thresh,
        )
        self.frame_count = 0
        self.fx = 457.0
        self.cx = 320.0
        self.latest_depth: Optional[np.ndarray] = None
        self.safety_factor: float = 1.0

        self.poses_pub = self.create_publisher(PoseArray, '/detected_people', 10)
        self.scale_pub = self.create_publisher(Float32, '/person_safety_factor', 10)
        self.speed_limit_pub = self.create_publisher(SpeedLimit, '/speed_limit', 10)
        self.safe_cmd_pub = self.create_publisher(Twist, '/cmd_vel_safe', 10)

        self.create_subscription(CameraInfo, '/camera/camera_info', self._info_cb, qos_profile_sensor_data)
        self.create_subscription(Image, '/camera/depth_image', self._depth_cb, qos_profile_sensor_data)
        self.create_subscription(Image, '/camera/image', self._rgb_cb, qos_profile_sensor_data)
        self.create_subscription(Twist, '/cmd_vel', self._cmd_cb, 10)
        self.get_logger().info(
            f'Person detector active (backend={self.detector.backend}, '
            f'speed_gating=/speed_limit, stop={self.stop_dist:.2f}m, slow={self.slow_dist:.2f}m).'
        )

    def _info_cb(self, msg: CameraInfo) -> None:
        if msg.k[0] > 1.0:
            self.fx = float(msg.k[0])
            self.cx = float(msg.k[2])

    def _depth_cb(self, msg: Image) -> None:
        if msg.encoding == '32FC1':
            self.latest_depth = np.frombuffer(msg.data, dtype=np.float32).reshape((msg.height, msg.width))

    def _rgb_cb(self, msg: Image) -> None:
        self.frame_count += 1
        if (self.frame_count % self.process_every_n) != 0:
            return
        if self.latest_depth is None or msg.encoding != 'rgb8':
            return
        rgb = np.frombuffer(msg.data, dtype=np.uint8).reshape((msg.height, msg.width, 3))
        depth = self.latest_depth
        if depth.shape[:2] != rgb.shape[:2]:
            return

        boxes, _ = self.detector.detect(rgb)
        out = PoseArray()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = msg.header.frame_id or 'camera_link'
        min_dist: Optional[float] = None

        for box in boxes:
            x, y, w, h = box
            z_fwd = depth_from_torso_roi(depth, box)
            if z_fwd is None:
                continue
            u_center = x + w * 0.5
            # camera_link: +X forward, +Y left
            y_left = -(u_center - self.cx) * z_fwd / self.fx
            dist = math.hypot(z_fwd, y_left)
            if min_dist is None or dist < min_dist:
                min_dist = dist
            pose = Pose()
            pose.position.x = z_fwd
            pose.position.y = y_left
            pose.position.z = 0.0
            pose.orientation.w = 1.0
            out.poses.append(pose)

        self.poses_pub.publish(out)
        self.safety_factor = compute_person_safety_factor(min_dist, self.stop_dist, self.slow_dist)

        scale_msg = Float32()
        scale_msg.data = float(self.safety_factor)
        self.scale_pub.publish(scale_msg)

        lim = SpeedLimit()
        lim.header.stamp = msg.header.stamp
        lim.percentage = True
        lim.speed_limit = speed_limit_percent_from_factor(self.safety_factor, self.min_speed_pct)
        self.speed_limit_pub.publish(lim)

    def _cmd_cb(self, msg: Twist) -> None:
        safe = Twist()
        safe.linear.x = msg.linear.x * self.safety_factor if msg.linear.x > 0.0 else msg.linear.x
        safe.linear.y = msg.linear.y * self.safety_factor
        safe.angular.z = msg.angular.z
        self.safe_cmd_pub.publish(safe)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = PersonDetectorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
