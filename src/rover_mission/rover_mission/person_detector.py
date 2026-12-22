"""Lightweight OpenCV RGB-D pedestrian detector and social-clearance speed scaler."""

import math
from typing import List, Optional, Tuple

import cv2
from geometry_msgs.msg import Pose, PoseArray, Twist
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import Float32

from rover_mission.frontier_core import compute_person_safety_factor


class PersonDetectorNode(Node):
    """Detects pedestrians in RGB-D streams and publishes poses + safety scale."""

    def __init__(self) -> None:
        super().__init__('person_detector')
        if not self.has_parameter('use_sim_time'):
            self.declare_parameter('use_sim_time', True)
        self.declare_parameter('stop_distance_m', 0.55)
        self.declare_parameter('slow_distance_m', 1.80)
        self.declare_parameter('min_contour_area', 350.0)

        self.stop_dist = float(self.get_parameter('stop_distance_m').value)
        self.slow_dist = float(self.get_parameter('slow_distance_m').value)
        self.min_area = float(self.get_parameter('min_contour_area').value)

        self.fx = 457.0
        self.cx = 320.0
        self.latest_depth: Optional[np.ndarray] = None
        self.safety_factor: float = 1.0

        self.poses_pub = self.create_publisher(PoseArray, '/detected_people', 10)
        self.scale_pub = self.create_publisher(Float32, '/person_safety_factor', 10)
        self.safe_cmd_pub = self.create_publisher(Twist, '/cmd_vel_safe', 10)

        self.create_subscription(CameraInfo, '/camera/camera_info', self._info_cb, qos_profile_sensor_data)
        self.create_subscription(Image, '/camera/depth_image', self._depth_cb, qos_profile_sensor_data)
        self.create_subscription(Image, '/camera/image', self._rgb_cb, qos_profile_sensor_data)
        self.create_subscription(Twist, '/cmd_vel', self._cmd_cb, 10)
        self.get_logger().info('Person detector active (RGB-D jacket segmentation + pinhole depth).')

    def _info_cb(self, msg: CameraInfo) -> None:
        if msg.k[0] > 1.0:
            self.fx = float(msg.k[0])
            self.cx = float(msg.k[2])

    def _depth_cb(self, msg: Image) -> None:
        if msg.encoding == '32FC1':
            self.latest_depth = np.frombuffer(msg.data, dtype=np.float32).reshape((msg.height, msg.width))

    def _detect_jackets(self, rgb: np.ndarray) -> List[Tuple[int, int, int, int]]:
        h_img, w_img = rgb.shape[:2]
        hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
        # Cobalt blue jacket (pedestrian_living): H~100-115, high saturation
        mask_blue = cv2.inRange(hsv, (96, 110, 60), (122, 255, 220))
        # Terracotta jacket (pedestrian_kitchen): narrow reddish-orange hue excluding oak planks
        mask_warm = cv2.inRange(hsv, (2, 130, 75), (13, 255, 220))
        mask = cv2.bitwise_or(mask_blue, mask_warm)
        # Pedestrian torsos sit above the floor line in the horizontal camera view.
        mask[int(h_img * 0.62):, :] = 0
        kernel = np.ones((5, 5), np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        boxes: List[Tuple[int, int, int, int]] = []
        for cnt in contours:
            area = cv2.contourArea(cnt)
            if area < self.min_area:
                continue
            x, y, w, h = cv2.boundingRect(cnt)
            if h < 22 or (w / max(1, h)) > 1.8:
                continue
            boxes.append((x, y, w, h))
        return boxes

    def _rgb_cb(self, msg: Image) -> None:
        if self.latest_depth is None or msg.encoding != 'rgb8':
            return
        rgb = np.frombuffer(msg.data, dtype=np.uint8).reshape((msg.height, msg.width, 3))
        depth = self.latest_depth
        if depth.shape[:2] != rgb.shape[:2]:
            return

        boxes = self._detect_jackets(rgb)
        out = PoseArray()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = msg.header.frame_id or 'camera_link'
        min_dist: Optional[float] = None

        for x, y, w, h in boxes:
            roi = depth[y:y + h, x:x + w]
            valid = roi[np.isfinite(roi) & (roi > 0.2) & (roi < 6.0)]
            if valid.size < 20:
                continue
            z_fwd = float(np.median(valid))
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
