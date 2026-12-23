"""Lightweight numpy PointCloud2 strided downsampler for Nav2 VoxelLayer.

Keeps /camera/image and /camera/depth_image at full 640x360 resolution for
perception (person detection, AprilTag docking) while reducing the 230k-point
organized cloud to ~3.6k points on /camera/points_nav so VoxelLayer raytracing
stays real-time at 20 Hz.
"""

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2


class PointCloudDownsampler(Node):
    def __init__(self) -> None:
        super().__init__('pointcloud_downsample')
        if not self.has_parameter('use_sim_time'):
            self.declare_parameter('use_sim_time', True)
        self.declare_parameter('input_topic', '/camera/points')
        self.declare_parameter('output_topic', '/camera/points_nav')
        self.declare_parameter('stride', 8)

        in_topic = str(self.get_parameter('input_topic').value)
        out_topic = str(self.get_parameter('output_topic').value)
        self.stride = max(1, int(self.get_parameter('stride').value))

        self.pub = self.create_publisher(PointCloud2, out_topic, qos_profile_sensor_data)
        self.create_subscription(PointCloud2, in_topic, self._cb, qos_profile_sensor_data)
        self.get_logger().info(f'Downsampling {in_topic} -> {out_topic} (stride={self.stride})')

    def _cb(self, msg: PointCloud2) -> None:
        if msg.point_step <= 0 or msg.width <= 0 or msg.height <= 0:
            return
        step = msg.point_step
        s = self.stride
        raw = np.frombuffer(msg.data, dtype=np.uint8)
        if msg.height > 1:
            expected = msg.height * msg.row_step
            if raw.size < expected:
                return
            rows = raw[:expected].reshape((msg.height, msg.row_step))
            sub_rows = rows[::s, : msg.width * step].reshape((rows[::s].shape[0], msg.width, step))
            sub = sub_rows[:, ::s, :]
            out_h, out_w = int(sub.shape[0]), int(sub.shape[1])
            out_data = np.ascontiguousarray(sub).tobytes()
        else:
            n = raw.size // step
            pts = raw[: n * step].reshape((n, step))[:: (s * s)]
            out_h, out_w = 1, int(pts.shape[0])
            out_data = np.ascontiguousarray(pts).tobytes()

        out = PointCloud2()
        out.header = msg.header
        out.height = out_h
        out.width = out_w
        out.fields = msg.fields
        out.is_bigendian = msg.is_bigendian
        out.point_step = step
        out.row_step = out_w * step
        out.is_dense = msg.is_dense
        out.data = out_data
        self.pub.publish(out)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = PointCloudDownsampler()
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
