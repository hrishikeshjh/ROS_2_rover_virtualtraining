"""Semantic map MarkerArray publisher and natural-language Nav2 goal executor."""

import argparse
from pathlib import Path
import sys
from typing import Dict, List

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import String
from visualization_msgs.msg import Marker, MarkerArray
import yaml

from rover_mission.metrics_core import yaw_to_quaternion
from rover_mission.semantic_nav_core import parse_semantic_command


class SemanticMapNode(Node):
    def __init__(self, config_path: Path) -> None:
        super().__init__('semantic_map_server')
        if not self.has_parameter('use_sim_time'):
            self.declare_parameter('use_sim_time', True)
        data = yaml.safe_load(config_path.read_text(encoding='utf-8'))
        self.frame_id = str(data.get('frame_id', 'map'))
        self.locations: Dict[str, dict] = dict(data['locations'])
        self.pending_queue: List[str] = []

        self.marker_pub = self.create_publisher(MarkerArray, '/semantic_markers', 10)
        self.status_pub = self.create_publisher(String, '/semantic_nav_status', 10)
        self.create_subscription(String, '/semantic_command', self._cmd_cb, 10)
        self.create_timer(1.0, self._pub_markers)
        self.get_logger().info(f'Semantic map ready with {len(self.locations)} named locations.')

    def _cmd_cb(self, msg: String) -> None:
        targets = parse_semantic_command(msg.data, self.locations)
        if not targets:
            self._pub_status(f'UNKNOWN_COMMAND:{msg.data}')
            return
        self.pending_queue = list(targets)
        self._pub_status(f'QUEUED:{",".join(targets)}')
        self.get_logger().info(f'Parsed "{msg.data}" -> {targets}')

    def _pub_status(self, text: str) -> None:
        m = String()
        m.data = text
        self.status_pub.publish(m)

    def _pub_markers(self) -> None:
        arr = MarkerArray()
        stamp = self.get_clock().now().to_msg()
        for idx, (key, meta) in enumerate(self.locations.items()):
            col = meta.get('color', [0.2, 0.7, 0.9])
            sphere = Marker()
            sphere.header.frame_id = self.frame_id
            sphere.header.stamp = stamp
            sphere.ns = 'semantic_pin'
            sphere.id = idx
            sphere.type = Marker.SPHERE
            sphere.action = Marker.ADD
            sphere.pose.position.x = float(meta['x'])
            sphere.pose.position.y = float(meta['y'])
            sphere.pose.position.z = 0.25
            sphere.pose.orientation.w = 1.0
            sphere.scale.x = sphere.scale.y = sphere.scale.z = 0.28
            sphere.color.r, sphere.color.g, sphere.color.b, sphere.color.a = float(col[0]), float(col[1]), float(col[2]), 0.9
            arr.markers.append(sphere)

            txt = Marker()
            txt.header.frame_id = self.frame_id
            txt.header.stamp = stamp
            txt.ns = 'semantic_label'
            txt.id = 100 + idx
            txt.type = Marker.TEXT_VIEW_FACING
            txt.action = Marker.ADD
            txt.pose.position.x = float(meta['x'])
            txt.pose.position.y = float(meta['y'])
            txt.pose.position.z = 0.65
            txt.scale.z = 0.30
            txt.color.r = txt.color.g = txt.color.b = txt.color.a = 1.0
            txt.text = str(meta.get('label', key))
            arr.markers.append(txt)
        self.marker_pub.publish(arr)


def parse_args(argv: List[str]) -> argparse.Namespace:
    default_cfg = Path(get_package_share_directory('rover_mission')) / 'config' / 'semantic_rooms.yaml'
    parser = argparse.ArgumentParser(description='Semantic map markers and natural-language Nav2 goal executor.')
    parser.add_argument(
        '--rooms',
        type=Path,
        default=default_cfg,
        help='Semantic room/location YAML file (defaults to indoor apartment rooms).',
    )
    parser.add_argument(
        '--use-sim-time',
        action=argparse.BooleanOptionalAction,
        default=True,
        help='Use simulation (/clock) time (pass --no-use-sim-time on real hardware).',
    )
    return parser.parse_args(argv)


def main(args=None) -> None:
    raw = sys.argv[1:] if args is None else list(args)
    parsed = parse_args(rclpy.utilities.remove_ros_args(args=raw))
    rclpy.init(args=raw)
    node = SemanticMapNode(parsed.rooms)
    node.set_parameters([
        rclpy.parameter.Parameter('use_sim_time', rclpy.Parameter.Type.BOOL, parsed.use_sim_time)
    ])
    nav = BasicNavigator()
    nav.set_parameters([
        rclpy.parameter.Parameter('use_sim_time', rclpy.Parameter.Type.BOOL, parsed.use_sim_time)
    ])
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    try:
        while rclpy.ok():
            ex.spin_once(timeout_sec=0.1)
            if not node.pending_queue:
                continue
            seq = list(node.pending_queue)
            node.pending_queue.clear()
            if not nav.nav_to_pose_client.wait_for_server(timeout_sec=20.0):
                node._pub_status('NAV2_UNAVAILABLE')
                continue
            ok_all = True
            for key in seq:
                meta = node.locations[key]
                goal = PoseStamped()
                goal.header.frame_id = node.frame_id
                goal.header.stamp = nav.get_clock().now().to_msg()
                goal.pose.position.x = float(meta['x'])
                goal.pose.position.y = float(meta['y'])
                qx, qy, qz, qw = yaw_to_quaternion(float(meta.get('yaw', 0.0)))
                goal.pose.orientation.x, goal.pose.orientation.y, goal.pose.orientation.z, goal.pose.orientation.w = qx, qy, qz, qw
                node._pub_status(f'NAVIGATING:{key}')
                nav.goToPose(goal)
                while not nav.isTaskComplete():
                    ex.spin_once(timeout_sec=0.1)
                if nav.getResult() != TaskResult.SUCCEEDED:
                    ok_all = False
                    node._pub_status(f'FAILED:{key}')
                    break
            node._pub_status(f'COMPLETE:{",".join(seq)}' if ok_all else 'ABORTED')
    except KeyboardInterrupt:
        nav.cancelTask()
    finally:
        ex.remove_node(node)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
