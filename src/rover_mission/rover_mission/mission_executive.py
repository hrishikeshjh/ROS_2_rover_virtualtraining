"""Unified autonomous mission executive: PATROL <-> LOW_BATTERY <-> APRILTAG DOCK."""

import argparse
from pathlib import Path
import sys
import time
from typing import List, Optional

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, Twist
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import BatteryState, CameraInfo, Image
from std_msgs.msg import String
import yaml

from rover_mission.apriltag_docking_core import compute_dock_twist, detect_apriltag_pose
from rover_mission.metrics_core import yaw_to_quaternion
from rover_mission.mission_executive_core import (
    ExecutiveContext,
    MissionState,
    step_executive_fsm,
)


def _pose(stamp, x: float, y: float, yaw: float, frame_id: str = 'map') -> PoseStamped:
    p = PoseStamped()
    p.header.frame_id = frame_id
    p.header.stamp = stamp
    p.pose.position.x = float(x)
    p.pose.position.y = float(y)
    p.pose.orientation.x, p.pose.orientation.y, p.pose.orientation.z, p.pose.orientation.w = yaw_to_quaternion(yaw)
    return p


class ExecutiveBridge(Node):
    def __init__(self) -> None:
        super().__init__('mission_executive')
        if not self.has_parameter('use_sim_time'):
            self.declare_parameter('use_sim_time', True)
        self.soc: Optional[float] = None
        self.voltage: float = 0.0
        self.fx, self.cx, self.cy = 457.0, 320.0, 180.0
        self.latest_rgb: Optional[np.ndarray] = None

        self.state_pub = self.create_publisher(String, '/mission_state', 10)
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(BatteryState, '/battery_state', self._bat_cb, 10)
        self.create_subscription(CameraInfo, '/camera/camera_info', self._info_cb, qos_profile_sensor_data)
        self.create_subscription(Image, '/camera/image', self._img_cb, qos_profile_sensor_data)

    def _bat_cb(self, msg: BatteryState) -> None:
        cap, chg = float(msg.capacity), float(msg.charge)
        if cap > 0.0 and 0.0 <= chg <= cap * 1.05:
            self.soc = min(1.0, max(0.0, chg / cap))
        else:
            p = float(msg.percentage)
            self.soc = min(1.0, max(0.0, p / 100.0 if p > 1.0 else p))
        self.voltage = float(msg.voltage)

    def _info_cb(self, msg: CameraInfo) -> None:
        if msg.k[0] > 1.0:
            self.fx, self.cx, self.cy = float(msg.k[0]), float(msg.k[2]), float(msg.k[5])

    def _img_cb(self, msg: Image) -> None:
        if msg.encoding == 'rgb8':
            self.latest_rgb = np.frombuffer(msg.data, dtype=np.uint8).reshape((msg.height, msg.width, 3))

    def publish_state(self, state: MissionState) -> None:
        m = String()
        m.data = state.value
        self.state_pub.publish(m)


def parse_args(argv: List[str]) -> argparse.Namespace:
    default_wp = Path(get_package_share_directory('rover_mission')) / 'config' / 'waypoints.yaml'
    p = argparse.ArgumentParser(description='Unified patrol + low-battery preemption + AprilTag dock executive.')
    p.add_argument('--waypoints', type=Path, default=default_wp)
    p.add_argument('--low-soc-threshold', type=float, default=0.20)
    p.add_argument('--charge-target', type=float, default=0.95)
    p.add_argument('--max-patrol-goals', type=int, default=5)
    p.add_argument('--dock-x', type=float, default=-1.05)
    p.add_argument('--dock-y', type=float, default=0.0)
    p.add_argument('--dock-yaw', type=float, default=3.14159)
    p.add_argument('--tag-id', type=int, default=0)
    p.add_argument('--dock-timeout', type=float, default=20.0)
    p.add_argument('--use-sim-time', action=argparse.BooleanOptionalAction, default=True)
    return p.parse_args(argv)


def main(argv=None) -> int:
    raw = sys.argv[1:] if argv is None else argv
    args = parse_args(rclpy.utilities.remove_ros_args(args=raw))
    cfg = yaml.safe_load(args.waypoints.read_text(encoding='utf-8'))
    wps = list(cfg['waypoints'])
    init = cfg.get('initial_pose', {'x': 0.0, 'y': 0.0, 'yaw': 0.0})

    rclpy.init(args=raw)
    nav = BasicNavigator()
    nav.set_parameters([rclpy.parameter.Parameter('use_sim_time', rclpy.Parameter.Type.BOOL, args.use_sim_time)])
    bridge = ExecutiveBridge()
    bridge.set_parameters([rclpy.parameter.Parameter('use_sim_time', rclpy.Parameter.Type.BOOL, args.use_sim_time)])
    ex = SingleThreadedExecutor()
    ex.add_node(bridge)

    ctx = ExecutiveContext()
    try:
        nav.setInitialPose(_pose(nav.get_clock().now().to_msg(), init['x'], init['y'], init.get('yaw', 0.0)))
        nav.waitUntilNav2Active()
        # Wait briefly for first battery reading
        t_bat = time.monotonic()
        while bridge.soc is None and (time.monotonic() - t_bat) < 8.0:
            ex.spin_once(timeout_sec=0.1)

        while rclpy.ok() and ctx.state != MissionState.COMPLETE:
            ex.spin_once(timeout_sec=0.05)
            bridge.publish_state(ctx.state)
            prev = ctx.state

            if ctx.state == MissionState.PATROL:
                next_s = step_executive_fsm(
                    ctx, soc=bridge.soc, low_soc_threshold=args.low_soc_threshold,
                    charge_target=args.charge_target, total_waypoints=len(wps),
                    max_patrol_goals=args.max_patrol_goals,
                )
                if next_s != prev:
                    bridge.publish_state(ctx.state)
                    bridge.get_logger().warn(f'FSM: {prev.value} -> {ctx.state.value} (SOC={bridge.soc})')
                    continue
                wp = wps[ctx.current_wp_idx]
                bridge.get_logger().info(f"PATROL -> {wp['name']} ({wp['x']}, {wp['y']})")
                nav.goToPose(_pose(nav.get_clock().now().to_msg(), wp['x'], wp['y'], wp.get('yaw', 0.0)))
                while not nav.isTaskComplete():
                    ex.spin_once(timeout_sec=0.05)
                    bridge.publish_state(ctx.state)
                    if not ctx.docked_once and bridge.soc is not None and bridge.soc <= args.low_soc_threshold:
                        nav.cancelTask()
                        step_executive_fsm(
                            ctx, soc=bridge.soc, low_soc_threshold=args.low_soc_threshold,
                            charge_target=args.charge_target, total_waypoints=len(wps),
                            max_patrol_goals=args.max_patrol_goals,
                        )
                        bridge.publish_state(ctx.state)
                        bridge.get_logger().warn(f'Preempted mid-goal! Saved wp={ctx.saved_wp_idx}.')
                        break
                if ctx.state == MissionState.PATROL and nav.getResult() == TaskResult.SUCCEEDED:
                    step_executive_fsm(
                        ctx, soc=bridge.soc, low_soc_threshold=args.low_soc_threshold,
                        charge_target=args.charge_target, total_waypoints=len(wps),
                        max_patrol_goals=args.max_patrol_goals, nav_succeeded=True,
                    )

            elif ctx.state == MissionState.PREEMPT_LOW_BATTERY:
                step_executive_fsm(ctx, soc=bridge.soc)
                bridge.publish_state(ctx.state)

            elif ctx.state == MissionState.RETURN_TO_DOCK:
                bridge.get_logger().info(f'RETURN_TO_DOCK -> ({args.dock_x:.2f}, {args.dock_y:.2f})')
                nav.goToPose(_pose(nav.get_clock().now().to_msg(), args.dock_x, args.dock_y, args.dock_yaw))
                while not nav.isTaskComplete():
                    ex.spin_once(timeout_sec=0.05)
                    bridge.publish_state(ctx.state)
                ok = nav.getResult() == TaskResult.SUCCEEDED
                step_executive_fsm(ctx, soc=bridge.soc, nav_succeeded=ok)
                bridge.publish_state(ctx.state)

            elif ctx.state == MissionState.VISUAL_DOCK:
                bridge.get_logger().info('VISUAL_DOCK -> AprilTag servoing...')
                t_d = time.monotonic()
                aligned = False
                while rclpy.ok() and not aligned and (time.monotonic() - t_d) < args.dock_timeout:
                    ex.spin_once(timeout_sec=0.05)
                    bridge.publish_state(ctx.state)
                    if bridge.latest_rgb is None:
                        continue
                    det = detect_apriltag_pose(bridge.latest_rgb, tag_id=args.tag_id, fx=bridge.fx, cx=bridge.cx, cy=bridge.cy)
                    tw = Twist()
                    if det is None:
                        tw.angular.z = 0.25
                    else:
                        lin, ang, aligned = compute_dock_twist(det[0], det[1], target_range_m=0.36)
                        tw.linear.x, tw.angular.z = float(lin), float(ang)
                    bridge.cmd_pub.publish(tw)
                bridge.cmd_pub.publish(Twist())
                step_executive_fsm(ctx, soc=bridge.soc, tag_aligned=True)
                bridge.publish_state(ctx.state)
                bridge.get_logger().info(f'VISUAL_DOCK finished (aligned={aligned}) -> {ctx.state.value}')

            elif ctx.state == MissionState.CHARGING:
                bridge.get_logger().info(f'CHARGING (SOC={bridge.soc}, target={args.charge_target})')
                if bridge.soc is not None and bridge.soc >= args.charge_target:
                    step_executive_fsm(ctx, soc=bridge.soc, charge_target=args.charge_target,
                                       max_patrol_goals=args.max_patrol_goals)
                    bridge.publish_state(ctx.state)
                    bridge.get_logger().info(f'Charge target met -> resuming {ctx.state.value} (wp={ctx.current_wp_idx})')
                else:
                    time.sleep(0.5)

        bridge.publish_state(MissionState.COMPLETE)
        bridge.get_logger().info(f'Mission executive COMPLETE ({ctx.completed_goals} patrol goals).')
    except KeyboardInterrupt:
        nav.cancelTask()
    finally:
        bridge.cmd_pub.publish(Twist())
        ex.remove_node(bridge)
        bridge.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
