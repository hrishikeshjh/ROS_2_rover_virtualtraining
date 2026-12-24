"""Closed-loop ATE/RPE benchmark comparing raw /odom and EKF against /ground_truth/odom."""

import argparse
import json
import math
from pathlib import Path
import sys
import time
from typing import List

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry

from rover_mission.ate_rpe_core import align_se2_to_origin, compute_ate_rpe


def _yaw(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class AteRpeRecorder(Node):
    def __init__(self) -> None:
        super().__init__('ate_rpe_benchmark')
        if not self.has_parameter('use_sim_time'):
            self.declare_parameter('use_sim_time', True)
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.latest_gt = None
        self.latest_odom = None
        self.latest_ekf = None
        self.t_list: List[float] = []
        self.gt_list = []
        self.odom_list = []
        self.ekf_list = []
        self.t0 = None

        self.create_subscription(Odometry, '/ground_truth/odom', lambda m: setattr(self, 'latest_gt', (m.pose.pose.position.x, m.pose.pose.position.y, _yaw(m.pose.pose.orientation))), 20)
        self.create_subscription(Odometry, '/odom', lambda m: setattr(self, 'latest_odom', (m.pose.pose.position.x, m.pose.pose.position.y, _yaw(m.pose.pose.orientation))), 20)
        self.create_subscription(Odometry, '/odometry/filtered', lambda m: setattr(self, 'latest_ekf', (m.pose.pose.position.x, m.pose.pose.position.y, _yaw(m.pose.pose.orientation))), 20)

    def sample(self) -> None:
        if self.latest_gt is None or self.latest_odom is None or self.latest_ekf is None:
            return
        now = time.monotonic()
        if self.t0 is None:
            self.t0 = now
        self.t_list.append(now - self.t0)
        self.gt_list.append(self.latest_gt)
        self.odom_list.append(self.latest_odom)
        self.ekf_list.append(self.latest_ekf)

    def drive_segment(self, lin_x: float, ang_z: float, duration_s: float) -> None:
        tw = Twist()
        tw.linear.x = float(lin_x)
        tw.angular.z = float(ang_z)
        t_end = time.monotonic() + duration_s
        last_s = 0.0
        while rclpy.ok() and time.monotonic() < t_end:
            self.pub.publish(tw)
            rclpy.spin_once(self, timeout_sec=0.04)
            now = time.monotonic()
            if now - last_s >= 0.1:
                self.sample()
                last_s = now
        self.pub.publish(Twist())


def main(argv=None) -> int:
    raw = sys.argv[1:] if argv is None else argv
    p = argparse.ArgumentParser(description='Benchmark raw /odom & EKF vs /ground_truth/odom.')
    p.add_argument('--plot-out', type=Path, default=Path('ate_rpe_benchmark.png'))
    p.add_argument('--json-out', type=Path, default=Path('ate_rpe_benchmark.json'))
    args = p.parse_args(rclpy.utilities.remove_ros_args(args=raw))

    rclpy.init(args=raw)
    node = AteRpeRecorder()
    try:
        t_wait = time.monotonic()
        while (node.latest_gt is None or node.latest_odom is None or node.latest_ekf is None) and (time.monotonic() - t_wait) < 10.0:
            rclpy.spin_once(node, timeout_sec=0.1)
        assert node.latest_gt is not None, 'Missing /ground_truth/odom'
        assert node.latest_ekf is not None, 'Missing /odometry/filtered'
        node.sample()

        # Closed rectangular loop (4 edges + 4 crisp 90-deg turns)
        for edge in range(4):
            node.drive_segment(0.45, 0.0, 4.5 if edge % 2 == 0 else 3.2)
            node.drive_segment(0.0, 0.0, 0.4)
            node.drive_segment(0.0, 0.90, 1.85)
            node.drive_segment(0.0, 0.0, 0.4)

        m_odom = compute_ate_rpe(node.odom_list, node.gt_list, rpe_step=10)
        m_ekf = compute_ate_rpe(node.ekf_list, node.gt_list, rpe_step=10)
        summary = {'raw_odom': m_odom, 'ekf_filtered': m_ekf}
        args.json_out.parent.mkdir(parents=True, exist_ok=True)
        args.json_out.write_text(json.dumps(summary, indent=2), encoding='utf-8')
        print('ATE_RPE_SUMMARY:', json.dumps(summary), flush=True)

        gt_a = align_se2_to_origin(node.gt_list)
        od_a = align_se2_to_origin(node.odom_list)
        ek_a = align_se2_to_origin(node.ekf_list)
        ts = np.asarray(node.t_list)
        err_od = np.hypot(od_a[:, 0] - gt_a[:, 0], od_a[:, 1] - gt_a[:, 1])
        err_ek = np.hypot(ek_a[:, 0] - gt_a[:, 0], ek_a[:, 1] - gt_a[:, 1])

        fig, axes = plt.subplots(1, 3, figsize=(15.0, 4.7), dpi=140, facecolor='#F8FAFC')
        fig.suptitle('Ground-Truth ATE & RPE Benchmark Under WheelSlip (Warehouse Rectangular Loop)',
                     fontsize=13, fontweight='bold', color='#0F172A', y=1.01)

        axes[0].plot(gt_a[:, 0], gt_a[:, 1], 'k-', lw=2.4, label='Ground Truth (Gazebo)')
        axes[0].plot(od_a[:, 0], od_a[:, 1], '--', color='#EF4444', lw=1.7, label='Raw /odom')
        axes[0].plot(ek_a[:, 0], ek_a[:, 1], '-.', color='#0EA5E9', lw=1.7, label='EKF /odometry/filtered')
        axes[0].set_aspect('equal')
        axes[0].set_xlabel('X (m)')
        axes[0].set_ylabel('Y (m)')
        axes[0].set_title('Aligned Closed-Loop Trajectory', fontweight='bold')
        axes[0].legend(fontsize=8)
        axes[0].grid(True, linestyle='--', alpha=0.35)

        axes[1].plot(ts, err_od * 100.0, color='#EF4444', lw=1.8, label=f'Raw /odom (RMSE={m_odom["ate_rmse_m"]*100:.1f} cm)')
        axes[1].plot(ts, err_ek * 100.0, color='#0EA5E9', lw=1.8, label=f'EKF (RMSE={m_ekf["ate_rmse_m"]*100:.1f} cm)')
        axes[1].set_xlabel('Elapsed Time (s)')
        axes[1].set_ylabel('ATE Translation Error (cm)')
        axes[1].set_title('Absolute Trajectory Error Over Time', fontweight='bold')
        axes[1].legend(fontsize=8)
        axes[1].grid(True, linestyle='--', alpha=0.35)

        names = ['ATE RMSE\n(cm)', 'ATE Max\n(cm)', 'RPE RMSE\n(cm/s)', 'Yaw RMSE\n(deg)']
        v_od = [m_odom['ate_rmse_m']*100, m_odom['ate_max_m']*100, m_odom['rpe_rmse_m']*100, m_odom['ate_yaw_rmse_deg']]
        v_ek = [m_ekf['ate_rmse_m']*100, m_ekf['ate_max_m']*100, m_ekf['rpe_rmse_m']*100, m_ekf['ate_yaw_rmse_deg']]
        x = np.arange(len(names))
        w = 0.36
        b1 = axes[2].bar(x - w/2, v_od, w, color='#EF4444', label='Raw /odom')
        b2 = axes[2].bar(x + w/2, v_ek, w, color='#0EA5E9', label='EKF')
        for b in list(b1) + list(b2):
            h = b.get_height()
            axes[2].text(b.get_x() + b.get_width()/2, h + 0.1, f'{h:.2f}', ha='center', va='bottom', fontsize=7.5)
        axes[2].set_xticks(x)
        axes[2].set_xticklabels(names, fontsize=8.5)
        axes[2].set_ylim(0, max(v_od + v_ek) * 1.18)
        axes[2].set_title('Summary Error Metrics (Lower is Better)', fontweight='bold')
        axes[2].legend(fontsize=8)
        axes[2].grid(axis='y', linestyle='--', alpha=0.35)

        for ax in axes:
            ax.spines[['top', 'right']].set_visible(False)
        fig.tight_layout()
        args.plot_out.parent.mkdir(parents=True, exist_ok=True)
        fig.savefig(args.plot_out, dpi=140, bbox_inches='tight', facecolor='#F8FAFC')
        plt.close(fig)
        print(f'Saved plot {args.plot_out}', flush=True)
    finally:
        node.pub.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
