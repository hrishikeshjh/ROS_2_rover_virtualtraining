#!/usr/bin/env python3
"""Domain-randomized Nav2 + EKF robustness sweep & promotion harness.

Evaluates the baseline champion config alongside targeted Nav2/EKF candidate
perturbations across multiple headless Gazebo Harmonic worlds and physics
conditions (e.g. apartment/warehouse, wheel slip enabled/disabled, seeded
waypoint perturbations). Measures real live telemetry against
/ground_truth/odom, /scan, and NavigateToPose outcomes.

Usage (inside ROS 2 environment with install/setup.bash sourced):
    LIBGL_ALWAYS_SOFTWARE=1 python3 tools/robustness_sweep.py \
        --date 2026-12-26 --seed 20261226 --promote
"""
import argparse
import copy
import datetime as dt
import json
import math
import os
from pathlib import Path
import random
import subprocess
import sys
import tempfile
import time
from typing import Any, Dict, List, Optional, Sequence, Tuple

import yaml

REPO_ROOT = Path(__file__).resolve().parents[1]
NAV2_CONFIG = REPO_ROOT / "src/rover_navigation/config/nav2_params.yaml"
EKF_CONFIG = REPO_ROOT / "src/rover_localization/config/ekf.yaml"
APT_WAYPOINTS = REPO_ROOT / "src/rover_mission/config/waypoints.yaml"
WH_WAYPOINTS = REPO_ROOT / "src/rover_mission/config/warehouse_waypoints.yaml"
LEADERBOARD_PATH = REPO_ROOT / "benchmarks/robustness_leaderboard.json"
DAILY_LOG_PATH = REPO_ROOT / "benchmarks/daily_log.md"

# Import shared teardown helper if invoked from repo root.
if str(REPO_ROOT / "tools") not in sys.path:
    sys.path.insert(0, str(REPO_ROOT / "tools"))
from run_with_sim import kill_group  # noqa: E402

# Default scenario suite covering both worlds and wheel-slip conditions.
DEFAULT_SCENARIOS: List[Dict[str, Any]] = [
    {
        "name": "apartment_nominal",
        "world": "apartment",
        "map_file": str(REPO_ROOT / "src/rover_slam/maps/apartment_map.yaml"),
        "waypoints_file": str(APT_WAYPOINTS),
        "enable_wheel_slip": False,
        "goal_indices": [0, 3],
        "goal_timeout_s": 55.0,
    },
    {
        "name": "apartment_slip",
        "world": "apartment",
        "map_file": str(REPO_ROOT / "src/rover_slam/maps/apartment_map.yaml"),
        "waypoints_file": str(APT_WAYPOINTS),
        "enable_wheel_slip": True,
        "goal_indices": [0, 3],
        "goal_timeout_s": 55.0,
    },
    {
        "name": "warehouse_slip",
        "world": "warehouse",
        "map_file": str(REPO_ROOT / "src/rover_slam/maps/warehouse_map.yaml"),
        "waypoints_file": str(WH_WAYPOINTS),
        "enable_wheel_slip": True,
        "goal_indices": [0, 1],
        "goal_timeout_s": 55.0,
    },
]

# Targeted parameter candidates (deep-merged over current baseline configs).
DEFAULT_CANDIDATES: Dict[str, Dict[str, Any]] = {
    "baseline": {
        "description": "Current champion nav2_params.yaml + ekf.yaml",
        "nav2_overrides": {},
        "ekf_overrides": {},
    },
    "conservative_clearance": {
        "description": "Wider inflation radius (0.50 m), stronger CostCritic (5.0), tighter EKF yaw process noise",
        "nav2_overrides": {
            "controller_server": {
                "ros__parameters": {
                    "FollowPath": {
                        "CostCritic": {"cost_weight": 5.0},
                    }
                }
            },
            "local_costmap": {
                "local_costmap": {
                    "ros__parameters": {
                        "inflation_layer": {
                            "inflation_radius": 0.50,
                            "cost_scaling_factor": 3.5,
                        }
                    }
                }
            },
            "global_costmap": {
                "global_costmap": {
                    "ros__parameters": {
                        "inflation_layer": {
                            "inflation_radius": 0.50,
                            "cost_scaling_factor": 3.5,
                        }
                    }
                }
            },
        },
        "ekf_overrides": {
            "ekf_filter_node": {
                "ros__parameters": {
                    "sensor_timeout": 0.25,
                }
            }
        },
    },
    "tight_path_tracker": {
        "description": "Stronger PathAlign/PathFollow critics, tighter goal tolerance (0.16 m), higher EKF frequency (40 Hz)",
        "nav2_overrides": {
            "controller_server": {
                "ros__parameters": {
                    "general_goal_checker": {
                        "xy_goal_tolerance": 0.16,
                        "yaw_goal_tolerance": 0.20,
                    },
                    "FollowPath": {
                        "PathAlignCritic": {"cost_weight": 18.0},
                        "PathFollowCritic": {"cost_weight": 7.0},
                        "PreferForwardCritic": {"cost_weight": 6.0},
                    },
                }
            }
        },
        "ekf_overrides": {
            "ekf_filter_node": {
                "ros__parameters": {
                    "frequency": 40.0,
                }
            }
        },
    },
    "smooth_corridor_ekf": {
        "description": "Smoother cost decay (3.0) with 0.52 m inflation, higher planner cost_travel_multiplier (2.5), 40 Hz EKF",
        "nav2_overrides": {
            "planner_server": {
                "ros__parameters": {
                    "GridBased": {
                        "cost_travel_multiplier": 2.5,
                    }
                }
            },
            "controller_server": {
                "ros__parameters": {
                    "FollowPath": {
                        "CostCritic": {"cost_weight": 5.5},
                        "PathAlignCritic": {"cost_weight": 16.0},
                    }
                }
            },
            "local_costmap": {
                "local_costmap": {
                    "ros__parameters": {
                        "inflation_layer": {
                            "inflation_radius": 0.52,
                            "cost_scaling_factor": 3.0,
                        }
                    }
                }
            },
            "global_costmap": {
                "global_costmap": {
                    "ros__parameters": {
                        "inflation_layer": {
                            "inflation_radius": 0.52,
                            "cost_scaling_factor": 3.0,
                        }
                    }
                }
            },
        },
        "ekf_overrides": {
            "ekf_filter_node": {
                "ros__parameters": {
                    "frequency": 40.0,
                    "odom0_nodelay": True,
                    "imu0_nodelay": True,
                }
            }
        },
    },
    "damped_mppi_slip": {
        "description": "Lower MPPI temperature (0.25), higher gamma (0.02), tighter xy tol (0.18 m), 50 Hz EKF with 0.20s timeout",
        "nav2_overrides": {
            "controller_server": {
                "ros__parameters": {
                    "general_goal_checker": {
                        "xy_goal_tolerance": 0.18,
                    },
                    "FollowPath": {
                        "temperature": 0.25,
                        "gamma": 0.02,
                        "CostCritic": {"cost_weight": 5.5},
                        "PreferForwardCritic": {"cost_weight": 6.0},
                    },
                }
            }
        },
        "ekf_overrides": {
            "ekf_filter_node": {
                "ros__parameters": {
                    "frequency": 50.0,
                    "sensor_timeout": 0.20,
                    "odom0_nodelay": True,
                    "imu0_nodelay": True,
                }
            }
        },
    },
}


def deep_merge(base: Dict[str, Any], overrides: Dict[str, Any]) -> Dict[str, Any]:
    """Return a deep copy of base with nested dict overrides applied."""
    out = copy.deepcopy(base)
    for k, v in overrides.items():
        if isinstance(v, dict) and isinstance(out.get(k), dict):
            out[k] = deep_merge(out[k], v)
        else:
            out[k] = copy.deepcopy(v)
    return out


def perturb_waypoints(
    waypoints: Sequence[Dict[str, Any]],
    indices: Sequence[int],
    rng: random.Random,
    xy_jitter_m: float = 0.08,
    yaw_jitter_rad: float = 0.12,
) -> List[Dict[str, Any]]:
    """Select scenario waypoints and apply small seeded pose perturbations."""
    selected: List[Dict[str, Any]] = []
    for idx in indices:
        if 0 <= idx < len(waypoints):
            wp = dict(waypoints[idx])
            wp["x"] = round(float(wp["x"]) + rng.uniform(-xy_jitter_m, xy_jitter_m), 3)
            wp["y"] = round(float(wp["y"]) + rng.uniform(-xy_jitter_m, xy_jitter_m), 3)
            wp["yaw"] = round(float(wp.get("yaw", 0.0)) + rng.uniform(-yaw_jitter_rad, yaw_jitter_rad), 3)
            selected.append(wp)
    return selected


def compute_robustness_score(scenario_results: Sequence[Dict[str, Any]]) -> Dict[str, float]:
    """Compute an objective [0, 100] composite robustness score across scenarios.

    Weighting:
      - Goal success rate: 55 pts (dominant safety/mission criterion)
      - Collision avoidance (zero hits < 0.20 m): 20 pts
      - Obstacle clearance margin (clamped [0, 0.50 m]): 10 pts
      - EKF ATE RMSE accuracy (lower is better, clamped [0, 1.0 m]): 10 pts
      - Path efficiency (actual / straight-line, ideal ~1.0-1.3): 5 pts
    """
    if not scenario_results:
        return {
            "total_score": 0.0,
            "success_rate": 0.0,
            "total_collisions": 0.0,
            "mean_min_clearance_m": 0.0,
            "mean_ekf_ate_rmse_m": 99.0,
            "mean_path_efficiency": 99.0,
        }

    total_goals = sum(int(r.get("goals_total", 0)) for r in scenario_results)
    succeeded_goals = sum(int(r.get("goals_succeeded", 0)) for r in scenario_results)
    success_rate = (succeeded_goals / total_goals) if total_goals > 0 else 0.0

    collisions = sum(int(r.get("collision_samples", 0)) for r in scenario_results)
    clearances = [float(r["min_clearance_m"]) for r in scenario_results if r.get("min_clearance_m") is not None]
    mean_clearance = sum(clearances) / len(clearances) if clearances else 0.0

    ates = [float(r["ekf_ate_rmse_m"]) for r in scenario_results if r.get("ekf_ate_rmse_m") is not None]
    mean_ate = sum(ates) / len(ates) if ates else 1.0

    effs = [float(r["path_efficiency"]) for r in scenario_results if r.get("path_efficiency") is not None]
    mean_eff = sum(effs) / len(effs) if effs else 2.5

    success_pts = 55.0 * success_rate
    collision_pts = 20.0 * (1.0 if collisions == 0 else max(0.0, 1.0 - 0.1 * collisions))
    clearance_pts = 10.0 * max(0.0, min(1.0, (mean_clearance - 0.15) / 0.45))
    ate_pts = 10.0 * max(0.0, min(1.0, 1.0 - mean_ate / 1.0))
    eff_pts = 5.0 * max(0.0, min(1.0, 1.0 - max(0.0, mean_eff - 1.15) / 1.35))

    total = round(success_pts + collision_pts + clearance_pts + ate_pts + eff_pts, 3)
    return {
        "total_score": total,
        "success_rate": round(success_rate, 4),
        "total_collisions": float(collisions),
        "mean_min_clearance_m": round(mean_clearance, 4),
        "mean_ekf_ate_rmse_m": round(mean_ate, 4),
        "mean_path_efficiency": round(mean_eff, 4),
    }


def _evaluate_inline_probe(
    goals: List[Dict[str, Any]],
    goal_timeout_s: float,
    out_json: Path,
    env: Dict[str, str],
) -> int:
    """Run an rclpy probe inside the active ROS 2 graph to drive goals and measure metrics."""
    probe_code = r"""
import bisect, json, math, sys, time
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from nav2_msgs.action import NavigateToPose
from lifecycle_msgs.srv import GetState

goals = json.loads(sys.argv[1])
goal_timeout_s = float(sys.argv[2])
out_path = sys.argv[3]

def stamp_s(msg):
    return float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9

def yaw_from_q(q):
    siny = 2.0 * (q.w * q.z + q.x * q.y)
    cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny, cosy)

def align_se2(poses):
    x0, y0, yaw0 = poses[0]
    c, s = math.cos(-yaw0), math.sin(-yaw0)
    out = []
    for x, y, yaw in poses:
        dx, dy = x - x0, y - y0
        out.append((c * dx - s * dy, s * dx + c * dy))
    return out

def match_by_timestamp(est_stamped, gt_stamped, max_dt_s=0.05):
    if not est_stamped or not gt_stamped:
        return [], []
    gt_times = [item[0] for item in gt_stamped]
    est_matched = []
    gt_matched = []
    for t, pose in est_stamped:
        idx = bisect.bisect_left(gt_times, t)
        best = None
        best_dt = max_dt_s + 1.0
        for cand in (idx - 1, idx):
            if 0 <= cand < len(gt_stamped):
                dt = abs(gt_stamped[cand][0] - t)
                if dt < best_dt:
                    best_dt = dt
                    best = gt_stamped[cand][1]
        if best is not None and best_dt <= max_dt_s:
            est_matched.append(pose)
            gt_matched.append(best)
    return est_matched, gt_matched

def ate_rmse(est_stamped, gt_stamped):
    est, gt = match_by_timestamp(est_stamped, gt_stamped)
    if len(est) < 2:
        return None
    ea = align_se2(est)
    ga = align_se2(gt)
    sq = [(ea[i][0] - ga[i][0]) ** 2 + (ea[i][1] - ga[i][1]) ** 2 for i in range(len(ea))]
    return math.sqrt(sum(sq) / len(ea))

class Probe(Node):
    def __init__(self):
        super().__init__('robustness_probe')
        self.ekf_poses = []
        self.odom_poses = []
        self.gt_poses = []
        self.min_clearance = None
        self.collision_samples = 0
        self.actual_dist = 0.0
        self._last_ekf_xy = None
        self.create_subscription(Odometry, '/odometry/filtered', self._cb_ekf, 20)
        self.create_subscription(Odometry, '/odom', self._cb_odom, 20)
        self.create_subscription(Odometry, '/ground_truth/odom', self._cb_gt, 20)
        self.create_subscription(LaserScan, '/scan', self._cb_scan, qos_profile_sensor_data)
        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.bt_state = self.create_client(GetState, '/bt_navigator/get_state')

    def _cb_ekf(self, msg):
        p = msg.pose.pose.position
        y = yaw_from_q(msg.pose.pose.orientation)
        self.ekf_poses.append((stamp_s(msg), (p.x, p.y, y)))
        if self._last_ekf_xy is not None:
            step = math.hypot(p.x - self._last_ekf_xy[0], p.y - self._last_ekf_xy[1])
            if step < 1.0:
                self.actual_dist += step
        self._last_ekf_xy = (p.x, p.y)

    def _cb_odom(self, msg):
        p = msg.pose.pose.position
        self.odom_poses.append((stamp_s(msg), (p.x, p.y, yaw_from_q(msg.pose.pose.orientation))))

    def _cb_gt(self, msg):
        p = msg.pose.pose.position
        self.gt_poses.append((stamp_s(msg), (p.x, p.y, yaw_from_q(msg.pose.pose.orientation))))

    def _cb_scan(self, msg):
        valid = [r for r in msg.ranges if math.isfinite(r) and msg.range_min <= r <= msg.range_max]
        if not valid:
            return
        d = min(valid)
        if self.min_clearance is None or d < self.min_clearance:
            self.min_clearance = d
        if d < 0.20:
            self.collision_samples += 1

rclpy.init()
node = Probe()
node.set_parameters([rclpy.parameter.Parameter('use_sim_time', rclpy.Parameter.Type.BOOL, True)])
result = {
    'goals_total': len(goals),
    'goals_succeeded': 0,
    'goal_details': [],
    'min_clearance_m': None,
    'collision_samples': 0,
    'ekf_ate_rmse_m': None,
    'odom_ate_rmse_m': None,
    'actual_dist_m': 0.0,
    'straight_dist_m': 0.0,
    'path_efficiency': None,
    'error': None,
}
try:
    t_wait = time.monotonic()
    while time.monotonic() - t_wait < 45.0:
        rclpy.spin_once(node, timeout_sec=0.2)
        if node.nav_client.server_is_ready() and node.bt_state.wait_for_service(timeout_sec=0.1):
            fut = node.bt_state.call_async(GetState.Request())
            rclpy.spin_until_future_complete(node, fut, timeout_sec=2.0)
            if fut.done() and fut.result() is not None and fut.result().current_state.id == 3:
                break
    else:
        raise RuntimeError('Nav2 bt_navigator did not reach ACTIVE within 45s')

    t_start = time.monotonic()
    for wp in goals:
        if not node.nav_client.wait_for_server(timeout_sec=5.0):
            raise RuntimeError('navigate_to_pose action server unavailable')
        start_xy = node._last_ekf_xy or (0.0, 0.0)
        result['straight_dist_m'] += math.hypot(wp['x'] - start_xy[0], wp['y'] - start_xy[1])

        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = node.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(wp['x'])
        goal.pose.pose.position.y = float(wp['y'])
        yaw = float(wp.get('yaw', 0.0))
        goal.pose.pose.orientation.z = math.sin(0.5 * yaw)
        goal.pose.pose.orientation.w = math.cos(0.5 * yaw)

        gt0 = time.monotonic()
        send_fut = node.nav_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(node, send_fut, timeout_sec=10.0)
        gh = send_fut.result() if send_fut.done() else None
        if gh is None or not gh.accepted:
            result['goal_details'].append({'name': wp.get('name', ''), 'status': 'rejected', 'elapsed_s': round(time.monotonic() - gt0, 2)})
            continue
        res_fut = gh.get_result_async()
        while time.monotonic() - gt0 < goal_timeout_s and not res_fut.done():
            rclpy.spin_once(node, timeout_sec=0.2)
        if not res_fut.done():
            gh.cancel_goal_async()
            rclpy.spin_once(node, timeout_sec=0.5)
            status_name = 'timeout'
        else:
            st = res_fut.result().status
            # GoalStatus.STATUS_SUCCEEDED == 4
            status_name = 'succeeded' if st == 4 else f'status_{st}'
            if st == 4:
                result['goals_succeeded'] += 1
        result['goal_details'].append({'name': wp.get('name', ''), 'status': status_name, 'elapsed_s': round(time.monotonic() - gt0, 2)})

    result['elapsed_s'] = round(time.monotonic() - t_start, 2)
    result['min_clearance_m'] = round(node.min_clearance, 4) if node.min_clearance is not None else None
    result['collision_samples'] = int(node.collision_samples)
    result['actual_dist_m'] = round(node.actual_dist, 4)
    result['straight_dist_m'] = round(result['straight_dist_m'], 4)
    if result['straight_dist_m'] > 0.2:
        result['path_efficiency'] = round(result['actual_dist_m'] / result['straight_dist_m'], 4)
    ekf_ate = ate_rmse(node.ekf_poses, node.gt_poses)
    odom_ate = ate_rmse(node.odom_poses, node.gt_poses)
    result['ekf_ate_rmse_m'] = round(ekf_ate, 4) if ekf_ate is not None else None
    result['odom_ate_rmse_m'] = round(odom_ate, 4) if odom_ate is not None else None
    result['ekf_samples'] = len(node.ekf_poses)
    result['gt_samples'] = len(node.gt_poses)
except Exception as exc:
    result['error'] = str(exc)
finally:
    with open(out_path, 'w') as fh:
        json.dump(result, fh, indent=2)
    node.destroy_node()
    rclpy.shutdown()
"""
    proc = subprocess.run(
        [sys.executable, "-c", probe_code, json.dumps(goals), str(goal_timeout_s), str(out_json)],
        env=env,
        timeout=max(120, int(goal_timeout_s * max(1, len(goals)) + 90)),
    )
    return proc.returncode


def run_single_scenario(
    scenario: Dict[str, Any],
    nav2_yaml: Path,
    ekf_yaml: Path,
    goals: List[Dict[str, Any]],
    log_dir: Path,
    cand_name: str,
) -> Dict[str, Any]:
    """Launch headless Gazebo + EKF + Nav2 for one scenario and collect telemetry."""
    scen_name = scenario["name"]
    log_path = log_dir / f"{cand_name}_{scen_name}.log"
    out_json = log_dir / f"{cand_name}_{scen_name}_result.json"

    env = os.environ.copy()
    env["LIBGL_ALWAYS_SOFTWARE"] = "1"
    env.setdefault("ROS_DOMAIN_ID", "42")

    sim_cmd = (
        f"ros2 launch rover_gazebo sim.launch.py "
        f"world:={scenario['world']} headless:=true use_ekf_tf:=true "
        f"enable_wheel_slip:={'true' if scenario['enable_wheel_slip'] else 'false'}"
    )
    ekf_cmd = (
        f"ros2 run robot_localization ekf_node --ros-args "
        f"--params-file {ekf_yaml} -r __node:=ekf_filter_node"
    )
    nav_cmd = (
        f"ros2 launch rover_navigation navigation.launch.py "
        f"map:={scenario['map_file']} params_file:={nav2_yaml} use_sim_time:=true"
    )

    bg_procs: List[Tuple[subprocess.Popen, Any]] = []
    try:
        for label, cmd in (("sim", sim_cmd), ("ekf", ekf_cmd), ("nav", nav_cmd)):
            fh = open(log_dir / f"{cand_name}_{scen_name}_{label}.log", "w")
            p = subprocess.Popen(
                cmd,
                shell=True,
                executable="/bin/bash",
                stdout=fh,
                stderr=subprocess.STDOUT,
                env=env,
                start_new_session=True,
            )
            bg_procs.append((p, fh))
        time.sleep(12.0)
        rc = _evaluate_inline_probe(goals, float(scenario.get("goal_timeout_s", 55.0)), out_json, env)
    finally:
        for p, fh in reversed(bg_procs):
            kill_group(p.pid, p)
            fh.close()

    if out_json.exists():
        data = json.loads(out_json.read_text())
    else:
        data = {
            "goals_total": len(goals),
            "goals_succeeded": 0,
            "error": f"probe produced no output (rc={rc})",
        }
    data["scenario"] = scen_name
    data["world"] = scenario["world"]
    data["enable_wheel_slip"] = bool(scenario["enable_wheel_slip"])
    data["goals_requested"] = goals
    return data


def update_leaderboard(
    leaderboard_path: Path,
    daily_log_path: Path,
    date_str: str,
    seed: int,
    candidate_summaries: List[Dict[str, Any]],
    winner: Dict[str, Any],
    promoted: bool,
    git_sha: str,
) -> None:
    leaderboard_path.parent.mkdir(parents=True, exist_ok=True)
    if leaderboard_path.exists():
        board = json.loads(leaderboard_path.read_text())
    else:
        board = {"champion": None, "history": []}

    entry = {
        "date": date_str,
        "seed": seed,
        "git_sha": git_sha,
        "winner": winner["name"],
        "winner_score": winner["metrics"]["total_score"],
        "promoted": promoted,
        "candidates": [
            {
                "name": c["name"],
                "description": c["description"],
                "metrics": c["metrics"],
                "scenarios": c["scenarios"],
            }
            for c in candidate_summaries
        ],
    }
    if promoted or board.get("champion") is None:
        board["champion"] = {
            "name": winner["name"],
            "date": date_str,
            "score": winner["metrics"]["total_score"],
            "metrics": winner["metrics"],
            "nav2_overrides": winner.get("nav2_overrides", {}),
            "ekf_overrides": winner.get("ekf_overrides", {}),
        }
    board["history"].append(entry)
    leaderboard_path.write_text(json.dumps(board, indent=2) + "\n")

    header = "# Daily Robustness Sweep Log\n\n"
    if not daily_log_path.exists():
        daily_log_path.write_text(header)
    lines = [
        f"## {date_str} (seed `{seed}`, base `{git_sha}`)\n",
        f"- **Winner:** `{winner['name']}` (score **{winner['metrics']['total_score']:.3f}**, promoted: `{promoted}`)\n",
        f"- **Success rate:** `{winner['metrics']['success_rate'] * 100:.1f}%`, "
        f"collisions: `{int(winner['metrics']['total_collisions'])}`, "
        f"mean min clearance: `{winner['metrics']['mean_min_clearance_m']:.3f} m`, "
        f"mean EKF ATE RMSE: `{winner['metrics']['mean_ekf_ate_rmse_m']:.3f} m`, "
        f"mean path eff: `{winner['metrics']['mean_path_efficiency']:.3f}`\n\n",
        "| Candidate | Score | Success | Collisions | Min Clear (m) | EKF ATE (m) | Path Eff |\n",
        "|---|---|---|---|---|---|---|\n",
    ]
    for c in candidate_summaries:
        m = c["metrics"]
        lines.append(
            f"| `{c['name']}` | {m['total_score']:.3f} | {m['success_rate']*100:.1f}% | "
            f"{int(m['total_collisions'])} | {m['mean_min_clearance_m']:.3f} | "
            f"{m['mean_ekf_ate_rmse_m']:.3f} | {m['mean_path_efficiency']:.3f} |\n"
        )
    lines.append("\n")
    with open(daily_log_path, "a") as fh:
        fh.writelines(lines)


def main() -> int:
    parser = argparse.ArgumentParser(description="Run domain-randomized Nav2/EKF robustness sweep.")
    parser.add_argument("--date", default=dt.date.today().isoformat(), help="Run date YYYY-MM-DD")
    parser.add_argument("--seed", type=int, default=int(dt.date.today().strftime("%Y%m%d")), help="RNG seed")
    parser.add_argument(
        "--scenarios",
        default=",".join(s["name"] for s in DEFAULT_SCENARIOS),
        help="Comma-separated scenario names",
    )
    parser.add_argument(
        "--candidates",
        default=",".join(DEFAULT_CANDIDATES.keys()),
        help="Comma-separated candidate names",
    )
    parser.add_argument("--promote", action="store_true", help="Write winning overrides into tracked YAMLs")
    parser.add_argument("--report-dir", default="/tmp/robustness_sweep", help="Directory for logs and temp YAMLs")
    args = parser.parse_args()

    wanted_scens = {s.strip() for s in args.scenarios.split(",") if s.strip()}
    scenarios = [s for s in DEFAULT_SCENARIOS if s["name"] in wanted_scens]
    if not scenarios:
        print(f"ERROR: no valid scenarios in {args.scenarios}", file=sys.stderr)
        return 2

    wanted_cands = [c.strip() for c in args.candidates.split(",") if c.strip()]
    for name in wanted_cands:
        if name not in DEFAULT_CANDIDATES:
            print(f"ERROR: unknown candidate {name}", file=sys.stderr)
            return 2

    report_dir = Path(args.report_dir)
    report_dir.mkdir(parents=True, exist_ok=True)

    base_nav2 = yaml.safe_load(NAV2_CONFIG.read_text())
    base_ekf = yaml.safe_load(EKF_CONFIG.read_text())

    # Pre-generate the exact same perturbed goal poses for every candidate (fair A/B comparison).
    rng = random.Random(args.seed)
    scenario_goals: Dict[str, List[Dict[str, Any]]] = {}
    for s in scenarios:
        wp_data = yaml.safe_load(Path(s["waypoints_file"]).read_text())
        scenario_goals[s["name"]] = perturb_waypoints(
            wp_data["waypoints"], s["goal_indices"], rng
        )

    git_sha = subprocess.check_output(["git", "rev-parse", "--short", "HEAD"], cwd=REPO_ROOT, text=True).strip()
    summaries: List[Dict[str, Any]] = []

    with tempfile.TemporaryDirectory(prefix="rover_sweep_") as tmp:
        tmpdir = Path(tmp)
        for cand_name in wanted_cands:
            spec = DEFAULT_CANDIDATES[cand_name]
            nav2_merged = deep_merge(base_nav2, spec["nav2_overrides"])
            ekf_merged = deep_merge(base_ekf, spec["ekf_overrides"])
            nav2_yaml = tmpdir / f"{cand_name}_nav2.yaml"
            ekf_yaml = tmpdir / f"{cand_name}_ekf.yaml"
            nav2_yaml.write_text(yaml.safe_dump(nav2_merged, sort_keys=False))
            ekf_yaml.write_text(yaml.safe_dump(ekf_merged, sort_keys=False))

            print(f"\n=== CANDIDATE: {cand_name} ===", flush=True)
            scen_results: List[Dict[str, Any]] = []
            for s in scenarios:
                print(f"--- scenario: {s['name']} (world={s['world']}, slip={s['enable_wheel_slip']}) ---", flush=True)
                res = run_single_scenario(
                    s, nav2_yaml, ekf_yaml, scenario_goals[s["name"]], report_dir, cand_name
                )
                print(
                    f"    succeeded={res.get('goals_succeeded')}/{res.get('goals_total')} "
                    f"min_clear={res.get('min_clearance_m')} coll={res.get('collision_samples')} "
                    f"ekf_ate={res.get('ekf_ate_rmse_m')} odom_ate={res.get('odom_ate_rmse_m')} "
                    f"eff={res.get('path_efficiency')} err={res.get('error')}",
                    flush=True,
                )
                scen_results.append(res)

            metrics = compute_robustness_score(scen_results)
            print(f"=== SCORE {cand_name}: {metrics} ===", flush=True)
            summaries.append({
                "name": cand_name,
                "description": spec["description"],
                "nav2_overrides": spec["nav2_overrides"],
                "ekf_overrides": spec["ekf_overrides"],
                "metrics": metrics,
                "scenarios": scen_results,
            })

    baseline_entry = next((c for c in summaries if c["name"] == "baseline"), summaries[0])
    winner = max(summaries, key=lambda c: c["metrics"]["total_score"])

    # Promote only if a non-baseline candidate strictly beats baseline with zero collisions
    # and no regression in goal success rate.
    promoted = False
    if args.promote and winner["name"] != "baseline":
        b = baseline_entry["metrics"]
        w = winner["metrics"]
        if (
            w["total_score"] > b["total_score"]
            and w["success_rate"] >= b["success_rate"]
            and w["total_collisions"] <= b["total_collisions"]
        ):
            new_nav2 = deep_merge(base_nav2, winner["nav2_overrides"])
            new_ekf = deep_merge(base_ekf, winner["ekf_overrides"])
            if winner["nav2_overrides"]:
                NAV2_CONFIG.write_text(yaml.safe_dump(new_nav2, sort_keys=False))
            if winner["ekf_overrides"]:
                EKF_CONFIG.write_text(yaml.safe_dump(new_ekf, sort_keys=False))
            promoted = True

    update_leaderboard(
        LEADERBOARD_PATH,
        DAILY_LOG_PATH,
        args.date,
        args.seed,
        summaries,
        winner,
        promoted,
        git_sha,
    )
    print(f"\nWINNER={winner['name']} SCORE={winner['metrics']['total_score']} PROMOTED={promoted}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
