#!/usr/bin/env python3
"""Headless live verification harness for ros2-slam-rover v4/v5 stacks.

Runs real Gazebo + ROS 2 launches in isolated process groups and checks live telemetry.
Requires the ROS 2 environment (and this workspace's install/setup.bash) to be sourced.

Usage:
    python3 tools/live_verify.py apartment_stack
    python3 tools/live_verify.py warehouse_stack --report-dir artifacts
    python3 tools/live_verify.py multirobot
    python3 tools/live_verify.py all

Scenarios:
    apartment_stack  full_autonomy.launch.py (apartment): PATROL, movement, markers, battery,
                     RGB-D camera, dashboard HTTP /api/state + /api/map + POST /api/command
    warehouse_stack  full_autonomy.launch.py world:=warehouse: 6 semantic zones (12 markers),
                     PATROL movement, dashboard
    multirobot       multirobot_warehouse.launch.py: isolated /rover_1/* and /rover_2/* topics;
                     drives rover_1 via /rover_1/cmd_vel and checks rover_2 stays still
    fleet            multirobot + fleet_dispatcher: dispatches JSON tasks to both rovers and
                     checks goal completion, goal error, and separation safety telemetry
    ros2_control     full_autonomy with use_ros2_control:=true: controllers active,
                     /joint_states wheel motion, /odom + EKF /odometry/filtered motion, TF, PATROL
                     (needs an environment with gz_ros2_control)
"""
import argparse
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import threading
import time
import urllib.request

REPO_ROOT = Path(__file__).resolve().parents[1]


def _group_alive(pgid: int) -> bool:
    try:
        os.killpg(pgid, 0)
    except ProcessLookupError:
        return False
    except PermissionError:
        return True
    return True


def kill_group(pgid: int) -> None:
    if not _group_alive(pgid):
        return
    for sig, wait_s in ((signal.SIGINT, 6.0), (signal.SIGTERM, 3.0), (signal.SIGKILL, 2.0)):
        try:
            os.killpg(pgid, sig)
        except ProcessLookupError:
            return
        deadline = time.monotonic() + wait_s
        while time.monotonic() < deadline:
            if not _group_alive(pgid):
                return
            time.sleep(0.1)
    try:
        os.killpg(pgid, signal.SIGKILL)
    except ProcessLookupError:
        pass


def start_launch(cmd: str, log_path: Path, env: dict) -> tuple[subprocess.Popen, object]:
    log_path.parent.mkdir(parents=True, exist_ok=True)
    logf = open(log_path, "w")
    proc = subprocess.Popen(
        cmd,
        shell=True,
        executable="/bin/bash",
        stdout=logf,
        stderr=subprocess.STDOUT,
        start_new_session=True,
        env=env,
    )
    return proc, logf


def http_json(url: str, timeout: float = 3.0):
    with urllib.request.urlopen(url, timeout=timeout) as resp:
        return json.loads(resp.read().decode())


def http_post_json(url: str, payload: dict, timeout: float = 3.0):
    req = urllib.request.Request(
        url,
        data=json.dumps(payload).encode(),
        headers={"Content-Type": "application/json"},
        method="POST",
    )
    with urllib.request.urlopen(req, timeout=timeout) as resp:
        return json.loads(resp.read().decode())


def verify_stack(world: str, port: int, expected_markers: int, log_path: Path) -> dict:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import BatteryState, Image
    from std_msgs.msg import String
    from visualization_msgs.msg import MarkerArray

    env = os.environ.copy()
    cmd = (
        "ros2 launch rover_bringup full_autonomy.launch.py "
        f"headless:=true use_rviz:=false world:={world} dashboard_port:={port}"
    )
    proc, logf = start_launch(cmd, log_path, env)
    result = {"scenario": f"{world}_stack", "passed": False, "port": port, "log": str(log_path)}
    rclpy.init()
    node = Node("live_verify_stack")
    state = {"odom": 0, "state": set(), "markers": 0, "battery": 0, "camera": 0}
    pose = {"x": 0.0, "y": 0.0}
    try:
        def _odom(m: Odometry):
            state["odom"] += 1
            pose["x"] = float(m.pose.pose.position.x)
            pose["y"] = float(m.pose.pose.position.y)

        node.create_subscription(Odometry, "/odometry/filtered", _odom, 10)
        node.create_subscription(String, "/mission_state", lambda m: state["state"].add(m.data), 10)
        node.create_subscription(MarkerArray, "/semantic_markers", lambda m: state.__setitem__("markers", len(m.markers)), 10)
        node.create_subscription(BatteryState, "/battery_state", lambda m: state.__setitem__("battery", state["battery"] + 1), 10)
        node.create_subscription(Image, "/camera/image", lambda m: state.__setitem__("camera", state["camera"] + 1), qos_profile_sensor_data)

        t0 = time.monotonic()
        moved = 0.0
        dashboard_ok = False
        while time.monotonic() - t0 < 85.0:
            rclpy.spin_once(node, timeout_sec=0.1)
            moved = max(moved, math.hypot(pose["x"], pose["y"]))
            if not dashboard_ok and time.monotonic() - t0 > 10.0:
                try:
                    with urllib.request.urlopen(f"http://127.0.0.1:{port}/", timeout=2) as r:
                        html = r.read().decode()
                    dashboard_ok = "Rover Operator Dashboard" in html
                except Exception:
                    pass
            if (
                state["odom"] > 20
                and state["markers"] >= expected_markers
                and state["battery"] > 0
                and state["camera"] > 0
                and ({"PATROL", "PREEMPT_LOW_BATTERY"} & state["state"])
                and moved > 0.8
                and dashboard_ok
            ):
                break

        # Dashboard API checks
        api_ok = False
        map_ok = False
        cmd_ack = None
        try:
            api_state = http_json(f"http://127.0.0.1:{port}/api/state")
            api_ok = api_state.get("mission_state") in ("PATROL", "PREEMPT_LOW_BATTERY") and api_state.get("battery_soc") is not None
            api_map = http_json(f"http://127.0.0.1:{port}/api/map")
            map_ok = bool(api_map.get("width", 0) > 50 and api_map.get("height", 0) > 50)
            cmd_ack = http_post_json(f"http://127.0.0.1:{port}/api/command", {"command": "return to the dock"})
        except Exception as exc:  # noqa: BLE001
            result["dashboard_error"] = str(exc)

        result.update({
            "odom_msgs": state["odom"],
            "mission_states": sorted(state["state"]),
            "markers": state["markers"],
            "battery_msgs": state["battery"],
            "camera_msgs": state["camera"],
            "max_displacement_m": round(moved, 3),
            "dashboard_html": dashboard_ok,
            "dashboard_api": api_ok,
            "dashboard_map": map_ok,
            "dashboard_command_ack": cmd_ack,
        })
        checks = [
            state["odom"] > 20,
            state["markers"] >= expected_markers,
            state["battery"] > 0,
            state["camera"] > 0,
            bool({"PATROL", "PREEMPT_LOW_BATTERY"} & state["state"]),
            moved > 0.8,
            dashboard_ok,
            api_ok,
            map_ok,
            bool(cmd_ack and cmd_ack.get("ok")),
        ]
        result["passed"] = all(checks)
        if not result["passed"]:
            result["failed_checks"] = [i for i, ok in enumerate(checks) if not ok]
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        kill_group(proc.pid)
        try:
            proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            pass
        logf.close()
    return result


def verify_multirobot(log_path: Path) -> dict:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Imu, LaserScan

    env = os.environ.copy()
    cmd = "ros2 launch rover_bringup multirobot_warehouse.launch.py headless:=true"
    proc, logf = start_launch(cmd, log_path, env)
    result = {"scenario": "multirobot", "passed": False, "log": str(log_path)}
    rclpy.init()
    node = Node("live_verify_multirobot")
    poses = {"rover_1": None, "rover_2": None}
    seen = {k: 0 for k in ("r1_scan", "r2_scan", "r1_imu", "r2_imu")}
    pub1 = node.create_publisher(Twist, "/rover_1/cmd_vel", 10)
    try:
        for name in ("rover_1", "rover_2"):
            def _mk(n):
                def _cb(m: Odometry):
                    p = m.pose.pose.position
                    poses[n] = (float(p.x), float(p.y))
                return _cb
            node.create_subscription(Odometry, f"/{name}/odom", _mk(name), 10)
        node.create_subscription(LaserScan, "/rover_1/scan", lambda m: seen.__setitem__("r1_scan", seen["r1_scan"] + 1), qos_profile_sensor_data)
        node.create_subscription(LaserScan, "/rover_2/scan", lambda m: seen.__setitem__("r2_scan", seen["r2_scan"] + 1), qos_profile_sensor_data)
        node.create_subscription(Imu, "/rover_1/imu", lambda m: seen.__setitem__("r1_imu", seen["r1_imu"] + 1), qos_profile_sensor_data)
        node.create_subscription(Imu, "/rover_2/imu", lambda m: seen.__setitem__("r2_imu", seen["r2_imu"] + 1), qos_profile_sensor_data)

        t0 = time.monotonic()
        while time.monotonic() - t0 < 45.0:
            rclpy.spin_once(node, timeout_sec=0.05)
            if all(v is not None for v in poses.values()) and all(v > 5 for v in seen.values()):
                break
        if any(v is None for v in poses.values()):
            result["error"] = "odometry did not arrive for both rovers within timeout"
            result["topic_counts"] = seen
            return result

        start1, start2 = poses["rover_1"], poses["rover_2"]
        drive_end = time.monotonic() + 4.0
        while time.monotonic() < drive_end:
            tw = Twist()
            tw.linear.x = 0.22
            tw.angular.z = 0.25
            pub1.publish(tw)
            rclpy.spin_once(node, timeout_sec=0.05)
        pub1.publish(Twist())
        for _ in range(20):
            rclpy.spin_once(node, timeout_sec=0.05)
        end1, end2 = poses["rover_1"], poses["rover_2"]
        # Move rover_2 briefly to prove bidirectional namespaced control.
        pub2 = node.create_publisher(Twist, "/rover_2/cmd_vel", 10)
        drive_end = time.monotonic() + 3.0
        while time.monotonic() < drive_end:
            tw = Twist()
            tw.linear.x = -0.18
            tw.angular.z = -0.2
            pub2.publish(tw)
            rclpy.spin_once(node, timeout_sec=0.05)
        pub2.publish(Twist())
        for _ in range(20):
            rclpy.spin_once(node, timeout_sec=0.05)
        end2_after = poses["rover_2"]

        d1 = math.hypot(end1[0] - start1[0], end1[1] - start1[1]) if start1 and end1 else 0.0
        d2 = math.hypot(end2[0] - start2[0], end2[1] - start2[1]) if start2 and end2 else 0.0
        d2_after = math.hypot(end2_after[0] - end2[0], end2_after[1] - end2[1])
        result.update({
            "topic_counts": seen,
            "rover_1_displacement_m": round(d1, 3),
            "rover_2_displacement_during_r1_m": round(d2, 3),
            "rover_2_displacement_after_own_cmd_m": round(d2_after, 3),
        })
        checks = [
            all(v > 5 for v in seen.values()),
            d1 > 0.4,
            d2 < 0.05,
            d2_after > 0.2,
        ]
        result["passed"] = all(checks)
        if not result["passed"]:
            result["failed_checks"] = [i for i, ok in enumerate(checks) if not ok]
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        kill_group(proc.pid)
        try:
            proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            pass
        logf.close()
    return result


def verify_fleet(log_path: Path) -> dict:
    import rclpy
    from rclpy.node import Node
    from nav_msgs.msg import Odometry
    from std_msgs.msg import String

    env = os.environ.copy()
    sim_proc, sim_logf = start_launch(
        "ros2 launch rover_bringup multirobot_warehouse.launch.py headless:=true",
        log_path,
        env,
    )
    fleet_log = log_path.with_name(log_path.stem + "_fleet.log")
    fleet_proc, fleet_logf = start_launch(
        "ros2 run rover_mission fleet_dispatcher",
        fleet_log,
        env,
    )
    result = {"scenario": "fleet", "passed": False, "log": str(log_path), "fleet_log": str(fleet_log)}
    rclpy.init()
    node = Node("live_verify_fleet")
    pub = node.create_publisher(String, "/fleet_task", 10)
    odom = {"rover_1": None, "rover_2": None}
    statuses = []
    try:
        for name in ("rover_1", "rover_2"):
            def _mk(n):
                def _cb(m: Odometry):
                    p = m.pose.pose.position
                    odom[n] = (float(p.x), float(p.y))
                return _cb
            node.create_subscription(Odometry, f"/{name}/odom", _mk(name), 10)
        node.create_subscription(
            String,
            "/fleet_status",
            lambda m: statuses.append(json.loads(m.data)),
            10,
        )

        t0 = time.monotonic()
        while time.monotonic() - t0 < 45.0:
            rclpy.spin_once(node, timeout_sec=0.05)
            if all(v is not None for v in odom.values()) and statuses:
                break
        if any(v is None for v in odom.values()):
            result["error"] = "multirobot odometry unavailable"
            return result

        def _is_healthy():
            # Wait for both rovers and the dispatcher to be alive (status telemetry).
            return len(statuses) >= 2 and all(v is not None for v in odom.values())

        while time.monotonic() - t0 < 55.0 and not _is_healthy():
            rclpy.spin_once(node, timeout_sec=0.05)
        payload = {
            "tasks": [
                {"id": "r1_lane", "rover": "rover_1", "frame": "local", "x": 3.0, "y": 0.0},
                {"id": "r2_lane", "rover": "rover_2", "frame": "local", "x": -3.0, "y": 0.0},
            ]
        }
        task_msg = String()
        task_msg.data = json.dumps(payload)
        for _ in range(5):
            pub.publish(task_msg)
            rclpy.spin_once(node, timeout_sec=0.1)

        deadline = time.monotonic() + 50.0
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.05)
            if statuses:
                done_ids = {c.get("task_id") for c in statuses[-1].get("completed", [])}
                if {"r1_lane", "r2_lane"}.issubset(done_ids):
                    break

        final = statuses[-1] if statuses else {}
        done_ids = sorted({c.get("task_id") for s in statuses for c in s.get("completed", [])})
        seps = [s["min_separation_m"] for s in statuses if s.get("min_separation_m") is not None]
        all_safe = all(bool(s.get("safe")) for s in statuses)
        final_odom = dict(odom)
        result.update({
            "status_msgs": len(statuses),
            "completed_tasks": done_ids,
            "min_separation_m": round(min(seps), 3) if seps else None,
            "always_safe": all_safe,
            "rover_1_final_odom": [round(v, 3) for v in final_odom["rover_1"]] if final_odom["rover_1"] else None,
            "rover_2_final_odom": [round(v, 3) for v in final_odom["rover_2"]] if final_odom["rover_2"] else None,
        })
        err1 = math.hypot(final_odom["rover_1"][0] - 3.0, final_odom["rover_1"][1]) if final_odom["rover_1"] else 99.0
        err2 = math.hypot(final_odom["rover_2"][0] + 3.0, final_odom["rover_2"][1]) if final_odom["rover_2"] else 99.0
        result["goal_errors_m"] = {"rover_1": round(err1, 3), "rover_2": round(err2, 3)}
        checks = [
            {"r1_lane", "r2_lane"}.issubset(set(done_ids)),
            all_safe,
            bool(seps) and min(seps) > 0.85,
            err1 < 0.35 and err2 < 0.35,
        ]
        result["passed"] = all(checks)
        if not result["passed"]:
            result["failed_checks"] = [i for i, ok in enumerate(checks) if not ok]
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        kill_group(fleet_proc.pid)
        kill_group(sim_proc.pid)
        for proc, logf in ((fleet_proc, fleet_logf), (sim_proc, sim_logf)):
            try:
                proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                pass
            logf.close()
    return result


def verify_ros2_control(log_path: Path) -> dict:
    """Validate use_ros2_control:=true live: gz_ros2_control + diff_drive_controller + Nav2 + EKF."""
    import rclpy
    from rclpy.node import Node
    from controller_manager_msgs.srv import ListControllers
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import JointState
    from std_msgs.msg import String
    import tf2_ros

    env = os.environ.copy()
    cmd = (
        "ros2 launch rover_bringup full_autonomy.launch.py use_ros2_control:=true "
        "headless:=true world:=apartment enable_dashboard:=false"
    )
    proc, logf = start_launch(cmd, log_path, env)
    result = {"scenario": "ros2_control", "passed": False, "log": str(log_path)}
    rclpy.init()
    node = Node("live_verify_ros2_control")
    poses = {"odom": None, "filtered": None}
    counts = {"odom": 0, "filtered": 0, "joint_states": 0}
    max_wheel_vel = [0.0]
    states = set()

    def _mk(src):
        def _cb(m: Odometry) -> None:
            counts[src] += 1
            p = m.pose.pose.position
            poses[src] = (float(p.x), float(p.y))
        return _cb

    node.create_subscription(Odometry, "/odom", _mk("odom"), 10)
    node.create_subscription(Odometry, "/odometry/filtered", _mk("filtered"), 10)

    def _joint_cb(m: JointState) -> None:
        counts["joint_states"] += 1
        if m.velocity:
            max_wheel_vel[0] = max(max_wheel_vel[0], max(abs(float(v)) for v in m.velocity))

    node.create_subscription(JointState, "/joint_states", _joint_cb, 10)
    node.create_subscription(String, "/mission_state", lambda m: states.add(m.data), 10)
    tf_buffer = tf2_ros.Buffer()
    _tf_listener = tf2_ros.TransformListener(tf_buffer, node)
    client = node.create_client(ListControllers, "/controller_manager/list_controllers")
    controllers = {}
    try:
        t0 = time.monotonic()
        while time.monotonic() - t0 < 95.0:
            rclpy.spin_once(node, timeout_sec=0.05)
            if (
                counts["odom"] > 20
                and counts["filtered"] > 20
                and counts["joint_states"] > 5
                and poses["odom"] is not None
                and poses["filtered"] is not None
                and math.hypot(*poses["filtered"]) > 0.8
                and max_wheel_vel[0] > 1.0
                and "PATROL" in states
            ):
                break

        # Query controller_manager lifecycle states
        if client.wait_for_service(timeout_sec=10.0):
            fut = client.call_async(ListControllers.Request())
            deadline = time.monotonic() + 10.0
            while not fut.done() and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.05)
            if fut.done() and fut.result() is not None:
                controllers = {c.name: c.state for c in fut.result().controller}

        tf_ok = False
        try:
            tf_ok = tf_buffer.can_transform("odom", "base_footprint", rclpy.time.Time())
        except Exception:
            pass

        disp_odom = math.hypot(*poses["odom"]) if poses["odom"] else 0.0
        disp_filt = math.hypot(*poses["filtered"]) if poses["filtered"] else 0.0
        result.update({
            "counts": counts,
            "controllers": controllers,
            "mission_states": sorted(states),
            "max_wheel_vel_rad_s": round(max_wheel_vel[0], 3),
            "odom_displacement_m": round(disp_odom, 3),
            "filtered_displacement_m": round(disp_filt, 3),
            "ekf_tf_odom_base_footprint": tf_ok,
        })
        checks = [
            controllers.get("joint_state_broadcaster") == "active",
            controllers.get("diff_drive_controller") == "active",
            counts["joint_states"] > 5,
            max_wheel_vel[0] > 1.0,
            counts["odom"] > 20,
            counts["filtered"] > 20,
            disp_odom > 0.8,
            disp_filt > 0.8,
            "PATROL" in states,
            tf_ok,
        ]
        result["passed"] = all(checks)
        if not result["passed"]:
            result["failed_checks"] = [i for i, ok in enumerate(checks) if not ok]
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        kill_group(proc.pid)
        try:
            proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            pass
        logf.close()
    return result


SCENARIOS = ("apartment_stack", "warehouse_stack", "multirobot", "fleet", "ros2_control")


def run_scenario(name: str, report_dir: Path) -> dict:
    report_dir.mkdir(parents=True, exist_ok=True)
    log_path = report_dir / f"live_verify_{name}.log"
    if name == "apartment_stack":
        res = verify_stack("apartment", 8091, 10, log_path)
    elif name == "warehouse_stack":
        res = verify_stack("warehouse", 8092, 12, log_path)
    elif name == "multirobot":
        res = verify_multirobot(log_path)
    elif name == "fleet":
        res = verify_fleet(log_path)
    elif name == "ros2_control":
        res = verify_ros2_control(log_path)
    else:
        raise ValueError(f"Unknown scenario: {name}")
    out = report_dir / f"live_verify_{name}.json"
    out.write_text(json.dumps(res, indent=2) + "\n", encoding="utf-8")
    res["report"] = str(out)
    return res


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description="Headless live verification harness for ros2-slam-rover.")
    parser.add_argument("scenario", choices=[*SCENARIOS, "all"], help="Scenario to run")
    parser.add_argument("--report-dir", type=Path, default=REPO_ROOT / "artifacts", help="Directory for JSON reports and logs")
    args = parser.parse_args(argv)

    names = SCENARIOS if args.scenario == "all" else (args.scenario,)
    ok = True
    for name in names:
        print(f"--- running scenario: {name} ---", flush=True)
        res = run_scenario(name, args.report_dir)
        print(json.dumps({k: v for k, v in res.items() if k != "failed_checks"}, sort_keys=True), flush=True)
        if not res["passed"]:
            ok = False
            print(f"FAILED: {name} checks={res.get('failed_checks')} (log: {res['log']})", flush=True)
        else:
            print(f"PASSED: {name} (report: {res['report']})", flush=True)
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
