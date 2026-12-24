#!/usr/bin/env python3
"""Run one or more background commands in isolated process groups, then a foreground step.

Usage:
    python3 tools/run_with_sim.py '{"warmup_s": 20, "bg": [{"cmd": "...", "log": "..."}], "steps": [{"name": "...", "cmd": "...", "timeout": 120}]}'

Always tears down the whole process group (SIGINT -> SIGTERM -> SIGKILL) so Gazebo/ROS children
cannot be orphaned when the launch leader exits before its children.
"""
import json
import os
import signal
import subprocess
import sys
import time


def _group_alive(pgid: int) -> bool:
    try:
        os.killpg(pgid, 0)
    except ProcessLookupError:
        return False
    except PermissionError:
        return True
    return True


def kill_group(pgid: int, leader: subprocess.Popen | None = None) -> None:
    """Terminate every process in the process group, even if the group leader already exited."""
    if not _group_alive(pgid):
        return
    for sig, wait_s in ((signal.SIGINT, 6.0), (signal.SIGTERM, 3.0), (signal.SIGKILL, 2.0)):
        try:
            os.killpg(pgid, sig)
        except ProcessLookupError:
            return
        deadline = time.monotonic() + wait_s
        while time.monotonic() < deadline:
            if leader is not None:
                leader.poll()
            if not _group_alive(pgid):
                return
            time.sleep(0.1)
    # Final hard kill; ignore errors if the group vanished meanwhile.
    try:
        os.killpg(pgid, signal.SIGKILL)
    except ProcessLookupError:
        pass


def main() -> int:
    spec = json.loads(sys.argv[1])
    bg = []
    rc = 0
    try:
        for item in spec.get("bg", []):
            log_path = item["log"]
            os.makedirs(os.path.dirname(os.path.abspath(log_path)), exist_ok=True)
            logf = open(log_path, "w")
            p = subprocess.Popen(
                item["cmd"],
                shell=True,
                executable="/bin/bash",
                stdout=logf,
                stderr=subprocess.STDOUT,
                start_new_session=True,
            )
            bg.append((p, logf))
        time.sleep(spec.get("warmup_s", 15))
        for step in spec.get("steps", []):
            print(f"=== STEP: {step['name']} ===", flush=True)
            p = subprocess.run(
                step["cmd"],
                shell=True,
                executable="/bin/bash",
                timeout=step.get("timeout", 180),
            )
            print(f"=== STEP {step['name']} EXIT={p.returncode} ===", flush=True)
            if p.returncode != 0 and step.get("required", True):
                rc = p.returncode
                break
    finally:
        for p, logf in reversed(bg):
            kill_group(p.pid, p)
            logf.close()
    return rc


if __name__ == "__main__":
    raise SystemExit(main())
