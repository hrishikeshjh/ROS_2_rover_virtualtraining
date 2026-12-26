"""Unit tests for tools/robustness_sweep.py pure helper functions."""
import random
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / "tools"))

from robustness_sweep import (  # noqa: E402
    compute_robustness_score,
    deep_merge,
    perturb_waypoints,
)


def test_deep_merge_nested_without_mutating_base():
    base = {"a": {"b": 1, "c": 2}, "d": 3}
    merged = deep_merge(base, {"a": {"c": 99}, "e": 4})
    assert base == {"a": {"b": 1, "c": 2}, "d": 3}
    assert merged == {"a": {"b": 1, "c": 99}, "d": 3, "e": 4}


def test_perturb_waypoints_deterministic():
    wps = [{"name": "a", "x": 1.0, "y": 2.0, "yaw": 0.0}, {"name": "b", "x": 3.0, "y": 4.0, "yaw": 1.0}]
    p1 = perturb_waypoints(wps, [0, 1], random.Random(123))
    p2 = perturb_waypoints(wps, [0, 1], random.Random(123))
    assert p1 == p2
    assert abs(p1[0]["x"] - 1.0) <= 0.08
    assert abs(p1[1]["y"] - 4.0) <= 0.08


def test_robustness_score_prefers_higher_success_and_no_collisions():
    good = compute_robustness_score([
        {
            "goals_total": 2,
            "goals_succeeded": 2,
            "collision_samples": 0,
            "min_clearance_m": 0.45,
            "ekf_ate_rmse_m": 0.08,
            "path_efficiency": 1.15,
        }
    ])
    bad = compute_robustness_score([
        {
            "goals_total": 2,
            "goals_succeeded": 1,
            "collision_samples": 5,
            "min_clearance_m": 0.16,
            "ekf_ate_rmse_m": 0.50,
            "path_efficiency": 1.80,
        }
    ])
    assert good["total_score"] > bad["total_score"]
    assert good["success_rate"] == 1.0
    assert bad["total_collisions"] == 5.0
