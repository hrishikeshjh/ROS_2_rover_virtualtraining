"""Pure-Python SE(2) ATE and RPE trajectory evaluation metrics (evo-style)."""

import math
from typing import Dict, List, Sequence, Tuple

import numpy as np


Pose2D = Tuple[float, float, float]  # (x, y, yaw)


def wrap_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def align_se2_to_origin(poses: Sequence[Pose2D]) -> np.ndarray:
    """Transform a trajectory so its initial pose starts at (0, 0, 0)."""
    arr = np.asarray(poses, dtype=np.float64)
    if arr.size == 0:
        return np.zeros((0, 3), dtype=np.float64)
    x0, y0, yaw0 = arr[0]
    dx = arr[:, 0] - x0
    dy = arr[:, 1] - y0
    c, s = math.cos(-yaw0), math.sin(-yaw0)
    rx = c * dx - s * dy
    ry = s * dx + c * dy
    ryaw = np.array([wrap_angle(float(a - yaw0)) for a in arr[:, 2]], dtype=np.float64)
    return np.column_stack([rx, ry, ryaw])


def _rel_se2(p1: np.ndarray, p2: np.ndarray) -> Tuple[float, float, float]:
    dx = float(p2[0] - p1[0])
    dy = float(p2[1] - p1[1])
    c, s = math.cos(-float(p1[2])), math.sin(-float(p1[2]))
    return (c * dx - s * dy, s * dx + c * dy, wrap_angle(float(p2[2] - p1[2])))


def compute_ate_rpe(
    est_poses: Sequence[Pose2D],
    gt_poses: Sequence[Pose2D],
    rpe_step: int = 10,
) -> Dict[str, float]:
    """Compute origin-aligned ATE and relative pose error (RPE) metrics."""
    n = min(len(est_poses), len(gt_poses))
    if n < 2:
        raise ValueError('Need at least 2 synchronized poses for ATE/RPE.')
    est = align_se2_to_origin(est_poses[:n])
    gt = align_se2_to_origin(gt_poses[:n])

    trans_err = np.hypot(est[:, 0] - gt[:, 0], est[:, 1] - gt[:, 1])
    yaw_err = np.abs(np.array([wrap_angle(float(a)) for a in (est[:, 2] - gt[:, 2])]))

    step = max(1, min(rpe_step, n - 1))
    rpe_t: List[float] = []
    rpe_y: List[float] = []
    for i in range(0, n - step):
        ex, ey, ea = _rel_se2(est[i], est[i + step])
        gx, gy, ga = _rel_se2(gt[i], gt[i + step])
        rpe_t.append(math.hypot(ex - gx, ey - gy))
        rpe_y.append(abs(wrap_angle(ea - ga)))
    rpe_t_arr = np.asarray(rpe_t, dtype=np.float64)
    rpe_y_arr = np.asarray(rpe_y, dtype=np.float64)

    return {
        'samples': float(n),
        'ate_rmse_m': float(np.sqrt(np.mean(trans_err ** 2))),
        'ate_mean_m': float(np.mean(trans_err)),
        'ate_max_m': float(np.max(trans_err)),
        'ate_yaw_rmse_deg': float(np.degrees(np.sqrt(np.mean(yaw_err ** 2)))),
        'rpe_rmse_m': float(np.sqrt(np.mean(rpe_t_arr ** 2))),
        'rpe_yaw_rmse_deg': float(np.degrees(np.sqrt(np.mean(rpe_y_arr ** 2)))),
    }
