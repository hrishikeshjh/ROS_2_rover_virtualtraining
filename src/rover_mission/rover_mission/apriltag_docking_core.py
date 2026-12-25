"""Pure-Python + OpenCV AprilTag 36h11 visual-servoing helpers for precision docking."""

import math
from typing import Optional, Tuple

import cv2
import numpy as np


def detect_apriltag_pose(
    rgb: np.ndarray,
    tag_id: int = 0,
    tag_size_m: float = 0.105,
    fx: float = 457.0,
    cx: float = 320.0,
    cy: float = 180.0,
) -> Optional[Tuple[float, float, np.ndarray]]:
    """Detect AprilTag 36h11 ``tag_id`` and estimate (range_m, bearing_rad, corners_4x2).

    ``bearing_rad`` follows ROS camera_link convention (+left, -right).
    """
    gray = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY) if rgb.ndim == 3 else rgb
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
    if hasattr(cv2.aruco, "ArucoDetector"):
        params = cv2.aruco.DetectorParameters()
        detector = cv2.aruco.ArucoDetector(dictionary, params)
        corners_list, ids, _ = detector.detectMarkers(gray)
    else:
        corners_list, ids, _ = cv2.aruco.detectMarkers(gray, dictionary)
    if ids is None:
        return None
    flat_ids = np.asarray(ids).flatten()
    matches = [i for i, tid in enumerate(flat_ids) if int(tid) == tag_id]
    if not matches:
        return None

    pts = np.asarray(corners_list[matches[0]], dtype=np.float32).reshape((4, 2))
    u_center = float(pts[:, 0].mean())
    bearing_rad = -math.atan2(u_center - cx, fx)

    # Estimate range with pinhole solvePnP on the black outer tag square
    half = tag_size_m * 0.5
    obj_pts = np.array(
        [[-half, half, 0.0], [half, half, 0.0], [half, -half, 0.0], [-half, -half, 0.0]],
        dtype=np.float32,
    )
    cam_mat = np.array([[fx, 0.0, cx], [0.0, fx, cy], [0.0, 0.0, 1.0]], dtype=np.float64)
    ok, _, tvec = cv2.solvePnP(obj_pts, pts, cam_mat, np.zeros(5), flags=cv2.SOLVEPNP_IPPE_SQUARE)
    tv = np.asarray(tvec, dtype=np.float64).reshape(-1)
    if ok and tv.size >= 3 and math.isfinite(float(tv[2])):
        range_m = float(tv[2])
    else:
        px_size = max(1.0, float(np.linalg.norm(pts[1] - pts[0])))
        range_m = (tag_size_m * fx) / px_size
    return range_m, bearing_rad, pts


def compute_dock_twist(
    range_m: float,
    bearing_rad: float,
    target_range_m: float = 0.34,
    range_tol_m: float = 0.03,
    bearing_tol_rad: float = 0.05,
    k_lin: float = 0.45,
    k_ang: float = 1.6,
    max_lin: float = 0.16,
    max_ang: float = 0.55,
) -> Tuple[float, float, bool]:
    """Compute (linear_x, angular_z, aligned) visual-servoing velocities."""
    err_r = range_m - target_range_m
    if abs(err_r) <= range_tol_m and abs(bearing_rad) <= bearing_tol_rad:
        return 0.0, 0.0, True

    ang = max(-max_ang, min(max_ang, k_ang * bearing_rad))
    # Rotate toward tag before creeping tightly onto the brass contacts
    if abs(bearing_rad) > 0.25:
        lin = 0.0
    else:
        lin = max(-0.04, min(max_lin, k_lin * err_r))
    return lin, ang, False
