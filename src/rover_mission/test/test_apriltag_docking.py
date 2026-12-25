"""Unit tests for AprilTag 36h11 detection and visual-servoing control."""

from pathlib import Path
import sys
import unittest

import cv2
import numpy as np

_PKG_ROOT = Path(__file__).resolve().parents[1]
if str(_PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(_PKG_ROOT))

from rover_mission.apriltag_docking_core import (  # noqa: E402
    compute_dock_twist,
    detect_apriltag_pose,
)


class TestAprilTagDocking(unittest.TestCase):
    def test_detect_synthetic_tag_centered(self):
        d = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
        if hasattr(cv2.aruco, "generateImageMarker"):
            tag = cv2.aruco.generateImageMarker(d, 0, 120)
        else:
            tag = cv2.aruco.drawMarker(d, 0, 120)
        canvas = np.full((360, 640, 3), 235, dtype=np.uint8)
        canvas[120:240, 260:380] = np.stack([tag] * 3, axis=-1)
        res = detect_apriltag_pose(canvas, tag_id=0, tag_size_m=0.105, fx=457.0, cx=320.0, cy=180.0)
        self.assertIsNotNone(res)
        rng, bearing, _ = res
        self.assertAlmostEqual(bearing, 0.0, delta=0.02)
        self.assertGreater(rng, 0.25)
        self.assertLess(rng, 0.55)

    def test_compute_dock_twist_modes(self):
        # Aligned
        lin, ang, aligned = compute_dock_twist(0.34, 0.01, target_range_m=0.34)
        self.assertTrue(aligned)
        self.assertEqual((lin, ang), (0.0, 0.0))
        # Large bearing turns in place before creeping forward
        lin, ang, aligned = compute_dock_twist(0.80, 0.40, target_range_m=0.34)
        self.assertFalse(aligned)
        self.assertEqual(lin, 0.0)
        self.assertGreater(ang, 0.0)
        # Small bearing creeps forward while centering
        lin, ang, aligned = compute_dock_twist(0.75, -0.08, target_range_m=0.34)
        self.assertFalse(aligned)
        self.assertGreater(lin, 0.0)
        self.assertLess(ang, 0.0)


if __name__ == '__main__':
    unittest.main()
