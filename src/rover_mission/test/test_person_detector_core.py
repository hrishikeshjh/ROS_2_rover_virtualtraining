"""Unit tests for ONNX/HOG person detector helpers and Nav2 SpeedLimit gating."""

from pathlib import Path
import sys
import unittest

import numpy as np
from PIL import Image

_PKG_ROOT = Path(__file__).resolve().parents[1]
if str(_PKG_ROOT) not in sys.path:
    sys.path.insert(0, str(_PKG_ROOT))

from rover_mission.person_detector_core import (  # noqa: E402
    PersonDetector,
    decode_yolo_person_boxes,
    depth_from_torso_roi,
    speed_limit_percent_from_factor,
)


class TestPersonDetectorCore(unittest.TestCase):
    def test_decode_yolo_person_boxes_and_nms(self):
        # Synthetic [1, 84, 3] YOLOv8 output: 2 overlapping person boxes + 1 non-person/low score
        preds = np.zeros((1, 84, 3), dtype=np.float32)
        preds[0, :, 0] = [320, 320, 100, 200, 0.90] + [0.0] * 79
        preds[0, :, 1] = [324, 322, 100, 200, 0.85] + [0.0] * 79  # overlaps box 0
        preds[0, :, 2] = [100, 100, 50, 50, 0.10] + [0.0] * 79   # below threshold
        boxes, confs = decode_yolo_person_boxes(preds, (360, 640), scale=1.0, pad_x=0, pad_y=140)
        self.assertEqual(len(boxes), 1)
        self.assertGreater(confs[0], 0.85)
        self.assertEqual(boxes[0], (270, 80, 100, 200))

    def test_hog_fallback_on_fpv_snapshot(self):
        img_path = _PKG_ROOT.parents[1] / 'assets' / 'rover_fpv_rgb.png'
        if not img_path.is_file():
            self.skipTest('rover_fpv_rgb.png missing')
        rgb = np.array(Image.open(img_path))
        det = PersonDetector(backend='auto', model_path='/nonexistent/yolov8n.onnx')
        self.assertEqual(det.backend, 'hog')
        boxes, _ = det.detect(rgb)
        self.assertEqual(len(boxes), 1)
        x, _, w, _ = boxes[0]
        self.assertLess(x, 160)
        self.assertGreater(x + w, 150)

    def test_depth_from_torso_roi_ignores_floor(self):
        depth = np.full((200, 200), 1.0, dtype=np.float32)
        depth[36:116, 50:150] = 2.45
        depth[160:200, :] = 0.55  # floor noise near bottom of box
        z = depth_from_torso_roi(depth, (0, 0, 200, 200))
        self.assertIsNotNone(z)
        self.assertAlmostEqual(z, 2.45, places=2)

    def test_speed_limit_percent_never_zero(self):
        self.assertAlmostEqual(speed_limit_percent_from_factor(1.0), 100.0)
        self.assertAlmostEqual(speed_limit_percent_from_factor(0.5), 50.0)
        self.assertAlmostEqual(speed_limit_percent_from_factor(0.0, min_percent=15.0), 15.0)


if __name__ == '__main__':
    unittest.main()
