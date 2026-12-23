"""Clothing-agnostic person detection backends (ONNX YOLOv8 + OpenCV HOG fallback)."""

from pathlib import Path
from typing import List, Optional, Tuple

import cv2
import numpy as np


BoxXYWH = Tuple[int, int, int, int]


def letterbox_rgb(rgb: np.ndarray, size: int = 640) -> Tuple[np.ndarray, float, int, int]:
    """Resize RGB image preserving aspect ratio onto a square gray canvas."""
    h, w = rgb.shape[:2]
    scale = min(size / max(1, w), size / max(1, h))
    nw, nh = int(round(w * scale)), int(round(h * scale))
    resized = cv2.resize(rgb, (nw, nh), interpolation=cv2.INTER_LINEAR)
    canvas = np.full((size, size, 3), 114, dtype=np.uint8)
    pad_x = (size - nw) // 2
    pad_y = (size - nh) // 2
    canvas[pad_y:pad_y + nh, pad_x:pad_x + nw] = resized
    return canvas, scale, pad_x, pad_y


def decode_yolo_person_boxes(
    output: np.ndarray,
    img_shape: Tuple[int, int],
    scale: float,
    pad_x: int,
    pad_y: int,
    conf_thresh: float = 0.35,
    nms_thresh: float = 0.45,
) -> Tuple[List[BoxXYWH], List[float]]:
    """Decode YOLOv8/v11 ONNX output ([1, 84, N] or [84, N]) into COCO class-0 person boxes."""
    arr = np.asarray(output, dtype=np.float32)
    if arr.ndim == 3:
        arr = arr[0]
    if arr.ndim != 2 or arr.shape[0] < 5:
        return [], []
    # Transpose [C, N] -> [N, C] when channels-first (YOLOv8 uses 84 channels: 4 box + 80 classes)
    if arr.shape[0] < arr.shape[1] or (arr.shape[0] in (84, 85) and arr.shape[1] not in (84, 85)):
        arr = arr.T
    # YOLOv8 format: [cx, cy, w, h, cls0_score, cls1_score, ...]
    scores = arr[:, 4]
    keep = scores >= conf_thresh
    if not np.any(keep):
        return [], []
    sel = arr[keep]
    sel_scores = scores[keep]

    h_img, w_img = img_shape[:2]
    boxes: List[List[int]] = []
    confs: List[float] = []
    for row, sc in zip(sel, sel_scores):
        cx, cy, bw, bh = float(row[0]), float(row[1]), float(row[2]), float(row[3])
        x1 = int(max(0, round((cx - bw * 0.5 - pad_x) / scale)))
        y1 = int(max(0, round((cy - bh * 0.5 - pad_y) / scale)))
        x2 = int(min(w_img, round((cx + bw * 0.5 - pad_x) / scale)))
        y2 = int(min(h_img, round((cy + bh * 0.5 - pad_y) / scale)))
        if x2 > x1 and y2 > y1:
            boxes.append([x1, y1, x2 - x1, y2 - y1])
            confs.append(float(sc))

    if not boxes:
        return [], []
    idxs = cv2.dnn.NMSBoxes(boxes, confs, conf_thresh, nms_thresh)
    if len(idxs) == 0:
        return [], []
    out_boxes: List[BoxXYWH] = []
    out_confs: List[float] = []
    for i in np.asarray(idxs).flatten():
        bx = boxes[int(i)]
        out_boxes.append((int(bx[0]), int(bx[1]), int(bx[2]), int(bx[3])))
        out_confs.append(confs[int(i)])
    return out_boxes, out_confs


def depth_from_torso_roi(
    depth: np.ndarray,
    box: BoxXYWH,
    min_depth: float = 0.2,
    max_depth: float = 6.0,
) -> Optional[float]:
    """Sample median valid depth over the central torso sub-box to avoid floor bias."""
    x, y, w, h = box
    dh, dw = depth.shape[:2]
    x0 = max(0, int(round(x + 0.25 * w)))
    x1 = min(dw, int(round(x + 0.75 * w)))
    y0 = max(0, int(round(y + 0.18 * h)))
    y1 = min(dh, int(round(y + 0.58 * h)))
    if x1 <= x0 or y1 <= y0:
        return None
    roi = depth[y0:y1, x0:x1]
    valid = roi[np.isfinite(roi) & (roi > min_depth) & (roi < max_depth)]
    if valid.size < 15:
        return None
    return float(np.median(valid))


def speed_limit_percent_from_factor(safety_factor: float, min_percent: float = 5.0) -> float:
    """Convert [0.0, 1.0] safety factor into Nav2 SpeedLimit percentage.

    Nav2 interprets speed_limit == 0.0 as "no limit / reset to max", so stops clamp
    to a small creep ``min_percent`` while collision_monitor handles hard stops.
    """
    f = max(0.0, min(1.0, float(safety_factor)))
    if f >= 0.999:
        return 100.0
    return max(min_percent, round(f * 100.0, 1))


class PersonDetector:
    """Unified person detector supporting ONNX YOLOv8 models and OpenCV HOG fallback."""

    def __init__(
        self,
        backend: str = 'auto',
        model_path: str = '',
        conf_thresh: float = 0.35,
        hog_weight_thresh: float = 0.35,
        input_size: int = 640,
    ) -> None:
        self.conf_thresh = float(conf_thresh)
        self.hog_weight_thresh = float(hog_weight_thresh)
        self.input_size = int(input_size)
        self.session = None
        self.input_name = ''
        self.backend = 'hog'

        want_onnx = backend in ('auto', 'onnx') and bool(model_path) and Path(model_path).is_file()
        if want_onnx:
            import onnxruntime as ort

            self.session = ort.InferenceSession(str(model_path), providers=['CPUExecutionProvider'])
            self.input_name = self.session.get_inputs()[0].name
            self.backend = 'onnx'
        elif backend == 'onnx':
            raise FileNotFoundError(f'ONNX model requested but not found: {model_path}')
        else:
            self.hog = cv2.HOGDescriptor()
            self.hog.setSVMDetector(cv2.HOGDescriptor_getDefaultPeopleDetector())
            self.backend = 'hog'

    def detect(self, rgb: np.ndarray) -> Tuple[List[BoxXYWH], List[float]]:
        if self.backend == 'onnx' and self.session is not None:
            canvas, scale, pad_x, pad_y = letterbox_rgb(rgb, self.input_size)
            blob = (canvas.astype(np.float32) / 255.0).transpose(2, 0, 1)[None, ...]
            preds = self.session.run(None, {self.input_name: blob})[0]
            return decode_yolo_person_boxes(preds, rgb.shape[:2], scale, pad_x, pad_y, self.conf_thresh)

        gray = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY)
        raw_boxes, raw_weights = self.hog.detectMultiScale(
            gray, winStride=(4, 4), padding=(8, 8), scale=1.03
        )
        if len(raw_boxes) == 0:
            return [], []
        boxes: List[BoxXYWH] = []
        weights: List[float] = []
        for (x, y, w, h), wt in zip(raw_boxes, raw_weights):
            wf = float(wt)
            if wf >= self.hog_weight_thresh:
                boxes.append((int(x), int(y), int(w), int(h)))
                weights.append(wf)
        return boxes, weights
