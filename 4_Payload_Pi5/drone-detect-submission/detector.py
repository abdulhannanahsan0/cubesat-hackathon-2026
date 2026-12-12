"""
detector.py — YOLOv8 ONNX vehicle detector, shared by infer_onnx.py,
evaluate.py and the Pi payload (sat_payload/imaging/object_detector.py).

Pre-processing is a LETTERBOX (aspect-preserving resize + grey padding), the
same transform Ultralytics uses for training and validation. Stretching a
4:3 or 16:9 camera frame straight to 640x640 — what the first version did —
distorts every object and does not match how the reported mAP was measured.
Boxes are mapped back through the exact inverse transform.
"""
import os
import time
from typing import Dict, List, Tuple

import cv2
import numpy as np
import onnxruntime as ort

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_MODEL = os.path.join(HERE, "best_640_fp32.onnx")
CLASS_NAMES = ["vehicle"]


def letterbox(img: np.ndarray, size: int = 640, color=(114, 114, 114)) -> Tuple[np.ndarray, float, Tuple[float, float]]:
    h, w = img.shape[:2]
    r = min(size / h, size / w)
    nw, nh = int(round(w * r)), int(round(h * r))
    resized = cv2.resize(img, (nw, nh), interpolation=cv2.INTER_LINEAR) if (nw, nh) != (w, h) else img
    dw, dh = (size - nw) / 2, (size - nh) / 2
    top, bottom = int(round(dh - 0.1)), int(round(dh + 0.1))
    left, right = int(round(dw - 0.1)), int(round(dw + 0.1))
    out = cv2.copyMakeBorder(resized, top, bottom, left, right, cv2.BORDER_CONSTANT, value=color)
    return out, r, (left, top)


def nms(boxes: np.ndarray, scores: np.ndarray, iou_thresh: float) -> List[int]:
    x1, y1, x2, y2 = boxes.T
    areas = (x2 - x1) * (y2 - y1)
    order = scores.argsort()[::-1]
    keep = []
    while order.size:
        i = order[0]
        keep.append(int(i))
        xx1, yy1 = np.maximum(x1[i], x1[order[1:]]), np.maximum(y1[i], y1[order[1:]])
        xx2, yy2 = np.minimum(x2[i], x2[order[1:]]), np.minimum(y2[i], y2[order[1:]])
        inter = np.maximum(0, xx2 - xx1) * np.maximum(0, yy2 - yy1)
        order = order[1:][inter / (areas[i] + areas[order[1:]] - inter + 1e-9) <= iou_thresh]
    return keep


class Detector:
    def __init__(self, model_path: str = DEFAULT_MODEL, threads: int = 4,
                 conf: float = 0.25, iou: float = 0.45, resize: str = "letterbox"):
        """resize: "letterbox" (matches Ultralytics training/validation) or "stretch"
        (the original deployment script) — evaluate.py --compare measures both."""
        if resize not in ("letterbox", "stretch"):
            raise ValueError("resize must be letterbox or stretch")
        self.resize = resize
        opts = ort.SessionOptions()
        opts.intra_op_num_threads = threads
        opts.graph_optimization_level = ort.GraphOptimizationLevel.ORT_ENABLE_ALL
        self.sess = ort.InferenceSession(model_path, sess_options=opts, providers=["CPUExecutionProvider"])
        self.inp = self.sess.get_inputs()[0]
        self.size = int(self.inp.shape[2]) if isinstance(self.inp.shape[2], int) else 640
        self.conf, self.iou = conf, iou
        self.model_path = model_path

    def detect(self, img_bgr: np.ndarray, conf: float = None) -> Tuple[List[Dict], Dict[str, float]]:
        """Returns (detections, timing_ms). Detection boxes are in original-image pixels."""
        conf = self.conf if conf is None else conf
        t0 = time.perf_counter()
        if self.resize == "letterbox":
            lb, r, (px, py) = letterbox(img_bgr, self.size)
            rx = ry = r
        else:
            h0, w0 = img_bgr.shape[:2]
            lb, px, py = cv2.resize(img_bgr, (self.size, self.size)), 0, 0
            rx, ry = self.size / w0, self.size / h0
        blob = np.ascontiguousarray(cv2.cvtColor(lb, cv2.COLOR_BGR2RGB).transpose(2, 0, 1)[None], dtype=np.float32) / 255.0
        t1 = time.perf_counter()
        out = self.sess.run(None, {self.inp.name: blob})[0][0].T        # (8400, 4 + n_classes)
        t2 = time.perf_counter()
        cls_scores = out[:, 4:]
        cls = cls_scores.argmax(1)
        sc = cls_scores.max(1)
        m = sc > conf
        dets = []
        if m.any():
            p, sc, cls = out[m, :4], sc[m], cls[m]
            boxes = np.column_stack([p[:, 0] - p[:, 2] / 2, p[:, 1] - p[:, 3] / 2,
                                     p[:, 0] + p[:, 2] / 2, p[:, 1] + p[:, 3] / 2])
            boxes[:, [0, 2]] = (boxes[:, [0, 2]] - px) / rx           # undo padding, then scale
            boxes[:, [1, 3]] = (boxes[:, [1, 3]] - py) / ry
            h, w = img_bgr.shape[:2]
            boxes[:, [0, 2]] = boxes[:, [0, 2]].clip(0, w)
            boxes[:, [1, 3]] = boxes[:, [1, 3]].clip(0, h)
            for k in nms(boxes, sc, self.iou):
                c = int(cls[k])
                dets.append({"box": [round(float(v), 1) for v in boxes[k]], "conf": round(float(sc[k]), 4),
                             "class_id": c, "class": CLASS_NAMES[c] if c < len(CLASS_NAMES) else str(c)})
        t3 = time.perf_counter()
        return dets, {"pre_ms": (t1 - t0) * 1e3, "infer_ms": (t2 - t1) * 1e3,
                      "post_ms": (t3 - t2) * 1e3, "total_ms": (t3 - t0) * 1e3}


def detect_tiled(det: "Detector", img: np.ndarray, nx: int = 2, ny: int = 2, overlap: float = 0.15,
                 conf: float = None) -> Tuple[List[Dict], Dict[str, float]]:
    """Run the detector on an nx x ny grid of overlapping tiles and merge with NMS.

    A 64 MP frame squeezed into one 640 px input loses ~14x resolution, so small
    targets at 40-50 m fall below what the network can see. Tiling keeps more
    pixels on each target at nx*ny times the compute."""
    h, w = img.shape[:2]
    tw, th = int(np.ceil(w / (nx - (nx - 1) * overlap))), int(np.ceil(h / (ny - (ny - 1) * overlap)))
    sx = (w - tw) / (nx - 1) if nx > 1 else 0
    sy = (h - th) / (ny - 1) if ny > 1 else 0
    boxes, scores, total = [], [], 0.0
    for j in range(ny):
        for i in range(nx):
            x0, y0 = int(round(i * sx)), int(round(j * sy))
            d, t = det.detect(img[y0:y0 + th, x0:x0 + tw], conf)
            total += t["total_ms"]
            for k in d:
                b_ = k["box"]
                boxes.append([b_[0] + x0, b_[1] + y0, b_[2] + x0, b_[3] + y0])
                scores.append(k["conf"])
    if not boxes:
        return [], {"total_ms": total, "tiles": nx * ny}
    B, S = np.array(boxes), np.array(scores)
    keep = nms(B, S, det.iou)
    return ([{"box": [round(float(v), 1) for v in B[k]], "conf": round(float(S[k]), 4), "class_id": 0,
              "class": CLASS_NAMES[0]} for k in keep], {"total_ms": total, "tiles": nx * ny})


def draw(img: np.ndarray, dets: List[Dict], note: str = "") -> np.ndarray:
    for d in dets:
        x1, y1, x2, y2 = map(int, d["box"])
        cv2.rectangle(img, (x1, y1), (x2, y2), (0, 255, 80), 2)
        label = f"{d['class']} {d['conf']:.2f}"
        (tw, th), _ = cv2.getTextSize(label, cv2.FONT_HERSHEY_SIMPLEX, 0.5, 1)
        cv2.rectangle(img, (x1, max(0, y1 - th - 6)), (x1 + tw + 2, y1), (0, 255, 80), -1)
        cv2.putText(img, label, (x1, max(th, y1 - 3)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 1)
    if note:
        cv2.putText(img, note, (10, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 80), 2)
    return img
