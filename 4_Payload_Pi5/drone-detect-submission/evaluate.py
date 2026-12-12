#!/usr/bin/env python3
"""
evaluate.py — precision, recall, mAP@0.5 and mAP@0.5:0.95 on a YOLO-format
labelled set, with the deployed ONNX model and the deployed pre-processing.

  python evaluate.py --images data/local_40m/images --labels data/local_40m/labels
  python evaluate.py ... --compare        # letterbox vs stretch pre-processing, side by side

Labels: one .txt per image, lines "class cx cy w h" normalised to 0..1 (the
format labelImg / CVAT / Roboflow export). mAP follows the COCO definition:
greedy matching per image at each IoU threshold, 101-point interpolated AP
integrated as in Ultralytics (comparable with the training-run numbers).
Precision / recall are reported at the operating confidence (--conf) and at
the confidence that maximises F1.
"""
import argparse
import glob
import json
import os

import cv2
import numpy as np

from detector import DEFAULT_MODEL, Detector

IOUS = np.linspace(0.5, 0.95, 10)


def load_labels(path, w, h):
    boxes = []
    if os.path.exists(path):
        for ln in open(path):
            p = ln.split()
            if len(p) >= 5:
                c, cx, cy, bw, bh = int(p[0]), *map(float, p[1:5])
                boxes.append([(cx - bw / 2) * w, (cy - bh / 2) * h, (cx + bw / 2) * w, (cy + bh / 2) * h, c])
    return np.array(boxes).reshape(-1, 5)


def iou(a, b):
    x1 = np.maximum(a[:, None, 0], b[None, :, 0]); y1 = np.maximum(a[:, None, 1], b[None, :, 1])
    x2 = np.minimum(a[:, None, 2], b[None, :, 2]); y2 = np.minimum(a[:, None, 3], b[None, :, 3])
    inter = np.clip(x2 - x1, 0, None) * np.clip(y2 - y1, 0, None)
    area = lambda r: (r[:, 2] - r[:, 0]) * (r[:, 3] - r[:, 1])
    return inter / (area(a)[:, None] + area(b)[None, :] - inter + 1e-9)


def ap101(rec, prec):
    """101-point interpolated AP, integrated exactly as Ultralytics does
    (so results are comparable with the training report; a perfect detector
    scores 0.995 there too)."""
    mpre = np.concatenate([[1.0], prec, [0.0]])
    mrec = np.concatenate([[0.0], rec, [1.0]])
    mpre = np.flip(np.maximum.accumulate(np.flip(mpre)))
    x = np.linspace(0, 1, 101)
    trapz = getattr(np, "trapezoid", None) or np.trapz
    return float(trapz(np.interp(x, mrec, mpre), x))


def evaluate(det, images, labels, conf_op):
    files = sorted(f for f in glob.glob(os.path.join(images, "*")) if f.lower().endswith((".jpg", ".jpeg", ".png")))
    if not files:
        raise SystemExit(f"no images in {images}")
    scores, tps, n_gt, times = [], [], 0, []
    for f in files:
        img = cv2.imread(f)
        h, w = img.shape[:2]
        gt = load_labels(os.path.join(labels, os.path.splitext(os.path.basename(f))[0] + ".txt"), w, h)
        n_gt += len(gt)
        dets, t = det.detect(img, conf=0.001)                     # low threshold for the PR curve
        times.append(t["total_ms"])
        if not dets:
            continue
        d = np.array([x["box"] for x in dets]); s = np.array([x["conf"] for x in dets])
        order = np.argsort(-s); d, s = d[order], s[order]
        tp = np.zeros((len(d), len(IOUS)), bool)
        if len(gt):
            m = iou(d, gt[:, :4])
            for j, thr in enumerate(IOUS):
                used = np.zeros(len(gt), bool)
                for i in range(len(d)):
                    cand = np.where((m[i] >= thr) & ~used)[0]
                    if len(cand):
                        k = cand[np.argmax(m[i, cand])]
                        used[k] = True
                        tp[i, j] = True
        scores.append(s); tps.append(tp)
    s = np.concatenate(scores) if scores else np.zeros(0)
    tp = np.concatenate(tps) if tps else np.zeros((0, len(IOUS)), bool)
    order = np.argsort(-s); s, tp = s[order], tp[order]
    ctp = np.cumsum(tp, 0); cfp = np.cumsum(~tp, 0)
    rec = ctp / max(n_gt, 1); prec = ctp / np.maximum(ctp + cfp, 1)
    aps = [ap101(rec[:, j], prec[:, j]) for j in range(len(IOUS))] if len(s) else [0.0] * len(IOUS)
    f1 = 2 * prec[:, 0] * rec[:, 0] / np.maximum(prec[:, 0] + rec[:, 0], 1e-9) if len(s) else np.zeros(1)
    kbest = int(np.argmax(f1)) if len(s) else 0
    kop = int(np.searchsorted(-s, -conf_op, side="right")) - 1 if len(s) else -1
    op = (float(prec[kop, 0]), float(rec[kop, 0])) if kop >= 0 else (0.0, 0.0)
    return {"images": len(files), "ground_truth_boxes": int(n_gt),
            "mAP50": round(aps[0], 4), "mAP50_95": round(float(np.mean(aps)), 4),
            f"precision@conf{conf_op}": round(op[0], 4), f"recall@conf{conf_op}": round(op[1], 4),
            "best_f1": round(float(f1[kbest]), 4) if len(s) else 0.0,
            "best_f1_conf": round(float(s[kbest]), 3) if len(s) else None,
            "mean_latency_ms": round(float(np.mean(times)), 1), "pre_processing": det.resize}


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--images", required=True)
    ap.add_argument("--labels", required=True)
    ap.add_argument("--model", default=DEFAULT_MODEL)
    ap.add_argument("--conf", type=float, default=0.25)
    ap.add_argument("--compare", action="store_true", help="also evaluate stretch pre-processing")
    ap.add_argument("--json", default="evaluation_result.json")
    a = ap.parse_args()
    modes = ["letterbox", "stretch"] if a.compare else ["letterbox"]
    results = {m: evaluate(Detector(a.model, resize=m), a.images, a.labels, a.conf) for m in modes}
    print(json.dumps(results, indent=2))
    json.dump(results, open(a.json, "w"), indent=2)
