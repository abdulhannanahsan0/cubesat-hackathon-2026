#!/usr/bin/env python3
"""
evaluate_fusion.py — does RGB + thermal beat either sensor alone? (Task 13)

  python3 evaluate_fusion.py                       # synthetic paired dataset
  python3 evaluate_fusion.py --dataset pairs.json  # real labelled pairs (see README for the format)

Split BY AREA (whole flights/fields held out), never by frame: adjacent frames
of one field are near-duplicates and a random split would overstate accuracy.
Compares, on the same held-out areas:
  RGB-only logistic regression · thermal-only logistic regression ·
  fused (feature-level) logistic regression · rule-based decision fusion
Writes results/fusion_eval.md, confusion-matrix figure, an example overlay and
the trained fused model (results/fusion_model.json) the payload can load.
"""
import argparse
import json
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "sat_payload", "imaging"))
from fusion_lib import (ALL_FEATURES, CLASSES, RGB_FEATURES, THERMAL_FEATURES, Alignment,  # noqa: E402
                        LogReg, extract, metrics, rule_fusion)
from thermal_anomaly import ThermalAnomalyDetector                                         # noqa: E402
import sim_paired                                                                          # noqa: E402


def build_synthetic(n_areas, per_area, seed):
    rng = np.random.default_rng(seed)
    det, align = ThermalAnomalyDetector(), Alignment()
    rows = []
    for a in range(n_areas):
        area = sim_paired.area_params(rng)
        for _ in range(per_area):
            bgr, T, label = sim_paired.capture(rng, area)
            X = extract(bgr, det.analyse(T)["_maps"], align)
            rows.append((a, X, label.ravel(), bgr, T))
    return rows


def build_real(index_path):
    """Real pairs: JSON list of {"rgb": path, "thermal_npy": path, "labels_csv": path, "area": id}."""
    import cv2
    det = ThermalAnomalyDetector()
    cfg = json.load(open(index_path))
    align = Alignment(**cfg.get("alignment", {}))
    rows = []
    for p in cfg["pairs"]:
        bgr = cv2.imread(p["rgb"])
        T = np.load(p["thermal_npy"]).reshape(24, 32)
        lab = np.loadtxt(p["labels_csv"], delimiter=",", dtype=int).reshape(24, 32)
        rows.append((p["area"], extract(bgr, det.analyse(T)["_maps"], align), lab.ravel(), bgr, T))
    return rows


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dataset")
    ap.add_argument("--areas", type=int, default=12)
    ap.add_argument("--per-area", type=int, default=12)
    ap.add_argument("--test-areas", type=int, default=4)
    ap.add_argument("--seed", type=int, default=3)
    ap.add_argument("--out", default=os.path.join(HERE, "results"))
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    t0 = time.time()
    rows = build_real(a.dataset) if a.dataset else build_synthetic(a.areas, a.per_area, a.seed)
    areas = sorted({r[0] for r in rows})
    test_areas = set(areas[-a.test_areas:])
    tr = [r for r in rows if r[0] not in test_areas]
    te = [r for r in rows if r[0] in test_areas]
    Xtr, ytr = np.vstack([r[1] for r in tr]), np.concatenate([r[2] for r in tr])
    Xte, yte = np.vstack([r[1] for r in te]), np.concatenate([r[2] for r in te])

    models = {"RGB only": LogReg(RGB_FEATURES), "Thermal only": LogReg(THERMAL_FEATURES),
              "RGB + thermal (feature fusion)": LogReg(ALL_FEATURES)}
    res = {}
    for name, m in models.items():
        m.fit(Xtr, ytr)
        t1 = time.perf_counter(); pred = m.predict(Xte); dt = (time.perf_counter() - t1) / len(te) * 1000
        res[name] = metrics(yte, pred) | {"ms_per_capture": round(dt, 3)}
    res["Rule-based decision fusion"] = metrics(yte, rule_fusion(Xte))
    models["RGB + thermal (feature fusion)"].save(os.path.join(a.out, "fusion_model.json"))

    counts = np.bincount(yte, minlength=4)
    lines = ["# Task 13 — RGB + thermal fusion vs single sensors", "",
             ("Real labelled pairs from " + a.dataset) if a.dataset else
             (f"SYNTHETIC paired captures (sim_paired.py): {len(areas)} areas × {a.per_area} captures; "
              f"trained on {len(areas) - len(test_areas)} areas, tested on {len(test_areas)} held-out areas "
              f"({len(te)} captures, {len(yte)} thermal-pixel cells: "
              + ", ".join(f"{c} {n}" for c, n in zip(CLASSES, counts)) + ")."), "",
             "Unit = one thermal pixel (~1.3 × 1.0 m at 40 m) and the RGB patch that sees it. Split by area.", "",
             "| Method | Accuracy | Macro F1 | F1 normal | F1 dry/warm | F1 burned | F1 burning |",
             "|---|---|---|---|---|---|---|"]
    for name, r in res.items():
        f = r["f1"]
        lines.append(f"| {name} | {r['accuracy']:.3f} | **{r['macro_f1']:.3f}** | {f['normal']:.3f} | "
                     f"{f['dry/warm']:.3f} | {f['burned']:.3f} | {f['burning']:.3f} |")
    best_single = max(res["RGB only"]["macro_f1"], res["Thermal only"]["macro_f1"])
    fused = res["RGB + thermal (feature fusion)"]["macro_f1"]
    lines += ["", f"Fusion macro-F1 {fused:.3f} vs best single sensor {best_single:.3f} "
              f"({'+' if fused >= best_single else ''}{fused - best_single:.3f}).", "",
              "Where each single sensor fails (confusion matrices below, rows = truth):", "",
              "* **RGB only** cannot tell cool harvested stubble (normal) from dry, warm vegetation — same colour — "
              "and confuses dark water/shadow with ash.",
              "* **Thermal only** cannot tell a recent burn from dry warm vegetation (similar ΔT), nor an old, "
              "cooled burn from normal field (no ΔT).",
              "* **Fusion** uses colour to separate ash from vegetation and temperature excess to separate warm "
              "from cool — the two errors are independent, so combining removes most of both.", "",
              "![confusion](fusion_confusion.png)", "", "![example](fusion_example.png)", "",
              f"Feature extraction + classification cost: see `ms_per_capture` in fusion_eval.json "
              f"(classification only); feature extraction is ~768 RGB patch statistics per capture. "
              f"Total evaluation run {time.time() - t0:.0f} s."]
    open(os.path.join(a.out, "fusion_eval.md"), "w").write("\n".join(lines) + "\n")
    json.dump(res, open(os.path.join(a.out, "fusion_eval.json"), "w"), indent=2)

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, axs = plt.subplots(1, 4, figsize=(16, 4.2))
    for ax, (name, r) in zip(axs, res.items()):
        cm = np.array(r["confusion"], float)
        cmn = cm / np.maximum(cm.sum(1, keepdims=True), 1)
        ax.imshow(cmn, cmap="Blues", vmin=0, vmax=1)
        for i in range(4):
            for j in range(4):
                ax.text(j, i, f"{cmn[i, j]:.2f}", ha="center", va="center", fontsize=9,
                        color="white" if cmn[i, j] > 0.6 else "#222")
        ax.set_xticks(range(4)); ax.set_xticklabels(CLASSES, rotation=30, fontsize=8)
        ax.set_yticks(range(4)); ax.set_yticklabels(CLASSES, fontsize=8)
        ax.set_title(f"{name}\nmacro-F1 {r['macro_f1']:.3f}", fontsize=9)
    fig.tight_layout()
    fig.savefig(os.path.join(a.out, "fusion_confusion.png"), dpi=110)

    # example: one held-out capture, truth vs fused prediction overlaid on RGB
    import cv2
    area, X, y, bgr, T = te[0]
    pred = models["RGB + thermal (feature fusion)"].predict(X).reshape(24, 32)
    col = {1: (0, 200, 255), 2: (80, 80, 80), 3: (0, 0, 255)}
    def overlay(lmap):
        o = bgr.copy()
        al = Alignment()
        for v in range(24):
            for u in range(32):
                if lmap[v, u]:
                    x0, y0, x1, y1 = al.cell_box(u, v, bgr.shape[1], bgr.shape[0])
                    cv2.rectangle(o, (x0, y0), (x1 - 1, y1 - 1), col[int(lmap[v, u])], 1)
        return o
    pane = np.hstack([overlay(y.reshape(24, 32)), overlay(pred)])
    cv2.putText(pane, "truth", (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
    cv2.putText(pane, "fused prediction (yellow dry, grey burned, red burning)", (650, 25),
                cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 2)
    cv2.imwrite(os.path.join(a.out, "fusion_example.png"), pane)
    print("\n".join(lines[:12]))


if __name__ == "__main__":
    main()
