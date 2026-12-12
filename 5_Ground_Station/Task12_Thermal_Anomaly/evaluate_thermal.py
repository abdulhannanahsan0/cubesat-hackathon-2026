#!/usr/bin/env python3
"""
evaluate_thermal.py — score the Task 12 detector on labelled frames, against the
previous payload method (global 45 °C threshold OR field mean + 2 sigma).

  python3 evaluate_thermal.py                      # 300 synthetic labelled frames
  python3 evaluate_thermal.py --npy-dir frames/    # real THM_RAW_*.npy frames (no labels: maps + table only)
  python3 evaluate_thermal.py --altitude 50

Metrics: frame-level detection (precision, recall, false-alarm rate on empty
frames), region-level recall per class, class accuracy of matched regions,
false-alarm regions per frame (incl. those on sun-warmed bunds/roads),
centroid error and latency.
"""
import argparse
import glob
import json
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "sat_payload", "imaging"))
from thermal_anomaly import ThermalAnomalyDetector, render   # noqa: E402
import sim_rice_field as sim                                   # noqa: E402

CLS = {"warm/dry": 1, "burning/hotspot": 2}


def baseline(frame, thr=45.0):
    """The payload's previous analytics, region-split for a fair comparison."""
    f = np.nan_to_num(np.asarray(frame, float), nan=np.nanmedian(frame))
    pad = np.pad(f, 1, mode="edge")
    med = np.median(np.stack([pad[dy:dy + 24, dx:dx + 32] for dy in range(3) for dx in range(3)]), axis=0)
    mask = med >= max(thr, med.mean() + 2 * med.std())
    t0 = time.perf_counter()
    regions = []
    for comp in ThermalAnomalyDetector.components(mask):
        ys = np.array([c[0] for c in comp]); xs = np.array([c[1] for c in comp])
        regions.append({"class": "burning/hotspot" if med[ys, xs].max() >= thr else "warm/dry",
                        "pixels": [[int(x), int(y)] for y, x in comp],
                        "centroid_px": [float(xs.mean()), float(ys.mean())]})
    return {"regions": regions, "latency_ms": (time.perf_counter() - t0) * 1000}


def score(results, data, px_m):
    fr = {"tp": 0, "fp": 0, "fn": 0, "tn": 0}
    per = {c: {"gt": 0, "hit": 0, "class_ok": 0} for c in CLS}
    fa_regions = fa_confuser = 0
    loc = []
    conf = np.zeros((2, 3), int)        # rows: GT warm, burning ; cols: pred warm, burning, missed
    for res, (T, label, gts, confuser) in zip(results, data):
        det = res["regions"]
        has_gt, has_det = bool(gts), bool(det)
        fr["tp" if has_gt and has_det else "fn" if has_gt else "fp" if has_det else "tn"] += 1
        anomalous = label > 0
        for d in det:
            px = d["pixels"]
            if not any(anomalous[y, x] for x, y in px):
                fa_regions += 1
                if any(confuser[y, x] for x, y in px):
                    fa_confuser += 1
        for g in gts:
            gset = {(x, y) for y, x in g["pixels"]}
            per[g["class"]]["gt"] += 1
            hits = [d for d in det if gset & {tuple(p) for p in d["pixels"]}]
            row = CLS[g["class"]] - 1
            if hits:
                d = max(hits, key=lambda d: len(gset & {tuple(p) for p in d["pixels"]}))
                per[g["class"]]["hit"] += 1
                per[g["class"]]["class_ok"] += d["class"] == g["class"]
                conf[row, CLS[d["class"]] - 1] += 1
                gy = np.mean([p[0] for p in g["pixels"]]); gx = np.mean([p[1] for p in g["pixels"]])
                loc.append(np.hypot((d["centroid_px"][0] - gx) * px_m[0], (d["centroid_px"][1] - gy) * px_m[1]))
            else:
                conf[row, 2] += 1
    n_empty = fr["tn"] + fr["fp"]
    return {
        "frame_precision": round(fr["tp"] / max(fr["tp"] + fr["fp"], 1), 3),
        "frame_recall": round(fr["tp"] / max(fr["tp"] + fr["fn"], 1), 3),
        "false_alarm_rate_empty_frames": round(fr["fp"] / max(n_empty, 1), 3),
        "region_recall": {c: round(v["hit"] / max(v["gt"], 1), 3) for c, v in per.items()},
        "class_accuracy_of_matched": {c: round(v["class_ok"] / max(v["hit"], 1), 3) for c, v in per.items()},
        "false_alarm_regions_per_frame": round(fa_regions / len(results), 3),
        "false_alarm_regions_on_bunds_roads": fa_confuser,
        "centroid_error_m_median": round(float(np.median(loc)), 2) if loc else None,
        "latency_ms_mean": round(float(np.mean([r["latency_ms"] for r in results])), 2),
        "latency_ms_p95": round(float(np.percentile([r["latency_ms"] for r in results], 95)), 2),
        "confusion": conf.tolist(), "gt_regions": {c: v["gt"] for c, v in per.items()}, "frames": len(results)}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--frames", type=int, default=300)
    ap.add_argument("--altitude", type=float, default=40.0)
    ap.add_argument("--npy-dir")
    ap.add_argument("--warm-dt", type=float, default=None, help="override the warm/dry excess threshold (K)")
    ap.add_argument("--out", default=os.path.join(HERE, "results"))
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    det = ThermalAnomalyDetector(altitude_m=a.altitude, **({"warm_dt": a.warm_dt} if a.warm_dt else {}))
    px_m = det.pixel_footprint_m()

    if a.npy_dir:                                                   # real frames, no labels
        rows = ["| frame | class | regions | top region | latency |", "|---|---|---|---|---|"]
        for p in sorted(glob.glob(os.path.join(a.npy_dir, "*.npy"))):
            r = det.analyse(np.load(p))
            render(r, os.path.join(a.out, os.path.basename(p)[:-4] + "_anomaly.png"))
            top = r["regions"][0] if r["regions"] else None
            rows.append(f"| {os.path.basename(p)} | {r['class']} | {r['n_regions']} | " +
                        (f"{top['class']} +{top['dt_peak_k']} K, {top['area_m2']} m², offset {top['offset_m']} m"
                         if top else "—") + f" | {r['latency_ms']} ms |")
        open(os.path.join(a.out, "real_frames.md"), "w").write("\n".join(rows) + "\n")
        print("\n".join(rows))
        return

    data = sim.dataset(a.frames)
    sweep = []
    for wdt in (3.0, 4.0, 5.0, 6.0, 7.0):
        d_ = ThermalAnomalyDetector(altitude_m=a.altitude, warm_dt=wdt)
        s_ = score([d_.analyse(T) for T, *_ in data], data, px_m)
        sweep.append((wdt, s_))
    new = [det.analyse(T) for T, *_ in data]
    old = [baseline(T) for T, *_ in data]
    s_new, s_old = score(new, data, px_m), score(old, data, px_m)
    both = [i for i, (_, _, g, _) in enumerate(data) if {r["class"] for r in g} == set(CLS)][:3]
    for i in both:
        render(new[i], os.path.join(a.out, f"example_{i:03d}.png"))
    json.dump({"new": s_new, "previous": s_old}, open(os.path.join(a.out, "thermal_eval.json"), "w"), indent=2)

    def row(name, f):
        return f"| {name} | {f(s_new)} | {f(s_old)} |"
    lines = ["# Task 12 — thermal anomaly detection: evaluation", "",
             f"{a.frames} labelled synthetic MLX90640 frames (sim_rice_field.py), altitude {a.altitude:g} m "
             f"→ pixel footprint {px_m[0]:.2f} × {px_m[1]:.2f} m. GT regions: "
             f"{s_new['gt_regions']['warm/dry']} warm/dry, {s_new['gt_regions']['burning/hotspot']} burning. "
             "Every frame also contains sun-heated bunds/roads (+2–4 K) as confusers.", "",
             "| Metric | New detector | Previous payload method |", "|---|---|---|",
             row("Frame precision", lambda s: s["frame_precision"]),
             row("Frame recall", lambda s: s["frame_recall"]),
             row("False-alarm rate on anomaly-free frames", lambda s: s["false_alarm_rate_empty_frames"]),
             row("Region recall — warm/dry", lambda s: s["region_recall"]["warm/dry"]),
             row("Region recall — burning/hotspot", lambda s: s["region_recall"]["burning/hotspot"]),
             row("Class accuracy of matched — warm/dry", lambda s: s["class_accuracy_of_matched"]["warm/dry"]),
             row("Class accuracy of matched — burning", lambda s: s["class_accuracy_of_matched"]["burning/hotspot"]),
             row("False-alarm regions per frame", lambda s: s["false_alarm_regions_per_frame"]),
             row("…of which on bunds/roads (total)", lambda s: s["false_alarm_regions_on_bunds_roads"]),
             row("Median centroid error (m)", lambda s: s["centroid_error_m_median"]),
             row("Latency mean / p95 (ms, this laptop)", lambda s: f"{s['latency_ms_mean']} / {s['latency_ms_p95']}"),
             "", f"## Operating point: warm/dry excess threshold (current {det.warm_dt:g} K)", "",
             "| warm_dt (K) | recall warm/dry | recall burning | false-alarm rate, empty frames | FA regions / frame |",
             "|---|---|---|---|---|"] + [
             f"| {w:g} | {s_['region_recall']['warm/dry']} | {s_['region_recall']['burning/hotspot']} | "
             f"{s_['false_alarm_rate_empty_frames']} | {s_['false_alarm_regions_per_frame']} |" for w, s_ in sweep] + [
             "", "Confusion of matched regions (rows: truth warm, burning; columns: predicted warm, burning, missed):", "",
             f"* new: {s_new['confusion']}", f"* previous: {s_old['confusion']}", "",
             " ".join(f"![example](example_{i:03d}.png)" for i in both), ""]
    open(os.path.join(a.out, "thermal_eval.md"), "w").write("\n".join(lines))
    print("\n".join(lines))


if __name__ == "__main__":
    main()
