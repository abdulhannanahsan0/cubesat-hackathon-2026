#!/usr/bin/env python3
"""
task_runner.py — runs the hackathon task code on demand for the ground station.

The GS server calls this in a subprocess (so a heavy or failing analysis can
never stall telemetry) and reads one JSON object from stdout:

  python3 task_runner.py adcs    <out_dir> [log.csv]      Tasks 8, 9, 10
  python3 task_runner.py detect  <out_dir> [image]        Task 11
  python3 task_runner.py thermal <out_dir> [frame.npy|.csv] Task 12
  python3 task_runner.py fusion  <out_dir> [rgb.jpg frame.npy] Task 13
  python3 task_runner.py ned     <out_dir> [capture.txt]   Task 7 (serial capture of the HW-290 sketch)

Without an input file each task runs on built-in demo data (the same
simulators the task folders use for validation), so the jury can exercise
every algorithm from the GS even with no flight data.
"""
import json
import os
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))

def _find_tasks_dir(gds):
    """Folder holding the TaskNN_* trees: one level up in the submission layout
    (5_Ground_Station/), two levels up in the original Hackathon/CubeSat_Fixed layout."""
    for d in (os.path.join(gds, ".."), os.path.join(gds, "..", "..")):
        if os.path.isdir(os.path.join(d, "Task06_CORTEX_Ground_Station")):
            return os.path.abspath(d)
    return os.path.abspath(os.path.join(gds, "..", ".."))

def _find_payload_dir(tasks):
    """sat_payload / drone-detect-submission: beside the tasks, or in 4_Payload_Pi5/."""
    alt = os.path.join(tasks, "..", "4_Payload_Pi5")
    return os.path.abspath(alt) if os.path.isdir(alt) else tasks
HACK = _find_tasks_dir(HERE)
PAYLOAD = _find_payload_dir(HACK)
ADCS = os.path.join(HACK, "Task08_09_10_ADCS")
DET = os.path.join(PAYLOAD, "drone-detect-submission")
PAYLOAD_IMG = os.path.join(PAYLOAD, "sat_payload", "imaging")
T12 = os.path.join(HACK, "Task12_Thermal_Anomaly")
T13 = os.path.join(HACK, "Task13_RGB_Thermal_Fusion")


def rel(path):
    """URL path the GS serves for a file inside the dashboard folder."""
    return "/" + os.path.relpath(path, HERE).replace(os.sep, "/")


def need(*mods):
    missing = []
    for m in mods:
        try:
            __import__(m)
        except ImportError:
            missing.append({"cv2": "opencv-python-headless"}.get(m, m))
    if missing:
        raise RuntimeError("missing Python packages on the GS laptop: pip install " + " ".join(missing))


# ------------------------------------------------------------------ Tasks 8-10
def adcs(out, log=None):
    need("numpy", "matplotlib")
    if not log:
        log = os.path.join(out, "demo_flight.csv")
        subprocess.run([sys.executable, os.path.join(ADCS, "tools", "sim_flight.py"), log], check=True,
                       capture_output=True)
    res = {"input": os.path.basename(log), "demo": "SYNTHETIC" in open(log).readline()}
    for script, key in (("task8_drift.py", "task8"), ("task9_fusion.py", "task9"), ("task10_rate_kf.py", "task10")):
        d = os.path.join(out, key)
        p = subprocess.run([sys.executable, os.path.join(ADCS, script), log, "--out", d],
                           capture_output=True, text=True, cwd=ADCS, timeout=600)
        if p.returncode:
            raise RuntimeError(f"{script} failed: {p.stderr.strip()[-300:]}")
        res[key] = json.load(open(os.path.join(d, f"{key}_result.json")))
        res[key]["plots"] = [rel(os.path.join(d, f)) for f in sorted(os.listdir(d)) if f.endswith(".png")]
        res[key]["report"] = rel(os.path.join(d, f"{key}_report.md"))
    # task 9 needs task 8's drift: rerun reads ../task8 — both live under the same out dir
    return res


# --------------------------------------------------------------------- Task 11
def detect(out, image=None):
    need("numpy", "cv2", "onnxruntime")
    import cv2
    sys.path.insert(0, DET)
    from detector import Detector, draw
    if not image:
        imgs = sorted((os.path.join(HERE, "payload_images", f) for f in os.listdir(os.path.join(HERE, "payload_images"))
                       if f.lower().endswith((".jpg", ".png")) and "_det" not in f
                       and f.upper().startswith("OPT")), key=os.path.getmtime)   # optical camera frames only
        if not imgs:
            raise RuntimeError("no camera image downlinked yet - choose a file")
        image = imgs[-1]
    img = cv2.imread(image)
    if img is None:
        raise RuntimeError("could not read the image")
    det = Detector()
    det.detect(img)                                         # warm-up
    dets, t = det.detect(img)
    dst = os.path.join(out, "detections.jpg")
    cv2.imwrite(dst, draw(img.copy(), dets, f"{len(dets)} vehicles  {t['total_ms']:.0f} ms"))
    return {"input": os.path.basename(image), "count": len(dets), "timing_ms": {k: round(v, 1) for k, v in t.items()},
            "detections": dets[:100], "image": rel(dst), "size": [img.shape[1], img.shape[0]],
            "model": os.path.basename(det.model_path), "pre_processing": det.resize}


# --------------------------------------------------------------------- Task 12
def thermal(out, frame=None):
    need("numpy", "cv2")
    import numpy as np
    sys.path.insert(0, PAYLOAD_IMG)
    sys.path.insert(0, T12)
    from thermal_anomaly import ThermalAnomalyDetector, render
    truth = None
    if frame and frame.endswith(".npy"):
        T = np.load(frame).reshape(24, 32)
    elif frame:
        T = np.loadtxt(frame, delimiter=",").reshape(24, 32)
    else:
        import sim_rice_field as sim
        rng = np.random.default_rng(int(time.time()) % 10000)
        while True:                                          # a demo frame with something to find
            T, label, gts, _ = sim.frame(rng, p_empty=0.0)
            if gts:
                break
        truth = [{"class": g["class"], "pixels": len(g["pixels"])} for g in gts]
    r = ThermalAnomalyDetector().analyse(T)
    dst = os.path.join(out, "anomaly_map.png")
    render(r, dst)
    r.pop("_maps")
    for g in r["regions"]:
        g.pop("pixels", None)
    r["image"] = rel(dst)
    r["input"] = os.path.basename(frame) if frame else "demo rice-field frame (synthetic)"
    r["truth"] = truth
    return r


# --------------------------------------------------------------------- Task 13
def fusion(out, rgb=None, npy=None):
    need("numpy", "cv2")
    import cv2
    import numpy as np
    sys.path.insert(0, PAYLOAD_IMG)
    sys.path.insert(0, T13)
    from fusion_lib import CLASSES, Alignment, LogReg, extract, metrics, rule_fusion
    from thermal_anomaly import ThermalAnomalyDetector
    truth = None
    if rgb and npy:
        bgr, T = cv2.imread(rgb), np.load(npy).reshape(24, 32)
    else:
        import sim_paired
        rng = np.random.default_rng(int(time.time()) % 10000)
        area = sim_paired.area_params(rng)
        while True:
            bgr, T, label = sim_paired.capture(rng, area)
            if (label > 0).sum() > 20:
                break
        truth = label
    align = Alignment()
    td = ThermalAnomalyDetector().analyse(T)
    X = extract(bgr, td["_maps"], align)
    model_path = os.path.join(T13, "results", "fusion_model.json")
    pred = LogReg.load(model_path).predict(X) if os.path.exists(model_path) else rule_fusion(X)
    pred_rule = rule_fusion(X)
    col = {1: (0, 200, 255), 2: (60, 60, 60), 3: (0, 0, 255)}

    def overlay(lmap, title):
        o = bgr.copy()
        for v in range(24):
            for u in range(32):
                k = int(lmap[v, u])
                if k:
                    x0, y0, x1, y1 = align.cell_box(u, v, bgr.shape[1], bgr.shape[0])
                    cv2.rectangle(o, (x0, y0), (x1 - 1, y1 - 1), col[k], 2)
        cv2.rectangle(o, (0, 0), (o.shape[1], 30), (0, 0, 0), -1)
        cv2.putText(o, title, (10, 21), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (255, 255, 255), 1)
        return o
    pm = pred.reshape(24, 32)
    panes = [overlay(pm, "RGB + thermal fusion (yellow dry/warm, grey burned, red burning)")]
    if truth is not None:
        panes.insert(0, overlay(truth, "ground truth"))
    dst = os.path.join(out, "fusion.jpg")
    cv2.imwrite(dst, np.hstack(panes))
    px = td["pixel_footprint_m"]
    res = {"input": "demo paired capture (synthetic)" if truth is not None else f"{os.path.basename(rgb)} + {os.path.basename(npy)}",
           "image": rel(dst), "method": "feature fusion (logistic regression)" if os.path.exists(model_path) else "rule fusion",
           "cells": {c: int((pred == i).sum()) for i, c in enumerate(CLASSES)},
           "area_m2": {c: round(int((pred == i).sum()) * px[0] * px[1], 1) for i, c in enumerate(CLASSES)}}
    if truth is not None:
        res["this_capture"] = {"fusion": metrics(truth.ravel(), pred)["macro_f1"],
                               "rule_fusion": metrics(truth.ravel(), pred_rule)["macro_f1"]}
    ev = os.path.join(T13, "results", "fusion_eval.json")
    if os.path.exists(ev):
        res["held_out_evaluation"] = {k: v["macro_f1"] for k, v in json.load(open(ev)).items()}
    return res


# ---------------------------------------------------------------------- Task 7
T7 = os.path.join(HACK, "Task07_Body_to_NED", "tools")


def ned(out, capture=None):
    sys.path.insert(0, T7)
    import task7_lib
    if not capture:
        capture = os.path.join(out, "demo_capture.txt")
        with open(capture, "w") as f:
            for ln in task7_lib.SimBoard(seed=int(time.time()) % 1000).lines(120.0):
                f.write(ln + "\n")
    r = task7_lib.analyse(capture, out)
    r["plots"] = [rel(p) for p in r["plots"]]
    return r


# ---------------------------------------------------------------------- Task 4
T4 = os.path.join(HACK, "Task04_CLTU_Generator", "cltu_generator")


def cltu(out, *_):
    """Team-mate's C++ CLTU generator: unit tests + reference vectors (built with CMake if needed)."""
    b = os.path.join(T4, "build")
    if not os.path.exists(os.path.join(b, "cltu_cli")):
        for cmd in (["cmake", "-S", T4, "-B", b, "-DCMAKE_BUILD_TYPE=Release"], ["cmake", "--build", b, "-j4"]):
            p = subprocess.run(cmd, capture_output=True, text=True)
            if p.returncode:
                raise RuntimeError("build failed: " + (p.stderr or p.stdout)[-300:])
    tests = subprocess.run([os.path.join(b, "cltu_tests")], capture_output=True, text=True, cwd=b)
    vec = subprocess.run([os.path.join(b, "cltu_cli"), "verify", os.path.join(T4, "sample_vectors.txt")],
                         capture_output=True, text=True, cwd=b)
    lines = lambda t: [l for l in t.splitlines() if l.startswith(("PASS", "FAIL"))]
    return {"input": "cltu_tests + sample_vectors.txt", "tests": lines(tests.stdout), "tests_ok": tests.returncode == 0,
            "vectors": lines(vec.stdout), "vectors_ok": vec.returncode == 0}


def finite(o):
    """JSON for the browser: no Infinity/NaN."""
    if isinstance(o, float):
        return o if o == o and abs(o) != float("inf") else None
    if isinstance(o, dict):
        return {k: finite(v) for k, v in o.items()}
    if isinstance(o, (list, tuple)):
        return [finite(v) for v in o]
    return o


def main():
    task, out, *args = sys.argv[1:]
    os.makedirs(out, exist_ok=True)
    t0 = time.time()
    try:
        r = {"adcs": adcs, "detect": detect, "thermal": thermal, "fusion": fusion, "ned": ned, "cltu": cltu}[task](out, *args)
        r = {"ok": True, "task": task, "seconds": round(time.time() - t0, 2), **r}
    except Exception as e:
        r = {"ok": False, "task": task, "error": str(e)}
    print(json.dumps(finite(r), default=lambda o: o.tolist() if hasattr(o, "tolist") else str(o)))


if __name__ == "__main__":
    main()
