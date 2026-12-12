"""
ai_auto.py — run the EdgeAI tasks on every product downlinked from the CubeSat.

Products arrive over Wi-Fi from the Pi 5 (POST /api/payload/image). As soon as
one is stored this worker analyses it with the task code, one job at a time in
a subprocess (task_runner.py), so telemetry handling is never blocked:

  OPT_*.jpg                         -> Task 11 vehicle detection
  THM_RAW_*.npy                     -> Task 12 thermal anomaly detection
  FUSION_*_rgb.jpg + _thermal.npy   -> Task 13 RGB + thermal fusion (once both halves are in)

Whatever the Pi already computed onboard (detections, anomaly regions, fused
cell counts) travels in the product metadata and is kept next to the ground
result, so the page shows onboard and ground side by side.
"""
import json
import os
import queue
import subprocess
import threading
import time
from datetime import datetime, timezone


class AutoAI:
    def __init__(self, image_dir, run_dir, python, runner, emit, log):
        self.image_dir, self.run_dir, self.python, self.runner = image_dir, run_dir, python, runner
        self.emit, self.log = emit, log
        self.q = queue.Queue()
        self.lock = threading.Lock()
        self.hist_path = os.path.join(run_dir, "auto_history.json")
        try:
            self.history = json.load(open(self.hist_path))
        except Exception:
            self.history = []
        threading.Thread(target=self._worker, daemon=True).start()

    # ------------------------------------------------------------------ intake
    @staticmethod
    def kind_of(name):
        n = name.upper()
        if n.startswith("FUSION") and (n.endswith("_RGB.JPG") or n.endswith("_THERMAL.NPY")):
            return "fusion"
        if n.startswith("THM_RAW") and n.endswith(".NPY"):
            return "thermal"
        if n.startswith("OPT") and n.endswith((".JPG", ".PNG")) and "_DET" not in n:
            return "detect"
        return None

    def on_file(self, name, meta):
        kind = self.kind_of(name)
        if not kind:
            return
        args, key = [os.path.join(self.image_dir, name)], name
        if kind == "fusion":
            stem = name.rsplit("_", 1)[0]
            rgb, npy = os.path.join(self.image_dir, stem + "_rgb.jpg"), os.path.join(self.image_dir, stem + "_thermal.npy")
            if not (os.path.exists(rgb) and os.path.exists(npy)):
                return                                   # wait for the other half of the pair
            args, key = [rgb, npy], stem
        rec = {"id": key, "kind": kind, "status": "queued", "files": [os.path.basename(a) for a in args],
               "utc": datetime.now(timezone.utc).isoformat(timespec="seconds"), "onboard": self._onboard(kind, meta),
               "adcs": (meta or {}).get("adcs"), "plan": (meta or {}).get("plan")}
        with self.lock:
            self.history = [h for h in self.history if h["id"] != key]
            self.history.insert(0, rec)
            del self.history[60:]
        self.emit("ai", rec)
        self.q.put((rec, args))

    @staticmethod
    def _onboard(kind, meta):
        meta = meta or {}
        if kind == "detect" and meta.get("detection"):
            d = meta["detection"]
            return {"count": d.get("count"), "timing_ms": d.get("timing_ms"), "model": d.get("model")}
        if kind == "thermal" and meta.get("anomaly"):
            a = meta["anomaly"]
            return {"class": a.get("class"), "n_regions": a.get("n_regions"), "latency_ms": a.get("latency_ms")}
        if kind == "fusion" and meta.get("fusion"):
            f = meta["fusion"]
            return {"method": f.get("method"), "cells": f.get("cells"), "area_m2": f.get("area_m2")}
        return None

    def list(self):
        with self.lock:
            return list(self.history)

    # ------------------------------------------------------------------ worker
    def _worker(self):
        while True:
            rec, args = self.q.get()
            rec["status"] = "running"
            self.emit("ai", rec)
            out = os.path.join(self.run_dir, "auto_" + rec["id"].rsplit(".", 1)[0])
            os.makedirs(out, exist_ok=True)
            t0 = time.time()
            try:
                p = subprocess.run([self.python, self.runner, rec["kind"], out, *args], capture_output=True, text=True,
                                   timeout=300, cwd=os.path.dirname(self.runner))
                res = json.loads(p.stdout.strip().splitlines()[-1]) if p.stdout.strip() else {"ok": False, "error": p.stderr[-300:]}
            except Exception as e:
                res = {"ok": False, "error": str(e)}
            rec.update(status="done" if res.get("ok") else "failed", result=res, ground_s=round(time.time() - t0, 1))
            self.log("AI %s on %s: %s" % (rec["kind"], rec["id"], self._summary(rec)))
            with self.lock:
                try:
                    json.dump(self.history, open(self.hist_path, "w"))
                except OSError:
                    pass
            self.emit("ai", rec)

    @staticmethod
    def _summary(rec):
        r = rec.get("result") or {}
        if not r.get("ok"):
            return "FAILED " + str(r.get("error", ""))[:80]
        if rec["kind"] == "detect":
            return "%d vehicles" % r.get("count", 0)
        if rec["kind"] == "thermal":
            return "%s, %d regions" % (r.get("class"), r.get("n_regions", 0))
        return ", ".join("%s %s m2" % (k, v) for k, v in (r.get("area_m2") or {}).items() if k != "normal")
