"""
thermal_anomaly.py — explainable thermal anomaly detection for MLX90640 frames (Task 12).

Pipeline (numpy only, ~1 ms per 32x24 frame):

  1. clean      repair dead / non-finite pixels with the median of their
                neighbours; optional averaging of N consecutive frames
  2. background local robust background B = median over a window that
                ignores the hottest pixels — a sun-warmed bund or road is
                compared with its own surroundings, not the field mean —
                capped at field median + bg_cap_k so a large burned patch
                cannot become its own background
  3. anomaly    dT = T - B ;  z = dT / sigma, sigma = 1.4826 * MAD(dT) (robust noise)
  4. regions    pixels with dT >= warm_dt AND z >= z_min, grouped by
                8-connected components; single pixels need dT >= single_px_dt;
                thin elongated regions (sun-warmed bunds, roads, field edges)
                are rejected unless hot enough to be burning
  5. classify   burning/hotspot if Tmax >= burn_abs_c or dT_peak >= burn_dt,
                warm/dry otherwise; score = 1 - exp(-dT_peak / score_scale)
  6. geometry   centroid, size in pixels and m^2 using the ground footprint
                of one pixel at the flight altitude (55° x 35° FOV MLX90640)

Note on burning: a fire much smaller than the ~1.3 m x 1.0 m pixel footprint
is averaged with the cooler ground in the same pixel, so a 600 °C flame can
read as 40-80 °C. That is why "burning" keys on the local excess dT, not only
on an absolute temperature.
"""
import math
import time
from typing import Any, Dict, List, Optional

import numpy as np

H, W = 24, 32
CLASSES = ("normal", "warm/dry", "burning/hotspot")


class ThermalAnomalyDetector:
    def __init__(self, warm_dt: float = 5.0, burn_dt: float = 15.0, burn_abs_c: float = 65.0,
                 z_min: float = 3.0, single_px_dt: float = 12.0, bg_window: int = 9,
                 hfov_deg: float = 55.0, vfov_deg: float = 35.0, altitude_m: float = 40.0,
                 score_scale: float = 10.0, bg_cap_k: float = 3.0):
        self.warm_dt, self.burn_dt, self.burn_abs_c = warm_dt, burn_dt, burn_abs_c
        self.z_min, self.single_px_dt, self.bg_window = z_min, single_px_dt, bg_window
        self.hfov, self.vfov, self.alt = hfov_deg, vfov_deg, altitude_m
        self.score_scale = score_scale
        self.bg_cap_k = bg_cap_k

    # ------------------------------------------------------------ geometry
    def pixel_footprint_m(self, altitude_m: Optional[float] = None):
        a = altitude_m or self.alt
        return (2 * a * math.tan(math.radians(self.hfov) / 2) / W,
                2 * a * math.tan(math.radians(self.vfov) / 2) / H)

    # --------------------------------------------------------------- steps
    @staticmethod
    def clean(frame: np.ndarray) -> np.ndarray:
        f = np.array(frame, dtype=np.float64).reshape(H, W)
        bad = ~np.isfinite(f) | (f < -40) | (f > 400)
        if bad.any():
            pad = np.pad(np.where(bad, np.nan, f), 1, mode="edge")
            for y, x in zip(*np.where(bad)):
                win = pad[y:y + 3, x:x + 3]
                f[y, x] = np.nanmedian(win) if np.isfinite(win).any() else np.nanmedian(f[~bad])
        return f

    def background(self, f: np.ndarray) -> np.ndarray:
        """Local robust background: sigma-clipped median of each window (symmetric, so
        neither hot anomalies nor cold flooded paddies drag it), vectorised."""
        r = self.bg_window // 2
        win = np.lib.stride_tricks.sliding_window_view(np.pad(f, r, mode="reflect"),
                                                       (2 * r + 1, 2 * r + 1)).reshape(H, W, -1)
        med = np.median(win, axis=2, keepdims=True)
        mad = np.median(np.abs(win - med), axis=2, keepdims=True) * 1.4826 + 0.1
        out = np.nanmedian(np.where(np.abs(win - med) <= 2.5 * mad, win, np.nan), axis=2)
        # A large anomaly fills its own window and would raise its own background;
        # the field-wide robust level + bg_cap_k bounds it from above.
        return np.minimum(out, float(np.median(f)) + self.bg_cap_k)

    @staticmethod
    def is_linear(ys: np.ndarray, xs: np.ndarray) -> bool:
        """Thin, elongated region (bund, road, field edge): second-moment axis ratio
        >= 4 and minor-axis width <= ~1.5 px."""
        if len(ys) < 5:
            return False
        cov = np.cov(np.vstack([xs, ys]).astype(float))
        ev = np.sort(np.linalg.eigvalsh(cov))
        minor, major = np.sqrt(max(ev[0], 1e-9)), np.sqrt(ev[1])
        return major / minor >= 4 and minor * 2 <= 1.5

    def on_linear_feature(self, comp, dT: np.ndarray) -> bool:
        """Is this candidate part of a thin linear warm feature? Grow it (hysteresis)
        through mildly warm pixels; a bund or road shows up as a long thin line even
        when only a short fragment crossed the detection threshold. Only thin
        candidates are judged this way, so a warm patch touching a bund survives."""
        ys = np.array([c[0] for c in comp]); xs = np.array([c[1] for c in comp])
        if self.is_linear(ys, xs):
            return True
        if min(np.ptp(ys), np.ptp(xs)) > 0:                 # candidate itself is not 1 px thin
            return False
        low = dT >= 0.4 * self.warm_dt
        grown, stack = set(comp), list(comp)
        while stack:
            cy, cx = stack.pop()
            for dy in (-1, 0, 1):
                for dx in (-1, 0, 1):
                    n = (cy + dy, cx + dx)
                    if 0 <= n[0] < H and 0 <= n[1] < W and low[n] and n not in grown:
                        grown.add(n); stack.append(n)
        gy = np.array([g[0] for g in grown]); gx = np.array([g[1] for g in grown])
        return len(grown) >= 6 and self.is_linear(gy, gx)

    @staticmethod
    def components(mask: np.ndarray) -> List[List[tuple]]:
        seen = np.zeros_like(mask, dtype=bool)
        comps = []
        for y, x in zip(*np.where(mask)):
            if seen[y, x]:
                continue
            stack, comp = [(y, x)], []
            seen[y, x] = True
            while stack:
                cy, cx = stack.pop()
                comp.append((cy, cx))
                for dy in (-1, 0, 1):
                    for dx in (-1, 0, 1):
                        ny, nx = cy + dy, cx + dx
                        if 0 <= ny < H and 0 <= nx < W and mask[ny, nx] and not seen[ny, nx]:
                            seen[ny, nx] = True
                            stack.append((ny, nx))
            comps.append(comp)
        return comps

    # ---------------------------------------------------------------- run
    def analyse(self, frames, altitude_m: Optional[float] = None) -> Dict[str, Any]:
        """frames: one 24x32 frame (or 768 values), or a list of frames to average."""
        t0 = time.perf_counter()
        arr = np.asarray(frames, dtype=np.float64)
        if arr.ndim == 1 or arr.shape == (H, W):
            arr = arr.reshape(1, H, W)
        else:
            arr = arr.reshape(-1, H, W)
        f = np.mean([self.clean(fr) for fr in arr], axis=0)
        bg = self.background(f)
        dT = f - bg
        sigma = max(1.4826 * float(np.median(np.abs(dT - np.median(dT)))), 0.15)
        z = dT / sigma
        cand = (dT >= self.warm_dt) & (z >= self.z_min)
        px_w, px_h = self.pixel_footprint_m(altitude_m)
        regions = []
        for comp in self.components(cand):
            ys, xs = np.array([c[0] for c in comp]), np.array([c[1] for c in comp])
            peak_dt = float(dT[ys, xs].max())
            if len(comp) == 1 and peak_dt < self.single_px_dt:
                continue                                    # isolated pixel: likely noise
            if peak_dt < self.burn_dt and self.on_linear_feature(comp, dT):
                continue                                    # sun-warmed bund / road / field edge
            tmax = float(f[ys, xs].max())
            burning = tmax >= self.burn_abs_c or peak_dt >= self.burn_dt
            w = np.clip(dT[ys, xs], 1e-6, None)
            cy, cx = float(np.average(ys, weights=w)), float(np.average(xs, weights=w))
            regions.append({
                "class": CLASSES[2] if burning else CLASSES[1],
                "centroid_px": [round(cx, 2), round(cy, 2)],
                # ground offset from nadir (x right / y forward), metres
                "offset_m": [round((cx - (W - 1) / 2) * px_w, 1), round(((H - 1) / 2 - cy) * px_h, 1)],
                "area_px": len(comp), "area_m2": round(len(comp) * px_w * px_h, 1),
                "t_max_c": round(tmax, 1), "t_background_c": round(float(np.mean(bg[ys, xs])), 1),
                "dt_peak_k": round(peak_dt, 1), "dt_mean_k": round(float(dT[ys, xs].mean()), 1),
                "z_peak": round(float(z[ys, xs].max()), 1),
                "score": round(1 - math.exp(-peak_dt / self.score_scale), 3),
                "pixels": [[int(x), int(y)] for y, x in comp]})
        regions.sort(key=lambda r: -r["score"])
        frame_class = (CLASSES[2] if any(r["class"] == CLASSES[2] for r in regions) else
                       CLASSES[1] if regions else CLASSES[0])
        return {"class": frame_class, "anomaly": bool(regions),
                "anomaly_score": regions[0]["score"] if regions else 0.0,
                "regions": regions, "n_regions": len(regions),
                "t_min_c": round(float(f.min()), 1), "t_max_c": round(float(f.max()), 1),
                "t_median_c": round(float(np.median(f)), 1), "noise_sigma_k": round(sigma, 2),
                "pixel_footprint_m": [round(px_w, 2), round(px_h, 2)], "frames_averaged": int(arr.shape[0]),
                "latency_ms": round((time.perf_counter() - t0) * 1000, 2),
                "_maps": {"temperature": f, "background": bg, "dT": dT}}


def render(result: Dict[str, Any], path: str, scale: int = 20) -> bool:
    """Anomaly map: temperature colormap with region outlines and labels."""
    try:
        import cv2
    except ImportError:
        return False
    f = result["_maps"]["temperature"]
    lo, hi = float(np.percentile(f, 1)), float(max(np.percentile(f, 99.5), np.percentile(f, 1) + 1))
    img = cv2.applyColorMap(np.uint8(np.clip((f - lo) / (hi - lo), 0, 1) * 255), cv2.COLORMAP_INFERNO)
    img = cv2.resize(img, (W * scale, H * scale), interpolation=cv2.INTER_NEAREST)
    colors = {"warm/dry": (0, 215, 255), "burning/hotspot": (60, 60, 255)}
    for i, r in enumerate(result["regions"]):
        m = np.zeros((H, W), np.uint8)
        for x, y in r["pixels"]:
            m[y, x] = 255
        m = cv2.resize(m, (W * scale, H * scale), interpolation=cv2.INTER_NEAREST)
        cnts, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        cv2.drawContours(img, cnts, -1, colors.get(r["class"], (255, 255, 255)), 2)
        cx, cy = r["centroid_px"]
        cv2.putText(img, f"{i + 1}:{'BURN' if r['class'].startswith('burn') else 'WARM'} +{r['dt_peak_k']:.0f}K",
                    (int(cx * scale) + 6, int(cy * scale) - 6), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 1)
    bar = np.zeros((28, img.shape[1], 3), np.uint8)
    cv2.putText(bar, f"{result['class'].upper()}  regions {result['n_regions']}  "
                f"T {result['t_min_c']:.0f}..{result['t_max_c']:.0f} C  {result['latency_ms']:.1f} ms",
                (8, 19), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1)
    img = np.vstack([bar, img])
    return bool(cv2.imwrite(path, img))
