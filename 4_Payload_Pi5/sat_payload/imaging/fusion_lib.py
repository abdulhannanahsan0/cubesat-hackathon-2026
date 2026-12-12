"""
fusion_lib.py — RGB + MLX90640 fusion for agricultural burn assessment (Task 13).

Unit of analysis: one thermal pixel (~1.3 x 1.0 m at 40 m) and the patch of
the RGB image that sees the same ground.

  Alignment     thermal pixel -> RGB pixel box, from the two fields of view
                (tangent-plane mapping) plus a calibrated offset/rotation;
                the RGB camera's wider FOV means the thermal frame covers only
                its central part.
  Features      RGB: mean colour, brightness, saturation, excess green,
                redness, dark-pixel and flame-colour fractions, texture.
                Thermal: T, dT and z from the Task 12 background model, and
                the strongest dT in the 3x3 neighbourhood.
  Classifiers   multinomial logistic regression on any feature subset
                (RGB-only / thermal-only / fused) — small, fast, inspectable
                weights — and an explainable rule-based decision fusion.
Classes: 0 normal, 1 dry/warm, 2 burned, 3 actively burning.
"""
import json
import math
from dataclasses import asdict, dataclass
from typing import Dict, List, Tuple

import numpy as np

CLASSES = ["normal", "dry/warm", "burned", "burning"]
H, W = 24, 32
RGB_FEATURES = ["r", "g", "b", "value", "saturation", "exg", "redness", "dark_frac", "flame_frac", "texture"]
THERMAL_FEATURES = ["t_c", "dt", "z", "dt_nbr_max"]
ALL_FEATURES = RGB_FEATURES + THERMAL_FEATURES


@dataclass
class Alignment:
    rgb_hfov: float = 84.0       # deg — measure for the installed lens
    rgb_vfov: float = 66.0
    thm_hfov: float = 55.0       # MLX90640 55° variant
    thm_vfov: float = 35.0
    dx_px: float = 0.0           # RGB-pixel offset of the thermal boresight (calibrate)
    dy_px: float = 0.0
    rot_deg: float = 0.0

    def cell_box(self, u: int, v: int, rgb_w: int, rgb_h: int) -> Tuple[int, int, int, int]:
        """RGB pixel box (x0, y0, x1, y1) seeing the same ground as thermal pixel (u, v)."""
        th, tv = math.tan(math.radians(self.thm_hfov) / 2), math.tan(math.radians(self.thm_vfov) / 2)
        rh, rv = math.tan(math.radians(self.rgb_hfov) / 2), math.tan(math.radians(self.rgb_vfov) / 2)
        c, s = math.cos(math.radians(self.rot_deg)), math.sin(math.radians(self.rot_deg))

        def to_rgb(uu, vv):
            ax = (2 * uu / W - 1) * th          # tangent-plane coordinates of the ray
            ay = (2 * vv / H - 1) * tv
            ax, ay = c * ax - s * ay, s * ax + c * ay
            return (rgb_w / 2 * (1 + ax / rh) + self.dx_px, rgb_h / 2 * (1 + ay / rv) + self.dy_px)

        x0, y0 = to_rgb(u, v)
        x1, y1 = to_rgb(u + 1, v + 1)
        xa, xb = sorted((x0, x1)); ya, yb = sorted((y0, y1))
        return (int(max(0, xa)), int(max(0, ya)), int(min(rgb_w, max(xa + 1, xb))), int(min(rgb_h, max(ya + 1, yb))))

    def to_json(self) -> Dict:
        return asdict(self)


def rgb_cell_features(patch: np.ndarray) -> List[float]:
    """patch: HxWx3 uint8 BGR (OpenCV order)."""
    p = patch.reshape(-1, 3).astype(np.float64) / 255.0
    b, g, r = p[:, 0], p[:, 1], p[:, 2]
    mx, mn = p.max(1), p.min(1)
    sat = np.where(mx > 1e-6, (mx - mn) / np.maximum(mx, 1e-6), 0)
    # flame colour by ratios (robust to illumination): strongly red-over-green, almost no blue
    flame = (r > 0.55) & (r >= 1.45 * g) & (b <= 0.30 * r)
    return [r.mean(), g.mean(), b.mean(), mx.mean(), sat.mean(), (2 * g - r - b).mean(),
            (r - (g + b) / 2).mean(), (mx < 0.22).mean(), flame.mean(), mx.std()]


def extract(rgb_bgr: np.ndarray, thermal_maps: Dict[str, np.ndarray], align: Alignment) -> np.ndarray:
    """(768, len(ALL_FEATURES)) feature matrix, row = thermal pixel (v*32 + u)."""
    hh, ww = rgb_bgr.shape[:2]
    T, dT = thermal_maps["temperature"], thermal_maps["dT"]
    sigma = max(1.4826 * float(np.median(np.abs(dT - np.median(dT)))), 0.15)
    pad = np.pad(dT, 1, mode="edge")
    nbr = np.max(np.stack([pad[dy:dy + H, dx:dx + W] for dy in range(3) for dx in range(3)]), axis=0)
    X = np.zeros((H * W, len(ALL_FEATURES)))
    for v in range(H):
        for u in range(W):
            x0, y0, x1, y1 = align.cell_box(u, v, ww, hh)
            X[v * W + u, :len(RGB_FEATURES)] = rgb_cell_features(rgb_bgr[y0:y1, x0:x1])
            X[v * W + u, len(RGB_FEATURES):] = [T[v, u], dT[v, u], dT[v, u] / sigma, nbr[v, u]]
    return X


class LogReg:
    """Multinomial logistic regression with standardisation, L2 and class balancing."""

    def __init__(self, features: List[str]):
        self.features = list(features)
        self.idx = [ALL_FEATURES.index(f) for f in self.features]

    def _prep(self, X):
        return (X[:, self.idx] - self.mu) / self.sd

    def fit(self, X, y, epochs=400, lr=0.5, l2=1e-3):
        Xs = X[:, self.idx]
        self.mu, self.sd = Xs.mean(0), Xs.std(0) + 1e-9
        Z = (Xs - self.mu) / self.sd
        k = len(CLASSES)
        Y = np.eye(k)[y]
        cw = len(y) / (k * np.maximum(np.bincount(y, minlength=k), 1))          # balance rare classes
        sw = cw[y][:, None]
        self.Wt = np.zeros((Z.shape[1], k)); self.b = np.zeros(k)
        for _ in range(epochs):
            P = self._softmax(Z @ self.Wt + self.b)
            G = (P - Y) * sw / len(y)
            self.Wt -= lr * (Z.T @ G + l2 * self.Wt)
            self.b -= lr * G.sum(0)
        return self

    @staticmethod
    def _softmax(A):
        A = A - A.max(1, keepdims=True)
        E = np.exp(A)
        return E / E.sum(1, keepdims=True)

    def predict_proba(self, X):
        return self._softmax(self._prep(X) @ self.Wt + self.b)

    def predict(self, X):
        return self.predict_proba(X).argmax(1)

    def save(self, path):
        json.dump({"features": self.features, "mu": self.mu.tolist(), "sd": self.sd.tolist(),
                   "W": self.Wt.tolist(), "b": self.b.tolist(), "classes": CLASSES}, open(path, "w"), indent=1)

    @classmethod
    def load(cls, path):
        d = json.load(open(path))
        m = cls(d["features"])
        m.mu, m.sd, m.Wt, m.b = (np.array(d[k]) for k in ("mu", "sd", "W", "b"))
        return m


def rule_fusion(X: np.ndarray) -> np.ndarray:
    """Explainable decision fusion — each line is one physical argument."""
    f = {n: X[:, i] for i, n in enumerate(ALL_FEATURES)}
    out = np.zeros(len(X), int)
    green = f["exg"] > 0.25                                # living crop (dry plants/stubble sit near 0.1)
    dark = f["value"] < 0.30                               # ash, water and shadow are all dark ...
    grey = (f["b"] - f["r"]) < 0.03                        # ... but ash is neutral grey, water/shadow blue-ish
    brown = (f["redness"] > 0.03) & ~green                 # dry vegetation and stubble: yellow-brown
    out[brown & ~dark & (f["dt"] >= 3.5)] = 1              # brown AND warm -> dry/warm (cool stubble stays normal)
    out[dark & grey] = 2                                   # grey ash -> burned, whether still warm or cooled
    peak = f["dt"] >= f["dt_nbr_max"] - 1e-6               # a fire is the local thermal maximum, not its spill
    out[peak & ((f["dt"] >= 15) | ((f["flame_frac"] > 0.02) & (f["dt"] >= 5)))] = 3
    return out


def metrics(y_true: np.ndarray, y_pred: np.ndarray) -> Dict:
    k = len(CLASSES)
    cm = np.zeros((k, k), int)
    np.add.at(cm, (y_true, y_pred), 1)
    prec = cm.diagonal() / np.maximum(cm.sum(0), 1)
    rec = cm.diagonal() / np.maximum(cm.sum(1), 1)
    f1 = 2 * prec * rec / np.maximum(prec + rec, 1e-9)
    present = cm.sum(1) > 0
    return {"accuracy": round(float(cm.diagonal().sum() / cm.sum()), 4),
            "macro_f1": round(float(f1[present].mean()), 4),
            "f1": {c: round(float(v), 3) for c, v in zip(CLASSES, f1)},
            "recall": {c: round(float(v), 3) for c, v in zip(CLASSES, rec)},
            "confusion": cm.tolist()}
