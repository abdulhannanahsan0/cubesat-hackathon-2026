"""
sim_paired.py — synthetic paired RGB (640x480, 84°x66° FOV) + MLX90640 (32x24, 55°x35°) captures.

Each capture has a 24x32 truth label map: 0 normal, 1 dry/warm, 2 burned, 3 burning.
The scene contains the ambiguities that make a single sensor fail in a real field:

  normal  green crop; ripening patches; cool flooded paddy / cloud shadow (dark);
          cool harvested stubble (yellow-brown, same colour as dry vegetation);
          sun-warmed bunds (+2..4 K)
  dry/warm  yellow-brown dry vegetation, +4..+10 K
  burned  ash, dark grey; recent burns still +3..+10 K, old burns at ambient
  burning flame specks on a fraction of the cell + smoke haze drifting over
          neighbours; sub-pixel fire radiance mixing in the thermal pixel

Per AREA (a flight over one field): ambient temperature, illumination gain,
colour cast and an unknown camera misalignment of up to ±0.7 thermal pixel.
"""
import math

import numpy as np

H, W = 24, 32
RW, RH = 640, 480
K0 = 273.15
# RGB appearance (r, g, b) in 0..1
APPEAR = {"crop": (0.20, 0.55, 0.25), "ripening": (0.42, 0.56, 0.26), "water": (0.13, 0.17, 0.20),
          "stubble": (0.62, 0.52, 0.30), "bund": (0.50, 0.42, 0.31), "dry": (0.64, 0.53, 0.29),
          "ash": (0.17, 0.17, 0.16), "flame": (1.0, 0.62, 0.12), "smoke": (0.62, 0.62, 0.64)}


def blob(rng, size):
    y, x = rng.integers(1, H - 1), rng.integers(1, W - 1)
    pts = {(y, x)}
    while len(pts) < size:
        cy, cx = list(pts)[rng.integers(len(pts))]
        dy, dx = [(0, 1), (1, 0), (0, -1), (-1, 0)][rng.integers(4)]
        if 0 <= cy + dy < H and 0 <= cx + dx < W:
            pts.add((cy + dy, cx + dx))
    return list(pts)


def area_params(rng):
    return {"ambient": rng.uniform(26, 36), "gain": rng.uniform(0.75, 1.2),
            "cast": rng.uniform(-0.04, 0.04, 3), "dx": rng.uniform(-0.7, 0.7), "dy": rng.uniform(-0.7, 0.7)}


def capture(rng, area, thm_hfov=55.0, thm_vfov=35.0, rgb_hfov=84.0, rgb_vfov=66.0):
    label = np.zeros((H, W), int)
    surface = np.full((H, W), "crop", dtype=object)
    dT = rng.normal(0, 0.4, (H, W)) + np.linspace(-1, 1, W)[None, :] * rng.uniform(0, 1.5)
    for y, x in blob(rng, rng.integers(10, 60)):
        surface[y, x] = "ripening"
    for _ in range(rng.integers(0, 3)):
        for y, x in blob(rng, rng.integers(8, 50)):
            surface[y, x] = "water"; dT[y, x] -= rng.uniform(2, 4)
    for _ in range(rng.integers(0, 3)):
        for y, x in blob(rng, rng.integers(6, 40)):
            surface[y, x] = "stubble"; dT[y, x] += rng.uniform(0, 2)
    if rng.random() < 0.7:
        r = rng.integers(0, H); surface[r, :] = "bund"; dT[r, :] += rng.uniform(2, 4)
    for _ in range(rng.integers(0, 3)):
        d = rng.uniform(4, 10)
        for y, x in blob(rng, rng.integers(4, 30)):
            surface[y, x] = "dry"; label[y, x] = 1; dT[y, x] += d * rng.uniform(0.85, 1.0)
    for _ in range(rng.integers(0, 3)):
        recent = rng.random() < 0.55
        d = rng.uniform(3, 10) if recent else rng.uniform(0, 2)
        for y, x in blob(rng, rng.integers(4, 35)):
            surface[y, x] = "ash"; label[y, x] = 2; dT[y, x] += d * rng.uniform(0.8, 1.0)
    fires = []
    for _ in range(rng.integers(0, 3)):
        y, x = rng.integers(1, H - 1), rng.integers(1, W - 1)
        f = rng.uniform(0.03, 0.3)
        fires.append((y, x, f))
        label[y, x] = 3
        bg = area["ambient"] + dT[y, x]
        core = ((1 - f) * (bg + K0) ** 4 + f * (rng.uniform(500, 800) + K0) ** 4) ** 0.25 - K0
        dT[y, x] = core - area["ambient"]
        for ny, nx in ((y, x + 1), (y + 1, x), (y, x - 1), (y - 1, x)):
            dT[ny, nx] += 0.06 * (core - bg)
    T = np.minimum(area["ambient"] + dT, 300) + rng.normal(0, 0.25, (H, W))

    # ---- RGB render: each RGB pixel looks up the cell it sees (with the true misalignment)
    th, tv = math.tan(math.radians(thm_hfov) / 2), math.tan(math.radians(thm_vfov) / 2)
    rh, rv = math.tan(math.radians(rgb_hfov) / 2), math.tan(math.radians(rgb_vfov) / 2)
    xs = (np.arange(RW) + 0.5) / RW * 2 - 1
    ys = (np.arange(RH) + 0.5) / RH * 2 - 1
    u = ((xs * rh / th) + 1) * W / 2 + area["dx"]
    v = ((ys * rv / tv) + 1) * H / 2 + area["dy"]
    U, V = np.meshgrid(u, v)
    inside = (U >= 0) & (U < W) & (V >= 0) & (V < H)
    ui, vi = np.clip(U.astype(int), 0, W - 1), np.clip(V.astype(int), 0, H - 1)
    base = np.array([[APPEAR[s] for s in row] for row in surface])          # H,W,3 rgb
    img = np.where(inside[..., None], base[vi, ui], np.array(APPEAR["crop"]))
    img = img * (1 + rng.normal(0, 0.10, (RH, RW, 1))) + rng.normal(0, 0.03, (RH, RW, 3))
    for (fy, fx, f) in fires:                                                # flame specks + smoke
        cell = (vi == fy) & (ui == fx) & inside
        specks = cell & (rng.random((RH, RW)) < f)
        img[specks] = APPEAR["flame"]
        sy, sx = fy + rng.integers(-2, 3), fx + rng.integers(-2, 3)
        haze = inside & (np.abs(vi - sy) <= 1) & (np.abs(ui - sx) <= 2)
        a = rng.uniform(0.25, 0.55)
        img[haze] = (1 - a) * img[haze] + a * np.array(APPEAR["smoke"])
    img = np.clip(img * area["gain"] + area["cast"], 0, 1)
    bgr = (img[..., ::-1] * 255).astype(np.uint8)
    return bgr, T, label
