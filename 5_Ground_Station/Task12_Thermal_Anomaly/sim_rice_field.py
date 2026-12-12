"""
sim_rice_field.py — labelled synthetic MLX90640 frames of a rice field at 40-50 m.

Physically motivated, so the evaluation tests the hard cases a real field has:
  * daytime field 28-36 °C with a cross-frame gradient (sun / view angle) and
    low-frequency texture
  * flooded paddy patches 2-4 K COOLER
  * sun-heated bunds and roads, 2-4 K warmer — CONFUSERS, not anomalies
  * warm/dry patches (+5..+12 K, 3-25 px)                    label: warm/dry
  * active fires much smaller than a pixel: radiance mixing of a 500-800 °C
    flame covering 2-30 % of the ~1.3 m^2 pixel footprint, a little PSF blur
    into neighbours, clipped at the sensor's 300 °C limit     label: burning/hotspot
  * 0.25 K sensor noise and occasional dead pixels
Frames are 24x32 °C arrays; labels are per-pixel class maps + region lists.
"""
import numpy as np

H, W = 24, 32
K0 = 273.15


def blob(rng, size):
    """Random 4-connected blob of ~size pixels."""
    y, x = rng.integers(2, H - 2), rng.integers(2, W - 2)
    pts = {(y, x)}
    while len(pts) < size:
        cy, cx = list(pts)[rng.integers(len(pts))]
        dy, dx = [(0, 1), (1, 0), (0, -1), (-1, 0)][rng.integers(4)]
        ny, nx = cy + dy, cx + dx
        if 0 <= ny < H and 0 <= nx < W:
            pts.add((ny, nx))
    return list(pts)


def smooth_field(rng, amp):
    g = rng.normal(0, amp, (4, 5))
    yy, xx = np.mgrid[0:H, 0:W]
    fy, fx = yy / (H - 1) * 3, xx / (W - 1) * 4
    y0, x0 = fy.astype(int).clip(0, 2), fx.astype(int).clip(0, 3)
    ty, tx = fy - y0, fx - x0
    return ((1 - ty) * (1 - tx) * g[y0, x0] + (1 - ty) * tx * g[y0, x0 + 1] +
            ty * (1 - tx) * g[y0 + 1, x0] + ty * tx * g[y0 + 1, x0 + 1])


def frame(rng, p_empty=0.3):
    T = rng.uniform(28, 36) + smooth_field(rng, 0.8)
    yy, xx = np.mgrid[0:H, 0:W]
    T += rng.uniform(-1, 1) * (xx - W / 2) / W * 4                     # gradient up to ±2 K
    label = np.zeros((H, W), int)                                     # 0 normal 1 warm 2 burning
    confuser = np.zeros((H, W), bool)
    for _ in range(rng.integers(0, 3)):                               # flooded paddies
        for y, x in blob(rng, rng.integers(10, 60)):
            T[y, x] -= rng.uniform(2, 4)
    for _ in range(rng.integers(1, 4)):                               # bunds / roads
        dt = rng.uniform(2, 4)
        if rng.random() < 0.5:
            r = rng.integers(0, H); T[r, :] += dt; confuser[r, :] = True
        else:
            c = rng.integers(0, W); T[:, c] += dt; confuser[:, c] = True
    regions = []
    if rng.random() >= p_empty:
        for _ in range(rng.integers(0, 3)):                           # warm / dry patches
            pts = blob(rng, rng.integers(3, 26))
            dt = rng.uniform(5, 12)
            for y, x in pts:
                T[y, x] += dt * rng.uniform(0.8, 1.0); label[y, x] = 1
            regions.append({"class": "warm/dry", "pixels": pts, "dt": dt})
        for _ in range(rng.integers(0, 3)):                           # sub-pixel active fires
            y, x = rng.integers(1, H - 1), rng.integers(1, W - 1)
            f = rng.uniform(0.02, 0.30)
            tf = rng.uniform(500, 800)
            bg = T[y, x]
            core = ((1 - f) * (bg + K0) ** 4 + f * (tf + K0) ** 4) ** 0.25 - K0
            pts = [(y, x)]
            T[y, x] = core
            for dy, dx in ((0, 1), (1, 0), (0, -1), (-1, 0)):         # PSF spill into neighbours
                T[y + dy, x + dx] += 0.08 * (core - bg)
                if 0.08 * (core - bg) > 12:
                    pts.append((y + dy, x + dx))
            for py, px in pts:
                label[py, px] = 2
            regions.append({"class": "burning/hotspot", "pixels": pts, "fraction": round(f, 3),
                            "t_fire": round(tf), "t_pixel": round(min(core, 300), 1)})
        if not regions:                                              # make sure this frame has one
            pts = blob(rng, rng.integers(3, 15))
            for y, x in pts:
                T[y, x] += 7; label[y, x] = 1
            regions.append({"class": "warm/dry", "pixels": pts, "dt": 7})
    T = np.minimum(T, 300.0) + rng.normal(0, 0.25, (H, W))
    if rng.random() < 0.2:                                            # dead pixel
        T[rng.integers(H), rng.integers(W)] = np.nan
    return T, label, regions, confuser


def dataset(n=300, seed=7):
    rng = np.random.default_rng(seed)
    return [frame(rng) for _ in range(n)]
