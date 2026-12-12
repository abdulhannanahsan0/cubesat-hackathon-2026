#!/usr/bin/env python3
"""
gsd.py — ground sampling distance and pixels-on-target at the flight altitude.

  python gsd.py --alt 40 50 --hfov 84 --width 9152 --height 6944
  python gsd.py --alt 45 --sensor-width 7.4 --focal 4.7 --width 9152

Give either the horizontal field of view, or sensor width + focal length.
MEASURE the real footprint once (photograph a tape of known length from the
flight altitude) and pass --hfov from that — datasheet FOVs are often wrong.
Reports metres per pixel in the full frame AND in the 640-px model input, and
how many model pixels typical targets get (YOLO needs roughly >= 8-10 px).
"""
import argparse
import math

TARGETS = {"car (4.5 m)": 4.5, "van/truck (6 m)": 6.0, "person (0.5 m shoulders)": 0.5, "rice-field burn patch (5 m)": 5.0}

ap = argparse.ArgumentParser()
ap.add_argument("--alt", type=float, nargs="+", required=True, help="altitude(s) above ground, m")
ap.add_argument("--hfov", type=float, help="horizontal field of view, deg")
ap.add_argument("--sensor-width", type=float, help="mm")
ap.add_argument("--focal", type=float, help="mm")
ap.add_argument("--width", type=int, default=9152, help="image width, px (64 MP: 9152)")
ap.add_argument("--height", type=int, default=6944)
ap.add_argument("--model-input", type=int, default=640)
ap.add_argument("--tiles", type=int, default=1, help="tiles across (detect_tiled nx)")
a = ap.parse_args()
hfov = a.hfov if a.hfov else math.degrees(2 * math.atan(a.sensor_width / (2 * a.focal)))
for alt in a.alt:
    fw = 2 * alt * math.tan(math.radians(hfov) / 2)
    fh = fw * a.height / a.width
    gsd = fw / a.width
    # nx tiles with 15 % overlap cover the frame width with 640*(nx - (nx-1)*0.15) model pixels
    model_px = a.model_input * (a.tiles - (a.tiles - 1) * 0.15)
    gsd_m = fw / model_px
    print(f"\nAltitude {alt:g} m, HFOV {hfov:.1f}°: footprint {fw:.1f} x {fh:.1f} m")
    print(f"  full frame : {gsd * 100:.2f} cm/px")
    print(f"  model input: {gsd_m * 100:.1f} cm/px ({a.tiles}x{a.tiles} tiles)" if a.tiles > 1 else
          f"  model input: {gsd_m * 100:.1f} cm/px (whole frame resized to {a.model_input} px)")
    for name, size in TARGETS.items():
        px = size / gsd_m
        flag = "ok" if px >= 10 else "MARGINAL" if px >= 6 else "too small"
        print(f"    {name:<28} {px:6.1f} model px   {flag}")
