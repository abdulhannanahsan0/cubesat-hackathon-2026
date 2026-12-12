#!/usr/bin/env python3
"""
make_dataset.py — build the labelled-pairs index evaluate_fusion.py --dataset reads.

  python3 make_dataset.py <folder with FUSION_*_rgb.jpg + FUSION_*_thermal.npy> --area-by-folder
  python3 make_dataset.py flights/ --out pairs.json

Each CAPTURE_FUSION on the payload already saves a synchronised pair with one
timestamp (…_rgb.jpg + …_thermal.npy). This script indexes them, assigns an
area id (one sub-folder per flight/field with --area-by-folder, so the train /
test split is by area), and creates a 24x32 label template per pair
(labels/<stem>.csv, all 0) to fill in: 0 normal, 1 dry/warm, 2 burned,
3 actively burning — one value per thermal pixel, judged from the RGB
image and field notes.
"""
import argparse
import glob
import json
import os

ap = argparse.ArgumentParser()
ap.add_argument("folder")
ap.add_argument("--out", default="pairs.json")
ap.add_argument("--area-by-folder", action="store_true")
a = ap.parse_args()
pairs = []
for rgb in sorted(glob.glob(os.path.join(a.folder, "**", "*_rgb.jpg"), recursive=True)):
    stem = rgb[:-len("_rgb.jpg")]
    npy = stem + "_thermal.npy"
    if not os.path.exists(npy):
        continue
    lab_dir = os.path.join(os.path.dirname(rgb), "labels")
    os.makedirs(lab_dir, exist_ok=True)
    lab = os.path.join(lab_dir, os.path.basename(stem) + ".csv")
    if not os.path.exists(lab):
        with open(lab, "w") as f:
            f.write("\n".join(",".join("0" for _ in range(32)) for _ in range(24)) + "\n")
    area = os.path.relpath(os.path.dirname(rgb), a.folder) if a.area_by_folder else 0
    pairs.append({"rgb": rgb, "thermal_npy": npy, "labels_csv": lab, "area": area})
json.dump({"alignment": {"rgb_hfov": 84.0, "rgb_vfov": 66.0, "thm_hfov": 55.0, "thm_vfov": 35.0,
                         "dx_px": 0.0, "dy_px": 0.0, "rot_deg": 0.0},
           "pairs": pairs}, open(a.out, "w"), indent=2)
print(f"{len(pairs)} pairs -> {a.out}; fill in the label CSVs, then: python3 evaluate_fusion.py --dataset {a.out}")
