# Task 13 — Does RGB + thermal beat either sensor alone?

Classifies every thermal pixel's patch of ground as **normal, dry/warm, burned or actively
burning** from the RGB camera and the MLX90640 together, and compares that with RGB-only and
thermal-only classifiers on the same held-out areas.

Library: `sat_payload/imaging/fusion_lib.py` (runs onboard in `CAPTURE_FUSION`).
This folder: paired-scene simulator, evaluation, dataset builder, results.

## Method

1. **Synchronise.** `CAPTURE_FUSION` reads the thermal frame and the RGB frame back to back
   and saves both under one timestamp (`FUSION_…_rgb.jpg`, `FUSION_…_thermal.npy`). At
   5 m/s a 0.2 s gap is 1 m, under one thermal pixel.
2. **Align.** The two fields of view differ (RGB ≈ 84°×66°, MLX90640 55°×35°), so the thermal
   frame covers only the centre of the RGB image. Each thermal pixel maps to an RGB box by
   tangent-plane geometry, plus a calibrated offset/rotation (`alignment` in the config;
   calibrate once by imaging a warm object at altitude). The old visualiser placed the two
   images side by side without any mapping.
3. **Features per cell.** RGB: mean colour, brightness, saturation, excess green, redness,
   dark-pixel fraction, flame-colour fraction (ratio-based, robust to lighting), texture.
   Thermal: T, ΔT and z from the Task 12 background model, strongest ΔT among neighbours.
4. **Classify.** Feature-level fusion with multinomial logistic regression (14 inputs →
   4 classes, class-balanced, weights in `fusion_model.json`, microseconds per capture), and
   an explainable rule-based decision fusion:
   *brown AND warm → dry/warm (cool stubble stays normal); dark AND neutral-grey → burned
   (water and shadow are blue-ish); local thermal peak AND (≥ 15 K OR flame-coloured and
   ≥ 5 K) → burning.*
5. **Evaluate** RGB-only, thermal-only and both fusions on the same areas, **split by area**
   (whole fields held out). Adjacent frames of one field are near-duplicates and would inflate
   a random split.

## Results — `results/fusion_eval.md` (synthetic, 4 held-out areas, 36 864 cells)

| Method | Macro F1 | F1 dry/warm | F1 burned | F1 burning |
|---|---|---|---|---|
| RGB only | 0.497 | 0.434 | 0.604 | 0.027 |
| Thermal only | 0.716 | 0.731 | 0.162 | 1.000 |
| **RGB + thermal, feature fusion** | **0.852** | 0.675 | **0.749** | 1.000 |
| **RGB + thermal, rule fusion** | **0.832** | 0.699 | 0.641 | 1.000 |

Both fusions beat both single sensors (the brief's success criterion: "fusion outperforms at
least one individual sensor baseline"). The reasons are visible in the confusion matrices:

* **RGB** cannot tell cool harvested stubble from dry, warm vegetation (same colour), and
  cannot see fire through smoke at this resolution.
* **Thermal** cannot tell a recent burn from dry warm vegetation (similar ΔT), nor an old,
  cooled burn from the field around it (no ΔT): burned F1 0.16.
* **Fusion** takes ash-vs-vegetation from colour and warm-vs-cool from temperature. The two
  sensors' errors are largely independent.

**Caveat for the viva:** the simulator was written with these physical ambiguities, so a
fusion gain is expected on it. It validates the pipeline (alignment, features, training,
area-split evaluation), not the size of the gain. The real answer comes from labelled
flight pairs:

```bash
python3 make_dataset.py flights/ --area-by-folder --out pairs.json   # index pairs + label templates
#   ... fill labels/<stem>.csv (24 x 32 class ids) ...
python3 evaluate_fusion.py --dataset pairs.json                     # RGB vs thermal vs fusion on real data
cp results/fusion_model.json ../sat_payload/config/                 # deploy the retrained model
```

Rule thresholds were corrected from physics and checked on the *training* areas. To be
exact: the first version of the rules had also been run once on the test areas (macro-F1
0.44) before those corrections — the reported 0.832 is the corrected rules' first and only
score after the fix, and the learned models never saw the test areas.
