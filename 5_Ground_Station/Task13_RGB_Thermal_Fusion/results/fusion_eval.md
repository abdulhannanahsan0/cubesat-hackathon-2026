# Task 13 — RGB + thermal fusion vs single sensors

SYNTHETIC paired captures (sim_paired.py): 12 areas × 12 captures; trained on 8 areas, tested on 4 held-out areas (48 captures, 36864 thermal-pixel cells: normal 35291, dry/warm 803, burned 725, burning 45).

Unit = one thermal pixel (~1.3 × 1.0 m at 40 m) and the RGB patch that sees it. Split by area.

| Method | Accuracy | Macro F1 | F1 normal | F1 dry/warm | F1 burned | F1 burning |
|---|---|---|---|---|---|---|
| RGB only | 0.859 | **0.497** | 0.924 | 0.434 | 0.604 | 0.027 |
| Thermal only | 0.935 | **0.716** | 0.972 | 0.731 | 0.162 | 1.000 |
| RGB + thermal (feature fusion) | 0.969 | **0.852** | 0.984 | 0.675 | 0.749 | 1.000 |
| Rule-based decision fusion | 0.979 | **0.832** | 0.989 | 0.699 | 0.641 | 1.000 |

Fusion macro-F1 0.852 vs best single sensor 0.716 (+0.136).

Where each single sensor fails (confusion matrices below, rows = truth):

* **RGB only** cannot tell cool harvested stubble (normal) from dry, warm vegetation — same colour — and confuses dark water/shadow with ash.
* **Thermal only** cannot tell a recent burn from dry warm vegetation (similar ΔT), nor an old, cooled burn from normal field (no ΔT).
* **Fusion** uses colour to separate ash from vegetation and temperature excess to separate warm from cool — the two errors are independent, so combining removes most of both.

![confusion](fusion_confusion.png)

![example](fusion_example.png)

Feature extraction + classification cost: see `ms_per_capture` in fusion_eval.json (classification only); feature extraction is ~768 RGB patch statistics per capture. Total evaluation run 76 s.
