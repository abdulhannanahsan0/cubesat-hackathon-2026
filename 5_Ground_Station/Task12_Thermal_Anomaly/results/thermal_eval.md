# Task 12 — thermal anomaly detection: evaluation

300 labelled synthetic MLX90640 frames (sim_rice_field.py), altitude 40 m → pixel footprint 1.30 × 1.05 m. GT regions: 241 warm/dry, 217 burning. Every frame also contains sun-heated bunds/roads (+2–4 K) as confusers.

| Metric | New detector | Previous payload method |
|---|---|---|
| Frame precision | 1.0 | 1.0 |
| Frame recall | 0.977 | 0.627 |
| False-alarm rate on anomaly-free frames | 0.0 | 0.0 |
| Region recall — warm/dry | 0.954 | 0.062 |
| Region recall — burning/hotspot | 1.0 | 0.834 |
| Class accuracy of matched — warm/dry | 0.878 | 0.0 |
| Class accuracy of matched — burning | 1.0 | 1.0 |
| False-alarm regions per frame | 0.033 | 0.0 |
| …of which on bunds/roads (total) | 10 | 0 |
| Median centroid error (m) | 0.02 | 0.0 |
| Latency mean / p95 (ms, this laptop) | 10.42 / 13.66 | 0.06 / 0.12 |

## Operating point: warm/dry excess threshold (current 5 K)

| warm_dt (K) | recall warm/dry | recall burning | false-alarm rate, empty frames | FA regions / frame |
|---|---|---|---|---|
| 3 | 0.996 | 1.0 | 0.35 | 0.867 |
| 4 | 0.988 | 1.0 | 0.15 | 0.293 |
| 5 | 0.954 | 1.0 | 0.0 | 0.033 |
| 6 | 0.851 | 1.0 | 0.0 | 0.017 |
| 7 | 0.759 | 1.0 | 0.0 | 0.003 |

Confusion of matched regions (rows: truth warm, burning; columns: predicted warm, burning, missed):

* new: [[202, 28, 11], [0, 217, 0]]
* previous: [[0, 15, 226], [0, 181, 36]]

![example](example_007.png) ![example](example_012.png) ![example](example_013.png)
