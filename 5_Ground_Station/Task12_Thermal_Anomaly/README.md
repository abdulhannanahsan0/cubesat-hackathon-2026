# Task 12 — MLX90640 thermal anomaly detection in rice fields

Detects abnormal hot regions in 32×24 MLX90640 frames taken at 40–50 m and decides whether
each is consistent with a **burn / active hotspot** or a **warm / dry** patch. Every step is
explainable, as the brief recommends (local thresholds + connected components, no black box).

Code: `sat_payload/imaging/thermal_anomaly.py` (runs onboard in the payload's thermal capture
and monitor paths). This folder holds the scene simulator, the evaluation and the results.

## Algorithm

| Step | What | Why |
|---|---|---|
| Clean | repair dead / non-finite pixels from neighbours; optional N-frame average | MLX90640 has occasional bad pixels; averaging cuts the ~0.25 K noise |
| Local background | sigma-clipped median in a 9×9 window, capped at field median + 3 K | a sun-warmed bund is judged against its surroundings; neither hot spots nor cold flooded paddies bias it; a large burned patch cannot become its own background |
| Anomaly map | ΔT = T − background, z = ΔT / (1.4826·MAD) | ΔT is physical (K above surroundings), z rejects noise |
| Regions | ΔT ≥ 5 K and z ≥ 3, 8-connected components; single pixels need ΔT ≥ 12 K | coarse sensor: real targets span several pixels; tiny hot fires still pass |
| Linear features | thin elongated regions, grown by hysteresis through mildly warm pixels, are rejected unless ≥ 15 K | sun-heated bunds, roads, field edges are the main false-alarm source |
| Classify | burning/hotspot if T ≥ 65 °C or ΔT ≥ 15 K, else warm/dry | a sub-pixel flame is averaged with cool ground in the same pixel, so excess matters more than absolute T |
| Report | class, centroid (px and m from nadir), area px and m², T max, background, ΔT peak/mean, z, score = 1 − e^(−ΔT/10), latency | the brief's required outputs |

Pixel footprint (55° × 35° FOV): 1.30 × 1.05 m at 40 m, 1.62 × 1.32 m at 50 m (`altitude_m` in the config).

## Evaluation (`results/thermal_eval.md`)

`sim_rice_field.py` generates labelled frames with the hard cases a real field has: daytime
gradient and texture, cooler flooded paddies, **sun-heated bunds/roads (+2–4 K) as
confusers**, warm/dry patches (+5–12 K), and sub-pixel active fires (radiance mixing of a
500–800 °C flame covering 2–30 % of a pixel, PSF spill, 300 °C sensor limit), plus noise
and dead pixels. 300 frames, 241 warm/dry and 217 burning regions.

| Metric | This detector | Previous payload method (45 °C / mean+2σ) |
|---|---|---|
| False-alarm rate on anomaly-free frames | **0.0** | 0.0 |
| Region recall — burning/hotspot | **1.0** | 0.83 |
| Region recall — warm/dry | **0.95** | 0.06 |
| Frame precision / recall | 1.0 / 0.98 | 1.0 / 0.63 |
| False-alarm regions per frame | 0.03 | 0.0 |
| Median location error | 0.02 m | — |
| Latency per frame (laptop) | ~10 ms | — |

The operating point (ΔT ≥ 5 K) was chosen from the sweep in the report: 4 K catches 99 % of
warm patches but raises false alarms on 15 % of empty frames; 5 K is the knee (no false
alarms on empty frames, 95 % warm recall). **Re-check the sweep on real frames**:

```bash
python3 evaluate_thermal.py                          # synthetic, labelled
python3 evaluate_thermal.py --npy-dir <THM_RAW .npy frames from the Pi> --altitude 45   # real frames -> maps + table
```

Limits to state at the viva: synthetic labels define the test; real fields add emissivity
differences (water vs soil vs vegetation) and reflections of the sun, so false-alarm
behaviour must be confirmed on flight data. The MLX90640 is a coarse sensor; fires far
smaller than a pixel are detectable only while hot enough to raise the pixel's
brightness temperature well above its surroundings.
