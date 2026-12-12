# Task 9 — home-built fusion vs BNO055

Log `logs/sim_flight.csv` · 20000 samples · 200.0 s · 100.0 Hz · final BNO055 calibration sys/gyr/acc/mag = 3/3/3/3

> SYNTHETIC data — validates the method, replace with a flight log.

Static samples: 62 % (segments 0–15 s, 60–150 s, 180–200 s). R measured on 0–15 s: roll 0.08 deg², pitch 0.09 deg², yaw 1.27 deg². Complementary α = 0.98.

## RMS error against the BNO055 fused attitude (deg)

| Axis | Accel/mag only, static | Complementary, static | Kalman, static | Accel/mag only, dynamic | Complementary, dynamic | Kalman, dynamic |
|---|---|---|---|---|---|---|
| roll | 0.34 | 0.25 | **0.18** | 1.48 | 0.32 | **0.29** |
| pitch | 0.34 | 0.23 | **0.18** | 1.47 | 0.28 | **0.29** |
| yaw | 1.13 | 0.33 | **0.20** | 1.88 | 0.37 | **0.26** |

## Kalman gyro-bias state vs the Task 8 drift rate

Bias = mean of the bias state over the hover-and-hold segment (60–150 s).

| Axis | Kalman bias estimate | Task 8 drift rate | Difference |
|---|---|---|---|
| roll | +0.389 °/s = **+23.3 °/min** | +22.9 °/min | +0.4 °/min |
| pitch | -0.311 °/s = **-18.7 °/min** | -18.1 °/min | -0.6 °/min |
| yaw | +0.518 °/s = **+31.1 °/min** | +31.0 °/min | +0.0 °/min |

## Complementary-filter α sweep (RMS over all axes, deg)

| α | time constant | static | dynamic |
|---|---|---|---|
| 0.9 | 0.09 s | 0.24 | 0.40 |
| 0.95 | 0.19 s | 0.22 | 0.32 |
| 0.98 | 0.49 s | 0.27 | 0.33 |
| 0.99 | 0.99 s | 0.44 | 0.46 |
| 0.995 | 1.99 s | 0.81 | 0.81 |

Interpretation: the accelerometer/magnetometer angles are unbiased but noisy (and wrong whenever the platform accelerates); the gyro is smooth but biased. Both filters take the low-frequency content from accel/mag and the high-frequency content from the gyro. The complementary filter does it with a fixed crossover (α); the Kalman filter chooses the gain from Q and the measured R and additionally estimates the gyro bias, which removes the residual lag-error that a biased gyro leaves in the complementary filter.

![fusion](task9_fusion.png)
