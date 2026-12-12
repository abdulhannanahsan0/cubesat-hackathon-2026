# Task 10 — rate from accel/mag via Kalman filter vs gyro

Log `logs/sim_flight.csv` · 20000 samples · 200.0 s · 100.0 Hz · final BNO055 calibration sys/gyr/acc/mag = 3/3/3/3

> SYNTHETIC data — validates the method, replace with a flight log.

Gyro excluded from the filter; used only as reference (bias [ 0.407 -0.241  0.572] °/s removed, mapped to Euler rates). R from 0–15 s: roll 0.08 deg², pitch 0.09 deg², yaw 1.27 deg². Lag measured on the rotation segment 15–60 s.

## roll

| Q (deg²/s³) | RMS error, whole log (°/s) | RMS error, rotations 15–60 s (°/s) | noise, settled static (°/s) | lag (ms) |
|---|---|---|---|---|
| 0.1 | 15.84 | 3.04 | 0.100 | 440 |
| 1 | 9.19 | 2.08 | 0.240 | 240 |
| 10 | 5.39 | 3.03 | 0.591 | 120 |
| 100 | 5.20 | 7.01 | 1.414 | 70 ← lowest RMS |
| 1000 | 10.52 | 16.45 | 3.305 | 70 |
| 10000 | 24.42 | 38.32 | 7.704 | 20 |
| 100000 | 56.28 | 88.17 | 17.598 | 20 |
| *backward difference* | 132.33 | 207.07 | 41.13 | 10 |

## pitch

| Q (deg²/s³) | RMS error, whole log (°/s) | RMS error, rotations 15–60 s (°/s) | noise, settled static (°/s) | lag (ms) |
|---|---|---|---|---|
| 0.1 | 6.29 | 1.54 | 0.107 | 400 |
| 1 | 3.69 | 1.41 | 0.254 | 230 |
| 10 | 2.69 | 2.79 | 0.602 | 120 ← lowest RMS |
| 100 | 4.47 | 6.76 | 1.417 | 120 |
| 1000 | 10.28 | 16.04 | 3.295 | 80 |
| 10000 | 24.08 | 37.70 | 7.687 | 80 |
| 100000 | 55.25 | 86.77 | 17.643 | 80 |
| *backward difference* | 131.03 | 205.87 | 41.63 | 250 |

## yaw

| Q (deg²/s³) | RMS error, whole log (°/s) | RMS error, rotations 15–60 s (°/s) | noise, settled static (°/s) | lag (ms) |
|---|---|---|---|---|
| 0.1 | 16.38 | 4.79 | 0.145 | 650 |
| 1 | 10.06 | 3.43 | 0.336 | 420 |
| 10 | 6.14 | 2.47 | 0.794 | 250 |
| 100 | 4.29 | 3.39 | 1.894 | 150 ← lowest RMS |
| 1000 | 6.21 | 7.58 | 4.515 | 80 |
| 10000 | 13.95 | 17.83 | 10.594 | 40 |
| 100000 | 32.66 | 41.76 | 24.907 | 10 |
| *backward difference* | 205.22 | 263.02 | 157.10 | 80 |

## Conclusion

Low Q trusts the constant-velocity model: the rate is smooth (low noise) but follows real rotations late and with reduced amplitude (large lag). High Q trusts the measurements: lag falls toward zero but the angle noise, differentiated, appears directly in the rate. No Q gives both; the backward difference is the extreme of that trade (no lag, enormous noise). A rate gyro measures ω directly, with neither lag nor differentiated noise — which is why spacecraft carry one instead of differentiating attitude sensors.

Note: the backward-difference lag from cross-correlation is not meaningful — its output is dominated by white noise, so the correlation peak is ill-defined. Its true lag is half a sample (5 ms).

![trade-off](task10_tradeoff.png)

![time series](task10_timeseries.png)
