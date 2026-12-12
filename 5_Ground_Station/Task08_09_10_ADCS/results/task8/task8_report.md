# Task 8 — dead-reckoning drift vs BNO055 fusion

Log `logs/sim_flight.csv` · 20000 samples · 200.0 s · 100.0 Hz · final BNO055 calibration sys/gyr/acc/mag = 3/3/3/3

> SYNTHETIC data — validates the method, replace with a flight log.

Hover-and-hold segment used for the drift fit: **60.1 – 149.9 s** (90 s, true attitude constant).

| Axis | Drift rate (flowchart: per-axis integration) | Mean gyro during hold (= bias) | Error at end of log |
|---|---|---|---|
| roll | **+22.95 °/min** | +0.383 °/s (= +23.0 °/min) | +28.8° |
| pitch | **-18.08 °/min** | -0.303 °/s (= -18.2 °/min) | -55.4° |
| yaw | **+31.05 °/min** | +0.520 °/s (= +31.2 °/min) | +64.6° |

Quaternion (correct-kinematics) integration of the same gyro data: the **total** attitude error angle grows at **42.5 °/min** during the hold and reaches 136° by the end of the log. Per-axis Euler slopes are not meaningful for this integration once the attitude has drifted, because a body-axis bias then leaks between Euler axes; the error angle is the axis-independent measure.

After 10 min of uncorrected integration the attitude would be ~425° wrong, while the fused output stays bounded.

Why: a constant gyro bias b integrates into an angle error b·t that grows without limit; noise adds a random walk on top. The BNO055 fusion uses gravity (accelerometer) and the magnetic field to re-observe attitude and to estimate the bias, so its error stays bounded.

![drift](task8_drift.png)

Check against the simulation truth: true bias roll +0.40 °/s (+24.0 °/min), pitch -0.25 °/s (-15.0 °/min), yaw +0.60 °/s (+36.0 °/min)
