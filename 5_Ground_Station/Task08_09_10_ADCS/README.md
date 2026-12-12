# Tasks 8, 9, 10 — ADCS experiments with the BNO055

| Task | Question | Script |
|---|---|---|
| 8 (Int.) | How fast does raw gyro dead reckoning drift compared with the BNO055 fusion? | `task8_drift.py` |
| 9 (Adv.) | Can our own complementary and 2-state Kalman filters match the BNO055? Does the Kalman bias state equal the Task 8 drift? | `task9_fusion.py` |
| 10 (Adv.) | Can angular rate be estimated from accel/mag angles alone (Kalman, no gyro)? What does Q trade? | `task10_rate_kf.py` |

All three run on the same log, recorded by the OBC's new high-rate logger.

## 1. Recording a flight log

The OBC firmware now has a 1–200 Hz BNO055 logger (`OBC_Firmware/main/tasks/adcs_logger.c`).
Every sample is one 46-byte burst of the BNO055 data block, so the raw accel/gyro/mag and the
chip's own fusion (quaternion, Euler, gravity vector) come from the same cycle.

```
TC ADCS_LOG 100 300 1     # 100 Hz, 300 s, to SD card  -> /sdcard/ADCSnnn.CSV
TC ADCS_LOG 50 120 3      # 50 Hz to SD + USB console (bench)
TC ADCS_LOG 0 0 0         # stop early
python3 tools/adcs_capture.py /dev/ttyUSB0 logs/bench.csv   # record the console stream
```

The ground sees `ADCS log started / stopped` events (with the file number and sample count).

**Flight profile** (rigidly mounted payload, known axes):
1. 10–15 s hover, level — the first static segment calibrates R and the gyro bias reference.
2. Slow rotations in place (roll, pitch, yaw, ±20°).
3. **≥ 60 s hover-and-hold** — the drift fit for Task 8 and the bias comparison in Task 9.
4. Fast rotations in place (no translation — horizontal acceleration corrupts accel angles).
5. 10–20 s hold.

Wait for BNO055 calibration 3/3/3/3 before take-off (the logger records it).
The same log carries the quaternion and gravity vector the Task 7 team needs.

## 2. Analysis

```bash
./run_all.sh logs/ADCS000.CSV     # all three tasks on a real log
./run_all.sh                      # synthetic validation run (known truth)
```

Static (hover / constant velocity) segments are detected automatically (|ω| < 2 °/s and
|a| ≈ g for ≥ 3 s); override with `--hold a:b` in Task 8. The reference attitude is the
BNO055 *quaternion*, converted with the same ZYX convention the estimators use.

* **Task 8** integrates the gyro exactly as in the flowchart (θ[k] = θ[k−1] + ω·dt, no
  correction) and also with quaternion kinematics, starting from the fused attitude. The
  slope of (dead reckoning − fused) during the hold is the drift rate in °/min.
* **Task 9** runs a complementary filter (α sweep 0.90–0.995) and a 2-state [angle, bias]
  Kalman filter per axis. Measurements are accel roll/pitch and tilt-compensated magnetic
  yaw. R is measured from the first static segment, so the only tuning is Q. RMS is
  reported separately for static and dynamic samples. The Kalman bias state over the hold
  is compared with the Task 8 drift rate.
* **Task 10** runs a constant-velocity [angle, rate] Kalman filter on the accel/mag angles
  with the gyro withheld, sweeps Q over six decades, and reports RMS error, noise (settled
  static samples) and lag (cross-correlation against the bias-corrected gyro) for each Q,
  against a backward-difference baseline.

## 3. Validation on synthetic data (`results/`, known truth)

`tools/sim_flight.py` generates a 200 s, 100 Hz log in the logger's format, following the
flight profile above. The truth is known: gyro bias +0.40 / −0.25 / +0.60 °/s plus a slow
bias random walk; gyro noise 0.1 °/s; accelerometer sway during manoeuvres; magnetometer noise.

| Result | Value | Check |
|---|---|---|
| Task 8 drift, roll / pitch / yaw | +22.9 / −18.1 / +31.0 °/min | = mean gyro during hold (+23.0 / −18.2 / +31.2) |
| Task 8 total error-angle growth | 42.5 °/min | = ‖bias‖ 0.712 °/s = 42.7 °/min |
| Task 9 Kalman RMS vs BNO055, static | 0.18 / 0.18 / 0.20° | accel/mag alone: 0.34 / 0.34 / 1.13° |
| Task 9 Kalman RMS, dynamic | 0.29 / 0.29 / 0.26° | accel/mag alone: 1.5 / 1.5 / 1.9° |
| Task 9 Kalman bias vs Task 8 drift | +23.3 / −18.7 / +31.1 vs +22.9 / −18.1 / +31.0 °/min | within 0.6 °/min |
| Task 10 roll, Q = 0.1 → 10⁵ | lag 440 → 20 ms, noise 0.10 → 17.6 °/s | backward diff: 41 °/s noise |

The analysis recovers the injected bias and reproduces the expected lag/noise trade-off.
**The numbers that go in the final report must come from a real flight log**: run
`./run_all.sh` on it and the `results/` reports regenerate.

## Notes for the viva

* In NDOF fusion mode the BNO055's gyro registers already carry the chip's calibration
  offsets. That stream is "the raw gyro the fusion consumes", but it is not
  factory-uncompensated silicon output.
* Euler angles are used for display and RMS. The estimators avoid the ±90° pitch
  singularity by clamping the kinematics at 85° (the flights stay far from it); Task 7
  covers why flight software uses quaternions internally.
* If a real log shows a sign or offset difference between the estimators and the BNO055
  reference, it comes from axis mapping (AXIS_MAP/SIGN registers, logged at OBC boot). Fix
  the mapping at source rather than in the analysis.

## Live in the ground station (added 8 Oct)
The GS runs Tasks 8, 9 and 10 sample by sample on incoming data
(`CubeSat_Fixed/ground_station_dashboard/adcs_live.py`, same filters and defaults as the scripts):
attitude dials (reference / own Kalman / gyro dead reckoning / accel-mag), Task 8 drift gauges,
live Task 9 RMS table, Task 10 rate-vs-gyro with a Q selector, and a live data table.
Sources: CubeSat telemetry (press **10 Hz live mode** = SET_TM_RATE 0x200/0x210 → 100 ms), or a
USB board printing the logger CSV — the OBC console (ADCS_LOG flag 2) or
`firmware/ESP32_HW290_ADCS_LOG` (ESP32 + HW-290; reference attitude from an onboard Mahony filter
because the HW-290 has no BNO055 — say so when quoting results).

Task 8 drift is reported per body axis, fitted within each hover-and-hold relative to the error at
the start of that hold (`q_rel = q_e(t0)* ⊗ q_e(t) = exp(bias·t)`), so it equals the gyro bias
whatever the heading. Euler-angle error slopes mix axes after a yaw turn. `task8_drift.py` now
reports this as `body_drift_deg_per_min` beside the flowchart per-axis value. Simulated check:
injected bias 24 / −15 / 36 °/min → live 24.0 / −14.9 / 36.0 over three holds.
