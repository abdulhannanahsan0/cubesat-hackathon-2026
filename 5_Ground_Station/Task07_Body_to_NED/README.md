# Task 7 — Body-to-NED attitude determination & frame transformation

Team-mate's flight code, integrated into the NUST mission console (Task 7 page).

| Part | Where |
|---|---|
| ESP32 + HW-290 sketch (unchanged from the team-mate) | `firmware/ESP32_HW290_NED/src/` — `pio run` builds it (verified); or open the `.ino` in the Arduino IDE |
| Ground analysis, Euler demo, board simulator | `tools/task7_lib.py` |
| Live link in the GS | `CubeSat_Fixed/ground_station_dashboard/t7_live.py` + Task 7 page |

The sketch runs a quaternion complementary filter at 100 Hz and prints one CSV row at 50 Hz:
predicted gravity `g_body = q* ⊗ (0,0,9.81) ⊗ q`, measured gravity (−accel), residual, Euler
angles and flags. Board commands: `c` mag calibration, `r` north/level reference, `d` ±90° Euler
demo, `i` diagnostics.

## In the ground station
Plug the board into the laptop → Task 7 page → pick its port → **Connect** → **r** (hold still,
+X north, +Z down) → move it. The page shows the body frame in NED (3D), predicted vs measured
gravity, the live residual, and the board console. **Analyse this session** runs the analysis on
everything received; a saved capture can be uploaded; **Demo flight** uses the simulated board.

```bash
python3 tools/task7_lib.py simulate results/sim_capture.txt        # board-identical capture, no hardware
python3 tools/task7_lib.py analyse  results/sim_capture.txt --out results/sim_run
```

## Results on the simulated board (`results/sim_run/`)
Quasi-static residual RMS 0.17 m/s² (p95 0.38), angle error RMS 0.9°; Euler-vs-quaternion gravity
identical (0.0) away from 90°; at 89.9° the Euler rate gain is 573 and at 90° it is undefined while
the quaternion gravity stays finite. **These are simulated numbers — record a real capture.**

## Review notes for the team-mate (code not changed)
* The quasi-static gate `|‖a‖ − ref| < 0.5 m/s²` does **not** reject horizontal acceleration: a
  2 m/s² push only raises ‖a‖ from 9.81 to 10.01. In the simulated forward flight the filter's
  pitch was pulled ~10° and those samples were still flagged quasi-static. Gate on gyro rate and a
  short window of ‖a‖ variance, or validate only on segments you know are hover / constant speed.
* The residual compares the filter with the same accelerometer it is corrected by (K_ACCEL = 2),
  so it under-states attitude error. Quote it together with the angle error and the hover segments.
* The brief asks for the BNO055 quaternion; this uses its own filter on an MPU6050 (HW-290).
  Say so in the report, or log the BNO055 too (the OBC's 100 Hz ADCS logger records q + gravity).
