# WSW 2026 RESOLVE Hackathon — final submission tree

Everything final lives in this folder. The original `CubeSat_Fixed`, `sat_payload`
and `drone-detect-submission` folders are untouched; the copies here carry all changes.

**Radio architecture (changed from the original design):** all TM/TC now runs over
**ESP-NOW** between the two Heltec V3 boards (the SX1262 LoRa driver is removed); images,
video and the live ADCS side-channel go over **Wi-Fi** from the Raspberry Pi 5.

## Task status

| # | Challenge | Level | Owner | Status | Where |
|---|---|---|---|---|---|
| 1 | SDR signal detection | Int | — | not attempted (by decision) | — |
| 2 | Modulation classification | Adv | — | not attempted (by decision) | — |
| 3 | Payload chain | Int | this build | done — verified in simulation | `Task03_Payload_Chain/` + firmware/payload/GDS changes |
| 4 | CLTU generator | Int | team-mate | team-mate's C++ tool + console integrated; **randomizer fixed (was the TM sequence)**; 29/29 tests, 3/3 vectors, byte-identical to the Task 6 encoder | `Task04_CLTU_Generator/` |
| 5 | HK telemetry scheduling | Adv | this build | done — verified in host simulation, integrated in OBC | `Task05_HK_Telemetry/` |
| 6 | CORTEX ground station | Adv | this build | done — 28/28 tests vs a mock server; full mission-control GUI (3D attitude, ground track, plots, Yamcs-style alarms, verified commanding, packet viewer) against a simulated spacecraft; protocol is a placeholder until the CORTEX ICD arrives | `Task06_CORTEX_Ground_Station/` |
| 7 | Body-to-NED frames | Int | team-mate | team-mate's ESP32 + HW-290 sketch integrated: builds, live link + analysis in the GS; validated on a simulated board, needs a real capture | `Task07_Body_to_NED/` |
| 8 | Gyro drift characterisation | Int | this build | analysis done, validated on synthetic flight; needs a flight log | `Task08_09_10_ADCS/` |
| 9 | Own fusion vs BNO055 | Adv | this build | as Task 8 | `Task08_09_10_ADCS/` |
| 10 | Rate KF without gyro | Adv | this build | as Task 8 | `Task08_09_10_ADCS/` |
| 11 | Object detection on Pi 5 | Int | this build (updates) | fixed + integrated; **Pi 5 FPS still to be measured** | `drone-detect-submission/` |
| 12 | Thermal anomaly detection | Int | this build | done — evaluated on labelled synthetic frames, integrated onboard | `Task12_Thermal_Anomaly/` |
| 13 | RGB + thermal fusion | Adv | this build | done — fusion beats both sensors on held-out synthetic areas, integrated onboard | `Task13_RGB_Thermal_Fusion/` |

Rule from the brief: at most 3 intermediate + at least 2 advanced. Advanced delivered here:
5, 6, 9, 10, 13.

## Verified vs not yet verified

| Verified here | Not yet verified (needs the hardware / data) |
|---|---|
| Heltec satellite + ground firmware compile (PlatformIO, Arduino-ESP32) | ESP-NOW range / reliability on the real boards |
| OBC firmware compiles (ESP-IDF via PlatformIO) incl. payload chain, HK service, ADCS logger | OBC running on the board (the project's sdkconfig is IDF 6.2; built here with IDF 5.x) |
| Task 3 full chain with the real Pi daemon + real GDS and a simulated OBC | Real camera, Wi-Fi throughput, timing on the tabletop |
| Task 5 flight scheduler code on the host, all TCs incl. 10 invalid ones | HK task on the OBC with real sensors |
| Task 6 28/28 against a mock CORTEX | The organisers' CORTEX server + ICD |
| Tasks 8–10 recover the injected gyro bias / trade-offs on a synthetic flight | Results on a real BNO055 flight log |
| Task 11 fixed pipeline runs, metric code unit-checked | Pi 5 FPS, mAP on the team's 40–50 m images |
| Tasks 12–13 on labelled synthetic scenes | Real MLX90640 / RGB flight data |

## Bugs found in the existing code and fixed

* `sat_payload/comms/uart_interface.py` — frames were dispatched while the UART lock was held
  and every reply takes the same lock: **the payload deadlocked on its first command**.
* `sat_payload/core/command_manager.py` — duplicate filter keyed on sequence number only; the
  OBC restarts it at boot, so after an OBC reset commands were silently dropped.
* `optical_controller.py` — a camera that opens but never delivers frames cost ~60 s per capture.
* `drone-detect-submission/infer_onnx.py` — Windows-only paths, stretch instead of letterbox
  pre-processing, `imshow` with headless OpenCV, Pi FPS estimated rather than measured.
* `thermal_analytics.py` — one global threshold and all hot pixels merged into a single
  "hotspot"; replaced by the Task 12 detector (old alert-packet fields kept).
* `fusion_visualizer.py` — side-by-side images with no alignment or classification and no raw
  pair saved; replaced by the Task 13 pipeline.

Noted but not changed (outside these tasks): `main_payload_service._cmd_start_comint` uses
`self.doa`, which is never created; wiring comments for the Pi UART disagree between
`CubeSat_Fixed/README.md` (pins 27/28) and `rpi5_link_task.c` (pins 8/10).

## Two-laptop Wi-Fi bench (no Heltecs/Pi)
See **TWO_LAPTOP_BENCH.md**: ESP32 OBC on its own Wi-Fi network, one laptop as GS, one as the payload computer;
telecommands go up as CCSDS CLTUs decoded on the OBC. Test configuration only.

## Running the demos

```bash
python3 CubeSat_Fixed/ground_station_dashboard/tools/gs_feed_sim.py   # mission console with simulated spacecraft -> http://localhost:8000
python3 CubeSat_Fixed/ground_station_dashboard/server.py /dev/ttyUSB0  # same console on the real ground Heltec
python3 Task03_Payload_Chain/sim/chain_sim.py                 # then http://localhost:8000/payload_chain.html
Task05_HK_Telemetry/run_demo.sh
python3 Task06_CORTEX_Ground_Station/mock_server/cortex_mock.py --speedup 15 & python3 Task06_CORTEX_Ground_Station/cortex_gs.py --connect
Task08_09_10_ADCS/run_all.sh [flight_log.csv]
python3 Task12_Thermal_Anomaly/evaluate_thermal.py
python3 Task13_RGB_Thermal_Fusion/evaluate_fusion.py
```
Python deps for the payload/analysis: `numpy opencv-python-headless pyserial matplotlib onnxruntime`.
Each task folder has its own README with method, results and the viva caveats.
