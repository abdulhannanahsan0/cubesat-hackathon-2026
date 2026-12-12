# cubesat-hackathon-2026

[![Tests](https://github.com/abdulhannanahsan0/cubesat-hackathon-2026/actions/workflows/tests.yml/badge.svg)](https://github.com/abdulhannanahsan0/cubesat-hackathon-2026/actions/workflows/tests.yml)
[![Firmware](https://github.com/abdulhannanahsan0/cubesat-hackathon-2026/actions/workflows/firmware.yml/badge.svg)](https://github.com/abdulhannanahsan0/cubesat-hackathon-2026/actions/workflows/firmware.yml)

Team NUST-1's entry to the Space Camp 2026 Flight Software Hackathon (WSW 2026 RESOLVE Hackathon), held for World Space Week in October 2026. We placed 3rd, and SUPARCO presented the Rs 25,000 prize on 19 October 2026.

The hackathon set a list of CubeSat challenges. We worked them on the 3U CubeSat our intern team had built from scratch at RESOLVE over the summer. That base system is in [cubesat-flatsat](https://github.com/abdulhannanahsan0/cubesat-flatsat). This repo holds only what we built and changed for the hackathon.

<img src="docs/img/prize-2026-10-19.jpg" alt="Team NUST-1 with the prize cheque, 19 October 2026" width="480">

## Challenges we did

| # | Challenge | Level | Result |
|---|---|---|---|
| 3 | Payload chain (OBC → Pi 5 → ground) | Int | Works end to end in simulation, with the real Pi service and ground software |
| 4 | CCSDS CLTU generator (team-mate) | Int | 29/29 unit tests, 3/3 reference vectors, byte-identical to the Task 6 encoder |
| 5 | Housekeeping telemetry scheduling | Adv | PUS service 3 scheduler on the OBC, tested in host simulation with every telecommand, including 10 invalid ones |
| 6 | CORTEX ground station | Adv | Four TCP clients (control, monitoring, telecommand, telemetry); 28/28 end-to-end checks against a mock server |
| 7 | Body-to-NED frames (team-mate) | Int | Wired into the ground station; still needs a real capture |
| 8 | Gyro drift characterisation | Int | Recovers the injected bias on a synthetic flight |
| 9 | Own sensor fusion vs BNO055 | Adv | Complementary and Kalman filters compared with the BNO055 on synthetic data |
| 10 | Rate Kalman filter without a gyro | Adv | Accuracy and latency trade-off study |
| 11 | Object detection on the Pi 5 | Int | YOLOv8n on VisDrone, exported to ONNX: val mAP50 0.881, test 0.839. Pi 5 frame rate not measured yet |
| 12 | Thermal anomaly detection | Int | Evaluated on labelled synthetic MLX90640 frames, running on the Pi |
| 13 | RGB + thermal fusion | Adv | On four held-out synthetic areas, macro-F1 0.85, against 0.72 for thermal alone and 0.50 for RGB alone |

The brief allowed at most three intermediate challenges and asked for at least two advanced ones. Our advanced set was 5, 6, 9, 10 and 13. The reports are in [`docs/reports/`](docs/reports), and the slides are [`docs/Team_NUST_Presentation.pdf`](docs/Team_NUST_Presentation.pdf).

## What we changed in the CubeSat

- **Radio link.** All telemetry and telecommands moved from LoRa to ESP-NOW between the two Heltec V3 boards. Images, video and a live attitude stream now come from the Pi 5 over Wi-Fi.
- **Housekeeping.** `1_OBC_ESP32/main/hk/` adds a PUS service 3 scheduler. Parameters are grouped into structure IDs, and the rate of each group can be changed by telecommand.
- **Uplink.** On the two-laptop bench, telecommands arrive as full CLTUs (TC frame, TC randomiser, BCH(63,56) codeblocks), and `1_OBC_ESP32/main/cltu_rx.c` decodes them on the OBC.
- **ADCS logging.** `adcs_logger` records attitude at 100 Hz for the Task 8–10 analysis.
- **Mission control.** The ground station got a WebGL front end with a 3D attitude view, ground track, plots, Yamcs-style limit alarms and a packet viewer.

<img src="docs/img/mission-control.jpg" alt="Mission control: 3D attitude, ground track, power and body-rate plots, alarms" width="100%">

## Bugs found while integrating

- The CLTU generator used the TM randomiser instead of the TC one. Its self-test still passed, because the expected values had been generated with the same wrong sequence.
- The Pi payload service deadlocked on its first UART command: dispatch held a lock that every reply needed.
- Its duplicate filter keyed on sequence number alone. The OBC restarts the count at boot, so commands were dropped silently after an OBC reset.
- A camera that opened but never delivered frames cost about 60 s per capture.

## Try it without hardware

```bash
python3 5_Ground_Station/ground_station_dashboard/tools/gs_feed_sim.py   # then open http://localhost:8000
```

A simulated spacecraft feeds mission control. [`docs/TWO_LAPTOP_BENCH.md`](docs/TWO_LAPTOP_BENCH.md) sets up a two-laptop Wi-Fi bench with no radios or Pi.

Firmware, with PlatformIO:

```bash
pio run -d 1_OBC_ESP32 -e esp32dev -t upload
pio run -d 2_Heltec_Satellite -t upload
pio run -d 3_Heltec_Ground -t upload
```

## What was and wasn't verified

CI builds all three firmware targets and runs the CLTU, CORTEX and payload protocol tests. Everything else was checked in simulation or on synthetic data. Still untested: ESP-NOW range on the real boards, camera throughput, the ADCS filters on a real BNO055 log, the analytics on real imagery, and the detector's speed on the Pi 5. We also never had the organisers' CORTEX server, only our mock of it.

## Team

Team NUST-1. Team-mates wrote the CLTU generator (Task 4) and the body-to-NED sketch (Task 7). [`docs/PROJECT_STATUS.md`](docs/PROJECT_STATUS.md) lists the owner of each task. In it, "existing code" means our own summer code from [cubesat-flatsat](https://github.com/abdulhannanahsan0/cubesat-flatsat).
