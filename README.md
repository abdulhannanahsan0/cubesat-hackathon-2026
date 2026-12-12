# 3U CubeSat Avionics and Ground Software

[![Tests](https://github.com/abdulhannanahsan0/cubesat-avionics/actions/workflows/tests.yml/badge.svg)](https://github.com/abdulhannanahsan0/cubesat-avionics/actions/workflows/tests.yml)
[![Firmware](https://github.com/abdulhannanahsan0/cubesat-avionics/actions/workflows/firmware.yml/badge.svg)](https://github.com/abdulhannanahsan0/cubesat-avionics/actions/workflows/firmware.yml)

Avionics and ground software for a 3U CubeSat teaching kit at Resolve, UET Lahore. The kit is an engineering model and FlatSat that operates on the bench and from the ground; it has not flown. This tree is Team NUST's submission to the WSW 2026 RESOLVE Hackathon (October 2026), which placed 3rd. Resolve organised the event, and I had worked at Resolve before it.

The on-board computer is an ESP32 running FreeRTOS. It speaks CCSDS Space Packets with a PUS-lite service layer, and a Raspberry Pi 5 imaging payload and a web mission-control centre are on either side of it.

<img src="docs/img/mission-control.jpg" alt="Mission-control centre: attitude, ground track, power and body-rate plots, alarms" width="100%">

The mission-control centre, here driven by the simulated spacecraft in `tools/gs_feed_sim.py`, shows 3D attitude, the ground track, key parameters, power and body rates, alarms and command history.

## System overview

<img src="docs/img/architecture.png" alt="End-to-end payload chain architecture" width="900">

| Segment | Hardware | Software |
|---|---|---|
| On-board computer | ESP32 | C on ESP-IDF and FreeRTOS: sensors, packetisation, housekeeping scheduler, SD logging, safing |
| Satellite radio | Heltec WiFi LoRa 32 V3 (ESP32-S3) | C++/Arduino: CCSDS framing, telecommand routing, GPS parsing, OLED status |
| Ground radio | Heltec V3 | C++/Arduino: TM/TC bridge to the ground-station laptop over USB |
| Payload computer | Raspberry Pi 5 | Python service: optical and thermal (MLX90640) imaging, RTL-SDR COMINT, onboard analytics, storage, Wi-Fi downlink |
| Ground station | Laptop | Python server with an HTML5/WebGL mission control, CORTEX client, CLTU generator, analysis tools |

The link today is ESP-NOW between the two Heltecs for telemetry and telecommands, with images, video and a live attitude stream sent from the Pi over Wi-Fi. The design began on LoRa (SX1262). It was moved from 868 MHz to 923 MHz to sit in the 920–925 MHz band the team's notes list as licence-exempt in Pakistan, with a two-sided handshake so the spreading factor could be changed from the ground. The team then replaced LoRa with ESP-NOW; the LoRa telecommand is still defined and is now refused.

## On-board software

`1_OBC_ESP32/` is about 7,300 lines of C on ESP-IDF, split into FreeRTOS tasks joined by queues:

| Task | Job |
|---|---|
| `i2c0_sensors_task` | BNO055 ×2 (averaged), MPU6500, QMC5883L magnetometer, BMP180 |
| `packetizer_task` | Builds CCSDS Space Packets with PUS secondary headers and CRC-16-CCITT |
| `hk_task` + `hk/hk_sched.c` | PUS service 3 housekeeping: parameters grouped into structure IDs, rates changeable by telecommand |
| `heltec_link_task` | UART link to the satellite radio; telecommand intake and service 1 verification |
| `rpi5_link_task` | Payload interface over UART: commands, heartbeats, health |
| `adcs_logger` | 100 Hz attitude logging for ADCS analysis |
| `sd_card_task` | microSD logging |
| `obc_mode.c` | Operating modes and autonomous safing |

Bring-up faults fixed on the bench:
- The BNO055 holds SCL low longer than the ESP32's default clock-stretch timeout of 10 bus cycles (100 µs on this 100 kHz bus), so every data read timed out. The timeout is now the hardware maximum, about 13 ms (`drivers/i2c_sensors.c:303`).
- A tick-rounding bug halved the BMP180 pressure readings.
- Little-endian C structs were going out on the big-endian CCSDS link.

## Space link: CCSDS and PUS-lite

The PUS layer implements five ECSS-E-ST-70-41 services and deliberately leaves out the rest (`1_OBC_ESP32/main/pus.h`): 1 request verification, 3 housekeeping, 5 event reporting, 8 function management and 17 connection test. Every telecommand travels as a service 8 packet with the command ID in the subtype field, so the existing 0x01–0x45 command IDs and the ground station's text interface stayed unchanged.

| APID | PUS service | Content |
|---|---|---|
| `0x001` | 1: request verification | Acceptance and execution reports with status codes |
| `0x005` | 5: event reporting | Mode changes, faults |
| `0x100` | 3: housekeeping | EPS: battery V/I, solar currents, OBC temperature, status bits |
| `0x200` | 3: housekeeping | Attitude: BNO055 quaternion, heading, calibration |
| `0x210` | 3: housekeeping | Raw sensor suite (IMUs, barometer, magnetometer) |
| `0x300` | 3: housekeeping | Payload health: Pi CPU/RAM/temperature, thermal stats |
| `0x400` | 3: housekeeping | GPS position, speed, fix |
| `0x500` | 3: housekeeping | Radio link: RSSI, SNR, packet counters |

Telecommands get staged service 1 acknowledgements; the list is in [`docs/SYSTEM_README.md`](docs/SYSTEM_README.md). On the two-laptop bench they arrive as full CCSDS CLTUs (TC transfer frame, TC randomiser, BCH(63,56) codeblocks, start and tail sequences) and are decoded on the OBC (`cltu_rx.c`).

## Payload: Raspberry Pi 5

`4_Payload_Pi5/sat_payload/` is the kit's Python payload service: imaging, COMINT (RTL-SDR signal detection and direction of arrival), storage, mission sequencing and a binary downlink protocol to the OBC. For the hackathon it gained:
- Thermal anomaly detection on MLX90640 frames (Task 12), evaluated on labelled synthetic frames.
- RGB and thermal fusion that classifies burn state per ground cell (Task 13). On four held-out synthetic areas it scores macro-F1 0.85, against 0.72 for thermal alone and 0.50 for RGB alone.
- Fixes to the existing service: a UART deadlock on the first command (dispatch held the lock every reply needed), a duplicate filter that silently dropped commands after an OBC reset, and a minute-long stall on cameras that open but never deliver frames.

The vehicle detector in `4_Payload_Pi5/drone-detect-submission/` is a YOLOv8n trained on VisDrone and exported to ONNX (val mAP50 0.881, test 0.839). Its frame rate on the Pi 5 has not been measured yet.

## Ground segment

<img src="docs/img/mission-control-attitude.jpg" alt="Attitude page with 3D spacecraft and body frame" width="900">

- Mission control (`5_Ground_Station/ground_station_dashboard/`): a threaded Python server pushes telemetry over Server-Sent Events to a WebGL front end with a 3D attitude view, ground track, plots, a telecommand console with ACK/NACK tracking, a payload image viewer and analytics results.
- CORTEX ground station (`Task06_…`): four concurrent TCP clients (control, monitoring, telecommand, telemetry) with JSON-defined telemetry decoding, limit alarms modelled on Yamcs, and verified commanding.
- CLTU generator (`Task04_…`, a team-mate's tool): a C++ encoder and decoder with BCH error correction, a browser console and a Python reference. Integration found that it used the TM randomiser instead of the TC one. Its self-test had passed only because the expected values came from the same wrong sequence.

## Hackathon challenges

| # | Challenge | Level | Result |
|---|---|---|---|
| 3 | Payload chain (OBC → Pi → ground) | Int | Full chain verified in simulation with the real Pi service and ground software |
| 4 | CCSDS CLTU generator (team-mate) | Int | 29/29 unit tests, 3/3 reference vectors, byte-identical to the Task 6 encoder |
| 5 | Housekeeping telemetry scheduling | Adv | Service 3 scheduler on the OBC, verified in host simulation; all telecommands, including 10 invalid ones, handled |
| 6 | CORTEX ground station | Adv | 28/28 end-to-end checks against a mock server |
| 7 | Body-to-NED frames (team-mate) | Int | Live link and analysis in the ground station; needs a real capture |
| 8 | Gyro drift characterisation | Int | Recovers the injected bias on a synthetic flight |
| 9 | Own sensor fusion vs BNO055 | Adv | Complementary and Kalman filters compared with the BNO055 on synthetic data |
| 10 | Rate Kalman filter without gyro | Adv | Accuracy and latency trade-off study |
| 12 | Thermal anomaly detection | Int | Evaluated on labelled synthetic frames, integrated onboard |
| 13 | RGB + thermal fusion | Adv | Beats both single sensors on held-out synthetic areas |

Full reports are in [`docs/reports/`](docs/reports), and the slides in [`docs/Team_NUST_Presentation.pdf`](docs/Team_NUST_Presentation.pdf).

## Hardware

<img src="docs/img/kicad-top-sheet.png" alt="KiCad hierarchical top sheet: EPS, OBC, comms, sensors, payload" width="560" align="right">

`hardware/kicad/` holds the engineering-model schematic as a five-sheet hierarchical KiCad project (EPS power, OBC, communications, sensors and payload), with custom symbols for every module. KiCad's ERC reports 0 errors and 12 warnings. There is no PCB layout yet. A PDF export is in `hardware/`.

Sensors on the engineering model: BNO055, MPU6500, QMC5883L, BMP180, sun sensor, GPS, MLX90640 thermal camera and an optical camera.

<br clear="right">

## Build, flash and run

```bash
# Firmware (PlatformIO)
pio run -d 1_OBC_ESP32 -e esp32dev -t upload       # on-board computer
pio run -d 2_Heltec_Satellite -t upload            # satellite radio
pio run -d 3_Heltec_Ground -t upload               # ground radio

# Payload (on the Pi 5)
pip install -r 4_Payload_Pi5/sat_payload/requirements.txt
python3 4_Payload_Pi5/sat_payload/main_payload_service.py

# Ground station with a simulated spacecraft, no hardware needed
python3 5_Ground_Station/ground_station_dashboard/tools/gs_feed_sim.py   # → http://localhost:8000
python3 5_Ground_Station/ground_station_dashboard/server.py /dev/ttyUSB0 # real ground radio
```

[`docs/TWO_LAPTOP_BENCH.md`](docs/TWO_LAPTOP_BENCH.md) describes a two-laptop Wi-Fi bench that needs no radios or Pi. [`docs/SYSTEM_README.md`](docs/SYSTEM_README.md) has the wiring, the pin map and the telecommand list.

## Verification status

| Verified | Still needs hardware or real data |
|---|---|
| All three firmware targets compile (CI) | ESP-NOW range and reliability on the real boards |
| CLTU generator unit tests, CORTEX 28/28, payload protocol tests (CI) | The organisers' CORTEX server and interface document |
| Payload chain in simulation with the real Pi service and ground software | Real camera throughput and timing |
| ADCS analysis on synthetic flights | Results on a real BNO055 log |
| Thermal and fusion analytics on synthetic scenes | Results on real field imagery |
| Detector metrics on VisDrone | Pi 5 frame rate, and mAP on the team's own 40–50 m imagery |

## Repository layout

```
├── 1_OBC_ESP32/            on-board computer firmware (ESP-IDF, FreeRTOS)
├── 2_Heltec_Satellite/     satellite radio firmware (Arduino-ESP32)
├── 3_Heltec_Ground/        ground radio firmware
├── 4_Payload_Pi5/
│   ├── sat_payload/        payload service: imaging, COMINT (RTL-SDR), storage, downlink
│   └── drone-detect-submission/   YOLOv8n ONNX vehicle detector
├── 5_Ground_Station/
│   ├── ground_station_dashboard/  mission control (server and web UI)
│   └── Task03 … Task13/           challenge implementations, results, reports
├── hardware/               KiCad engineering-model schematic and PDF
└── docs/                   system manual, bench guide, status, reports, slides
```

## Team and credits

The base firmware, payload service and detector are the Resolve kit's existing code. This tree carries Team NUST's changes for the hackathon; [`docs/PROJECT_STATUS.md`](docs/PROJECT_STATUS.md) lists each challenge's owner and the bugs found in the existing code.

- Abdul Hannan: the CCSDS/PUS-lite layer, on-board data handling on the OBC, the LoRa link, the ground station, the KiCad schematic and the hardware wiring.
- Team-mates: the Raspberry Pi 5 payload work, the CLTU generator (Task 4) and the Body-to-NED sketch (Task 7). Anything not listed here is team work or the kit's existing code.
