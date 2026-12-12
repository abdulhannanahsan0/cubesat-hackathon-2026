# cubesat-avionics

[![Tests](https://github.com/abdulhannanahsan0/cubesat-avionics/actions/workflows/tests.yml/badge.svg)](https://github.com/abdulhannanahsan0/cubesat-avionics/actions/workflows/tests.yml)
[![Firmware](https://github.com/abdulhannanahsan0/cubesat-avionics/actions/workflows/firmware.yml/badge.svg)](https://github.com/abdulhannanahsan0/cubesat-avionics/actions/workflows/firmware.yml)

Firmware and ground software for the 3U CubeSat we built from scratch at RESOLVE, UET Lahore, during my summer 2026 internship. This is the version our team (Team NUST) took to the WSW 2026 RESOLVE Hackathon in October 2026, where we came 3rd. The internship build it started from is in [cubesat-flatsat](https://github.com/abdulhannanahsan0/cubesat-flatsat).

The CubeSat has not flown. Everything here runs on a FlatSat on the bench, with the ground station on a laptop.

<img src="docs/img/flatsat-bench.jpg" alt="FlatSat on the bench: ESP32 and Heltec radio on a breadboard, Pi 5 in a red case, camera, solar panels, battery pack, 3U structure behind" width="100%">

<sub>The FlatSat. The ESP32 on-board computer, Heltec V3 radio and sensors are on the breadboard. The Pi 5 payload is in the red case with the camera next to it. The solar panels and Li-ion pack are on the right, and the 3U structure is at the back.</sub>

## What's in here

- `1_OBC_ESP32/`: on-board computer, about 7,300 lines of C on ESP-IDF and FreeRTOS. It reads the sensors, builds CCSDS packets, runs housekeeping, logs to microSD and handles safe mode.
- `2_Heltec_Satellite/` and `3_Heltec_Ground/`: the two radios (Heltec WiFi LoRa 32 V3). The satellite one frames packets, routes telecommands and parses GPS. The ground one bridges to the laptop over USB.
- `4_Payload_Pi5/`: the Pi 5 payload service (optical and MLX90640 thermal imaging, RTL-SDR signal detection, storage, downlink) and a YOLOv8n vehicle detector.
- `5_Ground_Station/`: the mission-control server and web page, a CORTEX client, a CLTU generator, and one folder per hackathon task.
- `hardware/`: the KiCad schematic.
- `docs/`: wiring, pin map, telecommand list, task reports and our slides.

## Try it without hardware

```bash
python3 5_Ground_Station/ground_station_dashboard/tools/gs_feed_sim.py
```

Then open http://localhost:8000. A simulated spacecraft feeds mission control, so you get the attitude view, ground track, plots, alarms and the command console without any boards.

<img src="docs/img/mission-control.jpg" alt="Mission control page with 3D attitude, ground track, power and body-rate plots" width="100%">

[`docs/TWO_LAPTOP_BENCH.md`](docs/TWO_LAPTOP_BENCH.md) sets up a two-laptop Wi-Fi bench, still without radios or a Pi.

## Building and flashing

```bash
pio run -d 1_OBC_ESP32 -e esp32dev -t upload    # on-board computer
pio run -d 2_Heltec_Satellite -t upload         # satellite radio
pio run -d 3_Heltec_Ground -t upload            # ground radio

# on the Pi 5
pip install -r 4_Payload_Pi5/sat_payload/requirements.txt
python3 4_Payload_Pi5/sat_payload/main_payload_service.py

# ground station on the real ground radio
python3 5_Ground_Station/ground_station_dashboard/server.py /dev/ttyUSB0
```

Wiring, the pin map and the full telecommand list are in [`docs/SYSTEM_README.md`](docs/SYSTEM_README.md).

## The space link

<img src="docs/img/architecture.png" alt="Payload chain: OBC, Pi 5, radios and ground station" width="800">

The OBC sends CCSDS Space Packets. On top of them is a small PUS layer with five ECSS-E-ST-70-41 services: 1 (request verification), 3 (housekeeping), 5 (events), 8 (function management) and 17 (connection test). The rest of the standard isn't implemented; `1_OBC_ESP32/main/pus.h` explains what was left out. Every telecommand goes up as a service 8 packet with the command ID in the subtype field. That way the existing command IDs (0x01 to 0x45) and the ground station's text commands didn't have to change.

Telemetry APIDs:

| APID | Service | Content |
|---|---|---|
| `0x001` | 1 | Acceptance and execution reports |
| `0x005` | 5 | Mode changes, faults |
| `0x100` | 3 | Power: battery voltage and current, solar currents, OBC temperature |
| `0x200` | 3 | Attitude: BNO055 quaternion, heading, calibration |
| `0x210` | 3 | Raw sensors: IMUs, barometer, magnetometer |
| `0x300` | 3 | Payload health: Pi CPU, RAM, temperature, thermal stats |
| `0x400` | 3 | GPS |
| `0x500` | 3 | Radio link: RSSI, SNR, packet counters |

Housekeeping rates can be changed by telecommand. On the two-laptop bench, telecommands arrive as full CLTUs (TC frame, TC randomiser, BCH(63,56) codeblocks) and the OBC decodes them in `cltu_rx.c`.

The radio link changed twice. We started with LoRa (SX1262) at 868 MHz, then moved to 923 MHz, because our notes list 920–925 MHz as licence-exempt in Pakistan. I added a handshake on both ends so the spreading factor could be changed from the ground. Later the team replaced LoRa with ESP-NOW between the two Heltecs, with images, video and a live attitude stream coming from the Pi over Wi-Fi. The LoRa telecommand is still defined, but the OBC now rejects it.

## Bugs we hit on the bench

- Every BNO055 read timed out. The BNO055 holds SCL low for longer than the ESP32's default clock-stretch timeout, which is 10 bus cycles (100 µs on our 100 kHz bus). Setting the timeout to the hardware maximum, about 13 ms, fixed it (`drivers/i2c_sensors.c:303`).
- BMP180 pressure came out at half the real value, because a FreeRTOS delay rounded down to zero ticks.
- Little-endian C structs were going straight onto the big-endian CCSDS link.
- The Pi payload service deadlocked on its first UART command, because dispatch held a lock that every reply needed. It also had a duplicate filter that dropped commands after an OBC reset, and it hung for a minute on cameras that open but never send frames.
- The CLTU generator used the TM randomiser instead of the TC one. Its self-test still passed, because the expected values had been generated with the same wrong sequence.

## Hackathon tasks

Each task has its own folder under `5_Ground_Station/`, and the reports are in [`docs/reports/`](docs/reports). The slides are [`docs/Team_NUST_Presentation.pdf`](docs/Team_NUST_Presentation.pdf).

- **3, payload chain (OBC → Pi → ground):** works end to end in simulation, using the real Pi service and ground software.
- **4, CLTU generator (team-mate):** 29/29 unit tests, 3/3 reference vectors, byte-identical output to the Task 6 encoder.
- **5, housekeeping scheduling:** PUS service 3 scheduler on the OBC, tested in host simulation with every telecommand, including 10 invalid ones.
- **6, CORTEX ground station:** four TCP clients (control, monitoring, telecommand, telemetry), JSON-defined telemetry decoding and Yamcs-style limit alarms. It passes 28/28 end-to-end checks against a mock server.
- **7, body-to-NED frames (team-mate):** wired into the ground station, but still needs a real capture.
- **8 to 10, ADCS:** gyro drift, our own complementary and Kalman filters compared with the BNO055, and a rate filter with no gyro. So far all on synthetic data.
- **12 and 13, thermal anomaly detection and RGB + thermal fusion on the Pi:** on four held-out synthetic areas, fusion gets macro-F1 0.85, against 0.72 for thermal alone and 0.50 for RGB alone.

The vehicle detector is YOLOv8n trained on VisDrone and exported to ONNX (val mAP50 0.881, test 0.839). Its frame rate on the Pi hasn't been measured yet.

## What hasn't been tested yet

CI builds all three firmware targets and runs the CLTU, CORTEX and payload protocol tests. Nothing has been measured with real data yet. That covers ESP-NOW range on the real boards, camera throughput, the ADCS filters on a real BNO055 log, the thermal and fusion analytics on real imagery, and the detector's speed on the Pi 5 and its accuracy on our own 40–50 m footage. We also never had the organisers' CORTEX server, only our mock.

## Hardware

<img src="docs/img/flatsat-top.jpg" alt="FlatSat from above" width="380" align="right">

The engineering-model schematic is in `hardware/kicad/`. It is a hierarchical KiCad project with five sheets (power, OBC, comms, sensors, payload) and custom symbols for each module. ERC shows 0 errors and 12 warnings. There's no PCB layout yet. A PDF export is in `hardware/`.

The sensors are two BNO055s (averaged), an MPU6500, a QMC5883L magnetometer, a BMP180, a sun sensor, GPS, an MLX90640 thermal camera and an optical camera.

<img src="docs/img/kicad-top-sheet.png" alt="KiCad top sheet" width="420">

<br clear="right">

## Who did what

Nothing here came from a kit. The OBC firmware, radios, ground station and Pi payload service were built from scratch by our intern team at RESOLVE over the summer ([cubesat-flatsat](https://github.com/abdulhannanahsan0/cubesat-flatsat)). For the hackathon we moved the radios to ESP-NOW and added the task work. [`docs/PROJECT_STATUS.md`](docs/PROJECT_STATUS.md) lists who owned each task; "existing code" there means our own summer code.

My parts (Abdul Hannan) were the CCSDS/PUS-lite layer, data handling on the OBC, the LoRa link, the ground station, the KiCad schematic and the hardware wiring. Team-mates did the Pi 5 payload work, the CLTU generator (Task 4) and the body-to-NED sketch (Task 7). Everything else is shared team work.
