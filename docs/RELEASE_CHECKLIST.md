# NUST CubeSat-1 — flight software (final release skeleton)

To be filled **after the two-laptop Wi-Fi bench test passes**. Each folder takes the final, tested source;
only these four targets are ever flashed/installed on the satellite + ground.

| Folder | Target | Source to copy (from `Hackathon/`) | Build / install |
|---|---|---|---|
| `1_OBC_ESP32` | OBC ESP32 (FreeRTOS / ESP-IDF) | `CubeSat_Fixed/OBC_Firmware` (**without** `.pio`, `main/bench_wifi_creds.h`) | `pio run -e esp32dev -t upload` — **flight env only, never bench_usb / bench_wifi** |
| `2_Heltec_Satellite` | Heltec V3 on the satellite (ESP-NOW TM/TC) | `CubeSat_Fixed/cubesat_heltec` | `pio run -t upload` |
| `3_Heltec_Ground` | Heltec V3 at the ground station | `CubeSat_Fixed/ground_station_heltec` | `pio run -t upload` |
| `4_Payload_Pi5` | Raspberry Pi 5 payload computer | `sat_payload` + `drone-detect-submission` (model) | `pip install -r requirements.txt`; `python3 main_payload_service.py` (UART `/dev/ttyAMA0`) |
| `5_Ground_Station` | GS laptop (mission console) | `CubeSat_Fixed/ground_station_dashboard` + `Task04_CLTU_Generator`, `Task05_HK_Telemetry`, `Task06_CORTEX_Ground_Station`, `Task07_Body_to_NED`, `Task08_09_10_ADCS`, `Task12_Thermal_Anomaly`, `Task13_RGB_Thermal_Fusion` | `python3 server.py /dev/ttyUSBx` (ground Heltec) |
| `6_Docs_and_Test_Results` | evidence | bench-test logs/screenshots, `TWO_LAPTOP_BENCH.md`, task `results/` | — |

## Release checklist (tick before copying)
- [ ] Two-laptop bench passed: TM live, TC as CLTU executed, HK rate change, payload chain image to GS, Tasks 7-10 live
- [ ] Any fix found on the bench applied to `Hackathon/` sources (not only to the bench copy)
- [ ] OBC built with **`esp32dev`** (flight): no `OBC BENCH` strings — `strings firmware.bin | grep -c BENCH` = 0
- [ ] Heltec satellite + ground built; ESP-NOW channel / NET_ID match (`config.h`)
- [ ] Pi config: `uart.port = /dev/ttyAMA0`, `ground_url` = GS laptop on the payload Wi-Fi
- [ ] TIME_SYNC, SET_MODE, PING verified end to end over the real Heltec link
- [ ] Two BNO055 (0x28 + 0x29) detected and averaged; magnetometer calibration event seen

## Flight vs test builds (do not mix)
| | Flight | Bench (test only) |
|---|---|---|
| OBC env | `esp32dev` | `bench_usb`, `bench_wifi` |
| Space link | Heltec + ESP-NOW | USB / Wi-Fi TCP 4000 |
| Payload link | UART1 (GPIO4/5) | TCP 5000 |
| Telecommand | PUS packet via ground Heltec | CLTU decoded on the OBC |
