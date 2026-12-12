# 3U CubeSat Avionics & Ground Station Infrastructure

[![System Architecture](https://img.shields.io/badge/System-3U%20CubeSat%20COMINT-blue.svg)]()
[![Framework](https://img.shields.io/badge/OBC-ESP--IDF%20(C)-red.svg)]()
[![Transceiver](https://img.shields.io/badge/Radio-Heltec%20LoRa%20V3%20(Arduino/PIO)-green.svg)]()
[![Payload](https://img.shields.io/badge/Payload-Raspberry%20Pi%205%20(Python%203)-yellow.svg)]()
[![Ground Data System](https://img.shields.io/badge/GDS-Python%20%2B%20HTML5%20SSE-purple.svg)]()

Complete open-source avionics, payload, radio transceiver, and ground data system (GDS) for a 3U COMINT/IMINT CubeSat mission. The system features an ESP32 On-Board Computer (OBC), Heltec WiFi LoRa 32 V3 radio transceivers, a Raspberry Pi 5 payload (optical/thermal imaging + RTL-SDR), and a real-time web mission control dashboard.

---

> **Hackathon update (Oct 2026):** the space–ground link is now **ESP-NOW** (both Heltec V3
> boards, `espnow_comm.cpp`), not LoRa — the SX1262 sections below describe the previous
> design. Images, video and the live ADCS stream go over **Wi-Fi** from the Pi 5. New in the
> firmware: payload chain / channel hand-over (`payload_chain.c`, TC 0x54/0x55), PUS service 3
> housekeeping (`hk/`, `tasks/hk_task.c`), 100 Hz ADCS logger (`tasks/adcs_logger.c`, TC 0x47).
> New ground pages: `payload_chain.html`, `hk.html`. See `../Task03_Payload_Chain/README.md`
> and `../README.md`.

## Table of Contents

1. [Hardware Pin Map & System Connections](#1-hardware-pin-map--system-connections)
2. [System Architecture & Code Mechanics](#2-system-architecture--code-mechanics)
   - [CCSDS Space Packet & PUS Protocol](#ccsds-space-packet--pus-protocol)
   - [APID Directory](#apid-directory)
   - [Subsystem Architecture & Task Structure](#subsystem-architecture--task-structure)
   - [Autonomous Safing & Operating Modes](#autonomous-safing--operating-modes)
3. [Prerequisites, Libraries & Flashing Guide](#3-prerequisites-libraries--flashing-guide)
   - [Prerequisites & Tools](#prerequisites--tools)
   - [1. ESP32 OBC Firmware](#1-esp32-obc-firmware-esp-idf)
   - [2. Satellite Heltec V3 Board](#2-satellite-heltec-v3-board-platformio)
   - [3. Ground Station Heltec V3 Board](#3-ground-station-heltec-v3-board-platformio)
   - [4. Raspberry Pi 5 Payload Agent](#4-raspberry-pi-5-payload-agent)
   - [5. Ground Data System (GDS) Dashboard](#5-ground-data-system-gds-dashboard)
4. [Ground Station Dashboard & Telecommands Reference](#4-ground-station-dashboard--telecommands-reference)
   - [Dashboard Features & Navigation](#dashboard-features--navigation)
   - [Complete Telecommands Directory (32 Commands)](#complete-telecommands-directory-32-commands)
5. [Common Mistakes & Troubleshooting Guide](#5-common-mistakes--troubleshooting-guide)

---

## 1. Hardware Pin Map & System Connections

### Complete Wiring Matrix

All logic signal levels are **3.3V LVTTL**. Grounding must be tied to a **single common ground reference** across all boards and payloads.

| Wire / Interface Link | Source Device & Pin | Target Device & Pin | Protocol / Baud Rate | Function / Hardware Notes |
|---|---|---|---|---|
| **OBC TX → Heltec RX** | ESP32 OBC **GPIO17 (TX2)** | Heltec V3 **J3 Pin 15 (GPIO4)** | UART @ 115200 8N1 | Downlink telemetry stream from OBC to Satellite Transceiver |
| **OBC RX ← Heltec TX** | ESP32 OBC **GPIO16 (RX2)** | Heltec V3 **J3 Pin 16 (GPIO5)** | UART @ 115200 8N1 | Uplink telecommand stream from Satellite Transceiver to OBC |
| **OBC TX → Pi 5 RX** | ESP32 OBC **GPIO4 (TX1)** | Raspberry Pi 5 **Pin 28 (GPIO1 / RXD1)** | UART @ 115200 8N1 | Command relay & heartbeats (`dtoverlay=uart1-pi5`, `/dev/ttyAMA1`) |
| **OBC RX ← Pi 5 TX** | ESP32 OBC **GPIO5 (RX1)** | Raspberry Pi 5 **Pin 27 (GPIO0 / TXD1)** | UART @ 115200 8N1 | Payload health reports (`APID 0x300`) to OBC |
| **I2C0 Bus SDA** | ESP32 OBC **GPIO21** | BNO055 / MPU9250 / BMP180 / Mag **SDA** | I2C @ 100 kHz | Primary sensor bus (10kΩ pull-ups to 3.3V) |
| **I2C0 Bus SCL** | ESP32 OBC **GPIO22** | BNO055 / MPU9250 / BMP180 / Mag **SCL** | I2C @ 100 kHz | SCL clock-stretching enabled (timeout = 13ms) |
| **GPS TX → Heltec RX** | NEO-6M GPS **TX Pin** | Heltec V3 **J3 Pin 17 (GPIO6)** | UART @ 9600 8N1 | NMEA sentence parsing ($xxGGA, $xxRMC) |
| **GPS RX ← Heltec TX** | NEO-6M GPS **RX Pin** | Heltec V3 **J3 Pin 18 (GPIO7)** | UART @ 9600 8N1 | Optional GPS configuration link |
| **GPS Power Rail** | NEO-6M GPS **VCC Pin** | Heltec V3 **J2 Pin 3/4 (Ve / Vext)** | Switched 3.3V Rail | Power rail gated by Heltec `GPIO36` (Active LOW, max 350mA) |
| **Thermal Cam Link** | MLX90640 Sensor | Raspberry Pi 5 **Pins 8/10 (UART0)** | UART @ 115200 8N1 | Thermal camera telemetry (`/dev/ttyAMA0`) |
| **Optical Cam Link** | USB 3.0 HD Camera | Raspberry Pi 5 **USB 3.0 Port** | USB 3.0 / V4L2 | High-resolution IMINT capture (`fswebcam`/OpenCV) |
| **SDR Payload Link** | RTL2832U / R820T2 SDR | Raspberry Pi 5 **USB 3.0 Port** | USB 3.0 | Spectrum sweep & IQ recording (`rtl_sdr`, `rtl_power`) |
| **Heltec Internal OLED** | SSD1306 0.96" OLED | Heltec V3 Internal `SDA=17, SCL=18, RST=21` | I2C @ 400 kHz | Powered via `Vext` (`GPIO36`). 2 Hz live OLED status screen |
| **Heltec SX1262 LoRa** | SX1262 Chip | Heltec V3 Internal `SS=8, DIO1=14, BUSY=13, RST=12` | SPI | RF link @ 923.0 MHz (TCXO voltage = 1.8V on DIO3) |
| **Common Ground** | ESP32 OBC **GND** | Heltec **GND**, Pi 5 **GND**, GPS/Sensor **GND** | Direct Wire | **Mandatory** zero-volt reference across all boards |

> [!IMPORTANT]
> **Avoid Strapping Pins**: Pins `J3 Pin 5 (GPIO46)` and `J3 Pin 6 (GPIO45)` on the Heltec V3 are ESP32-S3 hardware strapping pins. Using them for I/O will cause boot loops or flashing failures. This design strictly uses `GPIO4-7` (Pins 15-18).

---

## 2. System Architecture & Code Mechanics

### System Architecture Overview

```
┌─────────────────────────────────────────────────────────┐
│                    ESP32 OBC                            │
│  Framework: ESP-IDF (C)                                 │
│                                                         │
│  Sensors: BNO055 (IMU @0x28), BMP180 (Baro @0x77),      │
│           MPU9250 / MPU6500 (@0x68), Mag (@0x1E/0x0D)   │
│  Payload Link: UART1 @ GPIO4 (TX) / GPIO5 (RX)          │
│  Heltec Link:  UART2 @ GPIO17 (TX) / GPIO16 (RX)        │
│                                                         │
│  FreeRTOS Tasks:                                        │
│    i2c0_sensors_task  → Telemetry Queue (IMU/Baro/Raw) │
│    packetizer_task    → CCSDS/PUS Packets → TX Queue    │
│    rpi5_link_task     ↔ Raspberry Pi 5 Payload          │
│    heltec_link_task   ↔ Satellite Heltec Transceiver    │
└────────────────────────┬────────────────────────────────┘
                         │
                         │  UART @ 115200 baud (GPIO17/16)
                         │  CCSDS / PUS Packets
                         │
┌────────────────────────┴────────────────────────────────┐
│         Heltec WiFi LoRa 32 V3 (ESP32-S3)               │
│  Framework: Arduino / RadioLib (C++)                    │
│                                                         │
│  UART (GPIO4/5):  OBC Link — receive sensor CCSDS       │
│  UART (GPIO6/7):  GPS NEO-6M — NMEA parser               │
│  SPI (internal):  SX1262 LoRa Radio @ 923.0 MHz           │
│  Vext (GPIO36):   Switched 3.3V power to GPS & OLED    │
│  Display:         0.96" SSD1306 OLED (128x64)           │
│                                                         │
│  Functions:                                             │
│    - Parses GPS NMEA → builds CCSDS GPS APID 0x400     │
│    - Streams OBC TM packets + GPS via SX1262 LoRa      │
│    - Receives TCs from Ground Station → routes to OBC   │
│    - Downlinks 5s Housekeeping packet (APID 0x500)     │
└────────────────────────┬────────────────────────────────┘
                         │
                         │  LoRa Radio Link @ 923.0 MHz
                         │  SF7-12, CR 4/5, BW 125kHz, 14dBm
                         │
┌────────────────────────┴────────────────────────────────┐
│          Ground Station Heltec V3 (ESP32-S3)            │
│  Framework: Arduino / RadioLib (C++)                    │
│                                                         │
│  - Receives LoRa telemetry → outputs to USB Serial      │
│  - Receives text TC commands from USB Serial → LoRa TX  │
│  - Executes 3-second handshakes for LoRa retuning       │
└────────────────────────┬────────────────────────────────┘
                         │
                         │  USB Serial @ 115200 baud
                         │  Raw Hex Packets & JSON Stream
                         │
┌────────────────────────┴────────────────────────────────┐
│            Ground Station Web Dashboard (GDS)           │
│  Framework: Python 3 ThreadingHTTPServer + SSE + WebGL  │
│  URL: http://localhost:8000                             │
│                                                         │
│  - Live 3D CubeSat wireframe (Quaternion Slerp)         │
│  - Ground track canvas map & sensor rolling charts      │
│  - Full Telecommand Console & PUS S1 ACK/NACK Tracker   │
│  - Payload imagery server (Optical, Thermal, SDR)       │
└─────────────────────────────────────────────────────────┘
```

---

### CCSDS Space Packet & PUS Protocol

All communications adhere to the **CCSDS 133.0-B-2 Space Packet Protocol** combined with an **ECSS-E-ST-70-41C (PUS)** secondary header structure. Payload byte-ordering across all multi-byte fields is strictly **Big-Endian**.

#### Packet Structure
```
┌──────────────────┬──────────────────┬──────────────────────┬─────────┐
│ Primary Header   │ Secondary Header │ User Application     │ CRC16   │
│ (6 Bytes)        │ (PUS TM: 11 B /  │ Data Payload         │ (2 B)   │
│                  │  PUS TC: 5 B)    │ (Variable Length)    │         │
└──────────────────┴──────────────────┴──────────────────────┴─────────┘
```

1. **Primary Header (6 bytes)**:
   - `Version`: 3 bits (`000`)
   - `Type`: 1 bit (`0 = Telemetry`, `1 = Telecommand`)
   - `SecHdrFlag`: 1 bit (`1 = PUS Secondary Header Present`)
   - `APID`: 11 bits (Application Process Identifier)
   - `SeqFlags`: 2 bits (`11 = Unsegmented Standalone Packet`)
   - `SeqCount`: 14 bits (Monotonically incrementing packet counter)
   - `DataLength`: 16 bits (`(Secondary Header Length + Payload Length + 2) - 1`)

2. **PUS Secondary Header**:
   - **TM Secondary Header (11 bytes)**: PUS Version (`0x20`), Service Type (1 B), Subtype (1 B), Message Counter (2 B), UTC Timestamp (4 B seconds + 2 B ms remainder), Spare (1 B).
   - **TC Secondary Header (5 bytes)**: PUS Version (`0x20`), Service Type (1 B), Subtype (1 B), Source ID (2 B).

3. **CRC-16-CCITT**:
   - 2-byte checksum appended to every frame. Polynomial `0x1021`, initial value `0xFFFF`.

---

### APID Directory

| APID | PUS Service | Name / Identifier | Origin | Payload Size | Description |
|---|---|---|---|---|---|
| `0x001` | Service 1 | `APID_PUS_VERIFY` | OBC / Sat | 4 Bytes | TC Request Verification (Acceptance & Execution reports with status codes) |
| `0x005` | Service 5 | `APID_PUS_EVENT` | OBC | 6 Bytes | Event Reporting (Severity level, Event ID, Context parameters, e.g., mode change) |
| `0x100` | Service 3 | `APID_EPS_HEALTH` | ESP32 OBC | 19 Bytes | Battery voltage (mV), current (mA), solar panel currents, OBC temp, status bitmap (bits 0-4: sensors, bits 5-6: mode, bit 7: time_valid) |
| `0x200` | Service 3 | `APID_ATTITUDE_NAV` | ESP32 OBC | 21 Bytes | BNO055 IMU Quaternions ($q_w, q_x, q_y, q_z$ scaled by 16384), Heading, Calibration status |
| `0x210` | Service 3 | `APID_SENSOR_RAW` | ESP32 OBC | 43 Bytes | Raw sensor suite: BNO055 (accel/gyro/mag), MPU9250 (accel/gyro), BMP180 (temp/press), presence bitmap |
| `0x300` | Service 3 | `APID_PAYLOAD_DATA` | OBC / Pi 5 | 20 Bytes | Pi 5 CPU %, RAM %, CPU temp (°C), Thermal Cam min/max/avg (°C), SDR active status, frequency, sample rate |
| `0x400` | Service 3 | `APID_GPS_POSITION` | Satellite Heltec | 16 Bytes | Latitude ($\text{deg} \times 10^7$), Longitude ($\text{deg} \times 10^7$), Altitude (mm), Speed (mm/s), Satellites count, Fix flag |
| `0x500` | Service 3 | `APID_CUBESAT_HK` | Satellite Heltec | 8 Bytes | Heltec RSSI (dBm), SNR (dB), LoRa TX count, LoRa RX count, GPS status, OBC link status |
| `0x600` | Service 1 | `APID_TC_ACK` | Satellite Heltec | 4 Bytes | Telecommand ACK: `cmd_id`, `status` (0=ACK, 1=NACK_INVALID, 2=NACK_FAILED), `echo_id` |
| `0x010` | Service 8 | `APID_TELECOMMAND` | Ground Station | 2-16 Bytes | Incoming Telecommand frame transmitted over LoRa |

---

### Subsystem Architecture & Task Structure

#### 1. OBC Firmware (`OBC_Firmware/`)
Built with ESP-IDF in C. Runs on a dual-core ESP32 using FreeRTOS.
- **`i2c0_sensors_task.c`**: Initializes I2C0 at 100 kHz with a 13ms clock-stretch timeout. Periodically polls BNO055, MPU9250/6500, and BMP180. Contains a 10-second automatic hot-plug retry mechanism for un-ACKed sensors.
- **`packetizer_task.c`**: Gathers sensor state, formats CCSDS/PUS frames (APIDs `0x100`, `0x200`, `0x210`, `0x300`), appends CRC-16, and enqueues to `lora_tx_queue`. Enforces mode-dependent downlink cadences.
- **`heltec_link_task.c`**: Manages UART2 (`GPIO17/16 @ 115200 baud`). Drains `lora_tx_queue` to sending transceiver and receives incoming telecommand bytes.
- **`rpi5_link_task.c`**: Manages UART1 (`GPIO4/5 @ 115200 baud`). Receives 1 Hz health telemetry from Raspberry Pi 5 payload and forwards command relays.
- **`obc_mode.c`**: Handles persistent operating mode state stored in ESP32 Non-Volatile Storage (NVS).

#### 2. Satellite Transceiver (`cubesat_heltec/`)
Built with Arduino / PlatformIO in C++ using `RadioLib`.
- **`cubesat_heltec.ino`**: Main loop driving non-blocking DIO1 interrupt-driven LoRa communication, 1 Hz GPS packetization, 5s housekeeping generation, and 2 Hz OLED display updates.
- **`obc_link.cpp`**: Drains UART2 (`GPIO4/5`) from OBC into LoRa transmission queue.
- **`gps_parser.cpp`**: Custom non-collapsing NMEA sentence splitter ($xxGGA and $xxRMC) extracting coordinates to 7 decimal integer places.
- **`tc_handler.cpp`**: Decodes ground telecommands, executes local actions (e.g. Vext power toggle), or forwards commands to OBC over UART.

#### 3. Ground Station Transceiver (`ground_station_heltec/`)
Built with Arduino / PlatformIO in C++.
- **`ground_station_heltec.ino`**: Continuous LoRa RX loop passing incoming frames to USB Serial. Accepts text commands from USB Serial, constructs binary CCSDS TC frames, and transmits over LoRa. Manages 3-second retuning handshakes for radio parameter changes.

#### 4. Ground Data System (`ground_station_dashboard/`)
> **Mission console (Oct 2026):** `index.html` is the NUST mission console — light theme,
> vertical navigation, telecommands in a **Telecommand ▾** dropdown in the top bar, and one
> page per hackathon task (3, 5, 6, 8–10, 11, 12, 13) that states the requirement and lets you
> test the implementation from the GS: Tasks 8–13 run the real task code on an uploaded file
> or on demo data (`POST /api/task/{adcs,detect,thermal,fusion}` → `task_runner.py`).
> Only the sensors on this build are shown (BNO055, MPU6500, QMC5883L, BMP180, sun sensor);
> the HW-123/MPU6050 is ignored even if it answers on the bus. No payload/SDR tab.
> Without boards: `python3 tools/gs_feed_sim.py` starts `server.py` on a pseudo-terminal and
> feeds every TM packet type plus the Task 5 HK packets, and answers TCs with PUS-1 reports.
> **Automatic AI on downlink:** every product the Pi sends (original optical frame, raw thermal
> `.npy`, synchronised RGB + thermal pair) is analysed on arrival by `ai_auto.py` (Tasks 11, 12, 13),
> shown next to the Pi's onboard result. **Live ADCS:** `adcs_live.py` runs Tasks 8–10 on telemetry
> or a USB board. Task 7 board link: `t7_live.py`. Task 6: the CORTEX client is started from its page.
> Earlier UIs are kept as `index_nust_dark.html` and `index_classic.html`.

> **OBC changes (8 Oct, flight build):** two BNO055s (0x28 + 0x29) are read and averaged
> (sign-aligned quaternion mean, averaged accel/gyro/mag/temp; the count is the last byte of APID 0x210);
> `SET_TM_RATE 200|210 <ms>` now really sets the attitude/raw-sensor rate (100–10000 ms, EPS and sun stay
> 1 s, SAFE/SURVIVAL can only slow it); QMC5883P magnetometer (0x2C) supported; magnetometer hard-iron
> auto-calibration (rotate the craft ~30 s; event 0x0016 when valid; `TC SENSOR_RESET 0x08` restarts it);
> tilt-compensated heading formula corrected (was only right when level).
> **Bench test build only — not for flight:** `pio run -e bench_usb -t upload` makes the OBC's USB UART
> the space link (TM as `RAW_CCSDS:` lines, TC as `TCPKT:` lines, Heltec ACK/HK emulated), so the GS
> (`python3 server.py /dev/ttyUSB0`) talks to the OBC directly. Reflash `pio run -t upload` before integration.

Python 3 web application (`server.py`) and HTML5 / WebGL interface (`index.html`).
- **`server.py`**: Uses `ThreadingHTTPServer` to avoid SSE connection blocking. Connects to `/dev/ttyUSB*` / `/dev/ttyACM*`, verifies CRC-16, decommutates CCSDS/PUS frames, logs to telemetry archives (`TLM_<UTC>.jsonl`), streams Server-Sent Events (`/events`), and exposes a REST API.
- **`index.html`**: Zero-dependency offline mission control dashboard featuring a 3D WebGL CubeSat orientation viewer, interactive ground track map, sensor charts, and TC execution log.

#### 5. Raspberry Pi 5 Payload Agent (`pi5_payload/`)
Python 3 daemon (`pi5_agent.py`) running as a systemd service (`pi5-agent.service`).
- Sends 1 Hz system performance telemetry (CPU%, RAM%, temperature, SDR state) to OBC over UART (`/dev/ttyAMA1`).
- Controls optical USB camera (`fswebcam`/OpenCV) and MLX90640 thermal camera.
- Stores captures locally under `~/cubesat_payload/images/` and asynchronously uploads images to GDS over WiFi via `POST /api/payload/image`.

---

### Autonomous Safing & Operating Modes

The spacecraft features three operating modes persisted in NVS across reboots:

1. **`NOMINAL` (Mode 0)**:
   - Full mission operations.
   - Telemetry rates: `0x100`/`0x200`/`0x210`/`0x300` @ 1 Hz.
   - LoRa RF TX Power: **14 dBm**. Pi 5 & SDR operational.

2. **`SAFE` (Mode 1)**:
   - Restricted power state.
   - Telemetry rates: `0x100`/`0x200` @ 5 Hz; `0x210` (raw sensors) disabled.
   - LoRa RF TX Power: **12 dBm**.
   - **Autonomous Actions**: Sends `CTRL,3` (stop SDR) and `CTRL,0` (shutdown Pi 5). Payload commands are rejected with PUS error `PUS_FAIL_UNAVAILABLE`.

3. **`SURVIVAL` (Mode 2)**:
   - Minimum power beacon state.
   - Telemetry rates: EPS beacon (`0x100`) only @ 30 s intervals.
   - LoRa RF TX Power: **8 dBm**. Pi 5 powered off, all payload activities inhibited.

**Autonomous Safing Logic**: `obc_mode_check_battery()` continuously monitors battery voltage via EPS telemetry. If battery voltage drops below **13.6V** (4S LiFePO4 / Li-ion pack), the system automatically demotes to `SAFE`. If voltage drops below **12.8V**, it demotes to `SURVIVAL`. Mode transitions emit a PUS Service 5 Event Report (`0x0005`).

---

## 3. Prerequisites, Libraries & Flashing Guide

### Prerequisites & Tools

Ensure the following tools and drivers are installed on your Linux development machine:

1. **System Packages & Build Tools**:
   ```bash
   sudo apt update
   sudo apt install -y git build-essential python3 python3-pip python3-venv \
                      pyserial fswebcam udev cmake ninja-build
   ```

2. **ESP-IDF Toolchain** (For OBC Firmware):
   ```bash
   mkdir -p ~/esp
   cd ~/esp
   git clone --recursive https://github.com/espressif/esp-idf.git -b v5.1
   cd esp-idf
   ./install.sh esp32
   ```

3. **PlatformIO Core / IDE** (For Satellite & Ground Heltec V3 Boards):
   ```bash
   pip install platformio
   # Or install VS Code with the PlatformIO extension
   ```

4. **Linux Serial Permissions (udev rules)**:
   Add your user to `uucp` and `dialout` groups to access serial devices (`/dev/ttyUSB*`, `/dev/ttyACM*`):
   ```bash
   sudo usermod -aG uucp,dialout $USER
   # Install PlatformIO udev rules
   curl -fsSL https://raw.githubusercontent.com/platformio/platformio-core/master/platformio/assets/system/99-platformio-udev.rules | sudo tee /etc/udev/rules.d/99-platformio-udev.rules
   sudo udevadm control --reload-rules && sudo udevadm trigger
   # Log out and log back in for group changes to take effect!
   ```

---

### 1. ESP32 OBC Firmware (ESP-IDF)

```bash
cd OBC_Firmware

# Source ESP-IDF environment variables
# For Bash:
. $HOME/esp/esp-idf/export.sh
# For Fish:
# source $HOME/esp/esp-idf/export.fish

# Clean project and target ESP32
idf.py set-target esp32
idf.py fullclean

# Build firmware
idf.py build

# Flash to OBC board (specify your serial port, e.g. /dev/ttyUSB0)
idf.py -p /dev/ttyUSB0 flash monitor
```

---

### 2. Satellite Heltec V3 Board (PlatformIO)

> [!CAUTION]
> **Flashing Note**: To flash the Satellite Heltec board while connected to the OBC, the OBC must be held in reset so it does not drive `GPIO4/5` during bootloader initialization. Alternatively, unplug the `GPIO4/5` serial jumper wires while uploading.

```bash
cd cubesat_heltec

# Compile and upload firmware via PlatformIO
pio run --target upload -e heltec_wifi_lora_32_V3

# Open serial monitor to verify boot
pio device monitor -b 115200
```

---

### 3. Ground Station Heltec V3 Board (PlatformIO)

```bash
cd ground_station_heltec

# Compile and upload firmware via PlatformIO
pio run --target upload -e heltec_wifi_lora_32_V3

# Open serial monitor to verify reception
pio device monitor -b 115200
```

---

### 4. Raspberry Pi 5 Payload Agent

1. **Configure Pi 5 Serial Overlays**:
   Edit `/boot/firmware/config.txt` on the Raspberry Pi 5:
   ```ini
   dtparam=uart0=on          # Thermal camera on pins 8/10 (/dev/ttyAMA0)
   dtoverlay=uart1-pi5       # OBC serial link on pins 27/28 (/dev/ttyAMA1)
   ```
   Reboot the Pi 5.

2. **Install Pi 5 Dependencies & Agent**:
   ```bash
   sudo apt update
   sudo apt install -y python3-serial fswebcam python3-opencv python3-pil python3-numpy rtl-sdr

   mkdir -p ~/cubesat
   cp pi5_payload/pi5_agent.py ~/cubesat/

   # Edit pi5_agent.py to configure GDS_URL with your Ground Station PC's IP address
   nano ~/cubesat/pi5_agent.py
   ```

3. **Install as systemd Service**:
   ```bash
   sudo cp pi5_payload/pi5-agent.service /etc/systemd/system/
   sudo systemctl daemon-reload
   sudo systemctl enable pi5-agent.service
   sudo systemctl start pi5-agent.service
   ```

---

### 5. Ground Data System (GDS) Dashboard

#### Running on Windows (Command Prompt / PowerShell):
1. Open **Command Prompt (`cmd.exe`)** or **PowerShell**:
   ```cmd
   cd ground_station_dashboard
   ```
2. Install required Python packages:
   ```cmd
   pip install pyserial
   ```
3. Launch the GDS Mission Control Server:
   ```cmd
   python server.py
   ```
   *(Optional: You can specify a COM port directly, e.g. `python server.py COM3`)*
4. Open your web browser and navigate to: **`http://localhost:8000`**

#### Running on Linux / macOS:
```bash
cd ground_station_dashboard

# Install required Python package
pip install pyserial

# Launch the GDS Mission Control Server
python3 server.py
```
Open your web browser and navigate to: **`http://localhost:8000`**

---

## 4. Ground Station Dashboard & Telecommands Reference

### Dashboard Features & Navigation

The Web Dashboard (`index.html`) is structured into **7 dedicated tabs**:

1. **OVERVIEW**: High-level mission summary displaying satellite connection state, MET clock (`+DDD:HH:MM:SS`), Operating Mode badge, RSSI/SNR metrics, battery voltage bar, and real-time status banners.
2. **ATTITUDE**: Live 3D WebGL CubeSat wireframe rotated in real-time by downlinked BNO055 quaternions ($q_w, q_x, q_y, q_z$). Includes Slerp orientation smoothing and Euler angle telemetry (Roll, Pitch, Yaw).
3. **SENSORS**: Detailed status cards for all onboard sensor chips (BNO055 IMU, MPU9250/6500, BMP180 barometer, external magnetometer). Shows individual axis readings, pressure (Pa), and temperature (°C).
4. **POWER & EPS**: Electrical Power System metrics featuring battery voltage, net load current, 6 individual solar panel current channels, OBC die temperature, and autonomous safe-mode thresholds.
5. **PAYLOAD**: Raspberry Pi 5 status metrics (CPU load %, RAM utilization %, CPU temp), RTL-SDR spectrum control, thermal camera min/max/avg readouts, and an interactive gallery of captured optical/thermal images.
6. **COMMS & RF**: LoRa transceiver diagnostics (RSSI, SNR, CRC error counts, packet counters). Features an interactive Spreading Factor selector (**SF7 through SF12**) that triggers two-sided synchronized OTA parameter handshakes.
7. **TELECOMMANDS & EVENTS**: Complete telecommand execution console. Features interactive parameter builders for all 32 commands, live uplink command logging, and PUS Service 1 ACK/NACK status verification.

---

### Complete Telecommands Directory (32 Commands)

Format for sending telecommands via the GDS Terminal or USB Serial: `TC <COMMAND_NAME> [ARGS...]`

#### Group 1: Core System & Transceiver Commands (0x01 - 0x1F)

| Cmd ID | Command Syntax | Arguments | Description & Target |
|---|---|---|---|
| `0x01` | `TC PING <echo_id>` | `echo_id` (0-255) | Connectivity ping. Satellite/OBC replies with PUS S17 ACK carrying echo ID. |
| `0x02` | `TC REBOOT_OBC` | None | Hard reset signal forwarded to ESP32 OBC via UART2 link. |
| `0x03` | `TC REBOOT_HELTEC` | None | Uplinks reboot command to Satellite Heltec transceiver board. |
| `0x04` | `TC SAFE_MODE <mode>` | `mode`: `0` (Nominal), `1` (Safe), `2` (Survival) | Forces spacecraft operating mode. Persisted in NVS across reboots. |
| `0x05` | `TC SET_LORA SF=X CR=Y PWR=Z` | `SF`: 7-12, `CR`: 5-8, `PWR`: 2-14 | Over-the-air radio retune. Uses 3s synchronized handshake on both ends. |
| `0x06` | `TC GPS_POWER <state>` | `state`: `1` (ON), `0` (OFF) | Toggles Vext switched 3.3V power rail (`GPIO36`) on Satellite Heltec board. |
| `0x07` | `TC TIME_SYNC <utc_sec>` | `utc_sec` (32-bit epoch) | Synchronizes ESP32 RTC clock. Emits PUS `TIME_SET` event. |
| `0x08` | `TC SET_TM_RATE <apid> <ms>` | `apid` (hex), `ms` (period) | Dynamically changes downlink streaming interval for a specific APID. |
| `0x09` | `TC REQUEST_HK` | None | Forces immediate downlink of Heltec housekeeping packet (`APID 0x500`). |
| `0x0A` | `TC REQUEST_TM <apid>` | `apid` (hex / `0xFFFF` for all) | Triggers immediate one-shot downlink of requested APID frame. |
| `0x0B` | `TC ENABLE_TM <apid> <state>`| `apid` (hex), `state`: `1`/`0` | Enables or disables periodic streaming for a specific APID. |

#### Group 2: SDR & COMINT Commands (0x20 - 0x2F)

| Cmd ID | Command Syntax | Arguments | Description & Target |
|---|---|---|---|
| `0x20` | `TC SET_FREQ <freq_hz>` | `freq_hz` (Hz, e.g. 433000000) | Sets center frequency of RTL-SDR receiver on Pi 5 payload. |
| `0x21` | `TC SET_RATE <rate_sps>` | `rate_sps` (e.g. 2048000) | Sets sample rate of RTL-SDR receiver. |
| `0x22` | `TC SET_GAIN <gain_db>` | `gain_db` (0-50 dB / -1 for auto) | Configures RTL-SDR RF gain tuner. |
| `0x23` | `TC SCAN <start> <stop> <step>`| Freqs in Hz | Executes RF spectrum power scan using `rtl_power` on Pi 5. |
| `0x24` | `TC RECORD <duration_sec>` | Duration in seconds (1-300) | Captures bounded IQ raw sample file on Pi 5 storage. |
| `0x25` | `TC GET_SPECTRUM` | None | Downlinks latest spectrum sweep summary over telemetry link. |

#### Group 3: Power & Autonomy Commands (0x30 - 0x3F)

| Cmd ID | Command Syntax | Arguments | Description & Target |
|---|---|---|---|
| `0x30` | `TC SET_MODE <mode>` | `0` (Nominal), `1` (Safe), `2` (Survival) | PUS-compliant operating mode switch command. |
| `0x31` | `TC EPS_RAIL <rail_id> <state>`| `rail_id` (0-3), `state` (1/0) | Toggles individual EPS payload power distribution switches. |
| `0x32` | `TC SET_BATT_THRESH <v_safe> <v_surv>`| Millivolts (e.g. 13600 12800) | Updates low-voltage autonomous safe-mode trip points. |
| `0x33` | `TC PI_POWER <state>` | `state`: `0` (Off), `1` (On), `4` (Reboot) | Relays hardware power control signal to Raspberry Pi 5. |

#### Group 4: Data & Diagnostics Commands (0x40 - 0x4F)

| Cmd ID | Command Syntax | Arguments | Description & Target |
|---|---|---|---|
| `0x40` | `TC GET_FILE_LIST` | None | Queries file directory index stored on Pi 5 payload storage. |
| `0x41` | `TC DOWNLINK_FILE <filename>`| Filename string | Initiates packetized downlink of a file from Pi 5 storage. |
| `0x42` | `TC SELF_TEST` | None | Triggers onboard self-test routine across I2C sensors and memory. |
| `0x43` | `TC GET_BOOT_INFO` | None | Downlinks boot count, reset reason, and ESP32 RTC uptime status. |
| `0x44` | `TC SENSOR_RESET` | None | Re-initializes I2C0 bus driver and resets sensor registers. |
| `0x45` | `TC TX_ENABLE <state>` | `state`: `1` (Enable), `0` (Disable) | RF Transmitter Inhibit. Disables LoRa radiation while keeping RX live. |

#### Group 5: Payload Imaging Commands (0x50 - 0x5F)

| Cmd ID | Command Syntax | Arguments | Description & Target |
|---|---|---|---|
| `0x50` | `TC CAM_CAPTURE` | None | Triggers high-resolution optical image capture on USB camera. |
| `0x51` | `TC THERMAL_CAPTURE` | None | Triggers thermal camera image snapshot and temperature matrix log. |
| `0x52` | `TC CAM_INTERVAL <sec>` | Interval in seconds | Enables periodic optical timelapse image capturing. |
| `0x53` | `TC CAM_STOP` | None | Stops active optical camera timelapse recording. |

---

## 5. Common Mistakes & Troubleshooting Guide

### 1. ESP32 SCL Clock-Stretching Timeout (BNO055 Hanging)
- **Symptom**: BNO055 IMU ACKs its I2C address (`0x28`), but reading register `CHIP_ID` times out with `ESP_ERR_TIMEOUT` or returns zero.
- **Root Cause**: ESP-IDF defaults the ESP32 I2C SCL clock-stretch limit to **10 bus cycles** (100 µs on this board's 100 kHz I2C0 bus; 25 µs at 400 kHz). The BNO055 holds SCL low while servicing register reads, exceeding that limit and causing bus timeouts.
- **Solution**: The driver sets the hardware clock-stretch limit to the maximum (`0xFFFFF` APB cycles ≈ 13 ms) via `i2c_set_timeout()` and runs I2C0 at **100 kHz**. Always verify clock-stretch configuration on ESP32 projects using BNO055.

### 2. BMP180 Zero-Tick FreeRTOS Delay Bug
- **Symptom**: BMP180 sensor comes online at `0x77`, but returns pressure values of ~50,000 Pa (half of standard atmospheric pressure) while temperature readings appear normal.
- **Root Cause**: `bmp180_read()` waited for conversion using `vTaskDelay(pdMS_TO_TICKS(5))`. Because `CONFIG_FREERTOS_HZ=100` (1 tick = 10 ms), `pdMS_TO_TICKS(5)` truncates to **0 ticks**. `vTaskDelay(0)` returns immediately without waiting, reading stale/unconverted registers.
- **Solution**: Replaced fixed tick delays with `bmp180_wait_conversion()`, which polls the BMP180 CTRL register bit 5 (**SCO** flag) until conversion completes.

### 3. Serial Pin Assignment & Boot Strapping Pin Conflicts
- **Symptom**: Satellite Heltec board fails to flash (`Failed to write to target RAM`), or console prints cut off mid-line.
- **Root Cause**:
  1. `config.h` previously mapped UART pins to GPIO43/44, which are the ESP32-S3 internal USB/Console UART pins.
  2. Heltec V3 pins `J3 Pin 5 (GPIO46)` and `J3 Pin 6 (GPIO45)` are ESP32-S3 hardware boot mode strapping pins.
- **Solution**: Wire the OBC link exclusively to **`GPIO4` (RX)** and **`GPIO5` (TX)** (`J3 Pins 15 & 16`). Hold the OBC in reset during Heltec flashing so the OBC does not drive the shared boot lines.

### 4. NMEA GPS Empty Field Collapsing (`strtok()` Bug)
- **Symptom**: GPS coordinates display invalid garbage values, or GGA fix quality is parsed as satellite count.
- **Root Cause**: Standard C `strtok()` collapses adjacent delimiters (`,,,`). Cold-start NMEA sentences contain empty fields, causing indices to shift.
- **Solution**: Use the custom non-collapsing NMEA splitter in `gps_parser.cpp` which preserves empty field tokens.

### 5. Multi-Byte Endianness Mismatch Across LoRa Link
- **Symptom**: Received telemetry values (GPS coordinates, battery mV, packet counters) appear completely corrupted or negative.
- **Root Cause**: ESP32 C structs store fields in **Little-Endian** memory layout. CCSDS space packet standards require **Big-Endian** transmission. Direct `memcpy()` of structs onto the wire causes byte swapping.
- **Solution**: All telemetry frames are serialized field-by-field in explicit **Big-Endian** byte order (`ccsds_packet.cpp` and `packetizer_task.c`).

### 6. Single-Threaded HTTP Server Deadlock on Ground Station
- **Symptom**: Opening the web dashboard causes the command console and REST API to hang indefinitely.
- **Root Cause**: Python's standard `HTTPServer` is single-threaded. Holding open the Server-Sent Events (`/events`) stream blocks all subsequent HTTP POST/GET requests.
- **Solution**: `server.py` uses `ThreadingHTTPServer` to process streaming SSE clients and incoming REST API requests on concurrent threads.

### 7. LoRa Spreading Factor (SF) Desynchronization
- **Symptom**: Changing radio parameters causes complete loss of RF connection between Ground Station and Satellite.
- **Root Cause**: Changing SF on the Ground Station without the Satellite retuning leaves both transceivers on different channels.
- **Solution**: `TC SET_LORA` executes a 2-sided 3-second handshake: the satellite ACKs the request on the *current* parameter set, and both transceivers simultaneously retune 3 seconds later. If the ACK is not received, neither board retunes.

### 8. RF Frequency Compliance (Pakistan PTA SRD Regulation)
- **Symptom**: Operating on 868.0 MHz in Pakistan violates spectrum regulations.
- **Root Cause**: Pakistan PTA SRD/IoT regulations authorize **433.05-434.79 MHz** and **920-925 MHz** for license-exempt low-power operation. 868 MHz is not license-exempt in Pakistan.
- **Solution**: Configure transceivers to **923.0 MHz** (mid-band of the 920-925 MHz license-exempt allocation).

### 9. Heltec V3 OLED & GPS Power Switching (`Vext` Rail)
- **Symptom**: Heltec OLED screen stays completely dark and GPS board LED does not light up.
- **Root Cause**: The OLED display and `Ve` (Vext) power header on Heltec V3 are powered through a PMOS switch gated by `GPIO36`.
- **Solution**: Code must assert `GPIO36` **LOW** (`digitalWrite(Vext, LOW)`) and allow a 100 ms power stabilization delay before initializing I2C or GPS UART.

---

*CubeSat Engineering Mission Documentation — All rights reserved.*
