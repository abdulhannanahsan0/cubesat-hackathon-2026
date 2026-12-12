# Task 3 — Establishing the Payload Chain (ESP-NOW + Wi-Fi)

Time-tagged imaging on the tabletop CubeSat: the ground plans a capture,
the OBC executes it on time with its ADCS state, the Pi 5 stores the product,
negotiates the RF channel with the OBC, sends the image or live video to the
ground over Wi-Fi, and hands the channel back so TM/TC resumes.

All TM/TC now runs over **ESP-NOW** (the SX1262 LoRa driver is gone); images,
video and the live ADCS side channel run over **Wi-Fi**.

## Architecture

```
 Ground laptop                         Tabletop CubeSat
 ┌──────────────────────────┐         ┌───────────────────────────────────────────────┐
 │ GDS server.py :8000      │  USB    │ ESP32 OBC (ESP-IDF)                           │
 │  payload_chain.html ─────┼──────── │  payload_chain.c  ── time-tag, ADCS snapshot, │
 │  /api/live/stream (proxy)│ Ground  │                      channel arbitration      │
 │  /api/live/adcs   (proxy)│ Heltec  │  heltec_link_task ── pause/buffer/replay TM   │
 │  POST /api/payload/image │  ESP-NOW│        │ UART2                 │ UART1        │
 └───────────▲──────────────┘ ◄──────►│  Sat Heltec (ESP-NOW)    Raspberry Pi 5       │
             │                ch 1..13│                          sat_payload daemon   │
             │        Wi-Fi (AP)      │                          camera + SD card     │
             └────────────────────────┼──────── image push / MJPEG :8081 / ADCS ─────┘
```

## The seven steps, as implemented

| # | Requirement | Where |
|---|---|---|
| 1 | Ground commands imaging *15 s later* over the radio | `TC SCHEDULE_IMAGING <delay_s> <mode> <dur_s>` (TC 0x54) → ESP-NOW. `ground_station_heltec/tc_builder.cpp`, button on `payload_chain.html` |
| 2 | OBC waits, commands the Pi and passes ADCS at the time of imaging | `OBC_Firmware/main/payload_chain.c`: FreeRTOS task fires at T+delay, freezes quaternion, roll/pitch/yaw, body rates and OBC time, sends `CAPTURE_OPTICAL` / `STREAM_VIDEO` with them |
| 3 | Pi takes the image and stores it on its own card | `sat_payload/imaging/optical_controller.py`: image + `_meta.json` (incl. ADCS) under `mission_data/` |
| 4 | Pi negotiates with the OBC to free the channel | New ICD frames `CHANNEL_REQ` → `CHANNEL_GRANT`. EXCLUSIVE policy: OBC emits a HANDOVER event, flushes, sends `LINK_CTRL suspend` (APID 0x7F0) to the Heltec, then buffers TM onboard (192-packet ring) |
| 5 | Pi transmits the image to ground | `downlink/ground_push.py` (still / recorded clip, metadata in `X-Meta`), `imaging/video_streamer.py` (live MJPEG, 12 fps, ADCS overlay) |
| 6 | Pi frees the channel, OBC resumes TM/TC | `CHANNEL_RELEASE` → `LINK_CTRL resume`, buffered TM replayed, `CHANNEL_RESUMED` event (with number replayed). Grant has a deadline: the OBC revokes it if the Pi never releases |
| 7 | Ground displays the image with ADCS parameters | `payload_chain.html`: product + ADCS-at-imaging table, live video, chain progress, event log |
| Bonus | ADCS and payload streamed without interrupting ADCS | (a) While the Pi holds the channel the OBC streams ADCS to it at 5 Hz (`ADCS_UPDATE`), shown live on the ground via the payload's Wi-Fi even when ESP-NOW is paused. (b) `TC CHANNEL_POLICY 1` (SHARED): ESP-NOW TM keeps flowing during video |

Judging KPIs: **video streamed to and displayed on the laptop** (live MJPEG +
replayable clip) and **video + telemetry on the laptop** (attitude from two
independent paths side by side, plus burnt into every frame).

## Protocol additions

ESP-NOW frame (both Heltecs): `'C' 'S' NET_ID SEQ | CCSDS packet` (≤ 250 B).
The ground Heltec learns the satellite's MAC from its first frame and then
uses unicast (MAC-level ACK + retries).

Pi ↔ OBC ICD (same `AA 55` framing and CRC as before):

| Type | Dir | Payload |
|---|---|---|
| 0x08 CHANNEL_REQ | Pi→OBC | u8 kind (1 file, 2 video), u32 bytes, u16 est_s |
| 0x09 CHANNEL_GRANT | OBC→Pi | u8 granted, u8 policy (0 excl, 1 shared), u16 max_s |
| 0x0A CHANNEL_RELEASE | Pi→OBC | u8 result, u32 bytes_sent |
| 0x0B ADCS_UPDATE | OBC→Pi | u32 t_s, u16 t_ms, i16 q[4]·16384, i16 rpy·100, i16 gyro·16, u8 valid |

New telecommands: `0x54 SCHEDULE_IMAGING`, `0x55 CHANNEL_POLICY`.
New PUS S5 events: `0x0060` scheduled, `0x0061` fired, `0x0062` hand-over,
`0x0063` resumed (p1 = TM packets replayed), `0x0064` denied, `0x0065` failed.

## Setup on the hardware

1. **Wi-Fi.** Run a hotspot/AP the Pi and the ground laptop both join. Note the laptop's IP.
2. **ESP-NOW channel.** Both `cubesat_heltec/config.h` and `ground_station_heltec/config.h`:
   `ESPNOW_CHANNEL` and `ESPNOW_NET_ID` must match.
   * Baseline (EXCLUSIVE hand-over): set the AP and ESP-NOW to the *same* channel.
   * Bonus (SHARED): put ESP-NOW on a non-overlapping channel (1/6/11) away from the AP.
3. **Flash**: `pio run -t upload` in `cubesat_heltec/` and `ground_station_heltec/`;
   `idf.py build flash` in `OBC_Firmware/` (adds `payload_chain.c`).
4. **Pi**: in `sat_payload/config/payload_config.json` set `downlink.ground_url`
   to `http://<laptop-ip>:8000`. Install `python3-opencv python3-serial`. Start
   `main_payload_service.py`.
5. **Ground**: `PI_WIFI_HOST=<pi-ip> python3 server.py`, open
   `http://localhost:8000/payload_chain.html`.

### Demo script (≈ 2 min)
1. Show the channel badge `TMTC` and live attitude in the right-hand table (ESP-NOW).
2. Policy *Exclusive* → product *Still image*, delay 15 → **Uplink plan**. Countdown runs.
3. At T-0: badge `FIRED` → `PAYLOAD_TX` (ESP-NOW TM goes quiet, as designed) → image appears with the ADCS-at-imaging table → `TMTC` again, event log shows how many buffered TM packets were replayed.
4. Product *Live video*, 15 s → live video with overlay; the left-hand attitude table keeps updating at 5 Hz through the payload even though ESP-NOW is paused.
5. Bonus: policy *Shared*, repeat 4 — both attitude tables update during the video.

## Rehearse without hardware

`sim/chain_sim.py` runs the real Pi daemon and the real GDS, with a simulated
OBC + ESP-NOW hop that follows the firmware's behaviour:

```bash
pip install numpy opencv-python-headless pyserial
python3 sim/chain_sim.py                     # interactive: open http://localhost:8000/payload_chain.html
python3 sim/chain_sim.py --auto still        # scripted run, prints a JSON report
python3 sim/chain_sim.py --auto video --policy shared --dur 8
```

## Test results (simulation, 8 Oct 2026) — `results/`

| Run | Outcome |
|---|---|
| Still, EXCLUSIVE (`report_still_exclusive.json`) | Fired on time; 34 KB image + ADCS metadata at ground; grant latency 0.31 s; TM outage 0.3 s; events SCHEDULED→FIRED→HANDOVER→RESUMED |
| Video, EXCLUSIVE (`report_video_exclusive.json`) | 120 frames @ 11.97 fps over 10 s through the ground proxy; payload ADCS live at ground during the outage; 21 TM packets buffered and replayed after hand-back |
| Video, SHARED (`report_video_shared.json`) | ESP-NOW TM age stayed 0.2–0.3 s throughout the stream (no interruption); clip pushed to ground |

Firmware build checks: `cubesat_heltec` and `ground_station_heltec` compile
(PlatformIO, Arduino-ESP32); `OBC_Firmware` compiles with ESP-IDF 5.x via
PlatformIO. **Not yet run on the real boards** — the RF hop, real camera
and timing on hardware still need a bench session.

## Fixes to existing code found while testing

* `sat_payload/comms/uart_interface.py`: frames were dispatched while the UART
  lock was held and every reply takes the same lock — the payload deadlocked
  on its first command. Dispatch now happens after the lock is released.
* `sat_payload/core/command_manager.py`: duplicate filter keyed on sequence
  number only; the OBC restarts that counter at boot, so after an OBC reset
  commands were silently dropped as "duplicates". Now keyed on seq + content.
* `optical_controller.py` / `video_streamer.py`: a camera that opens but never
  delivers frames cost ~10 s per read (60 s per capture); now fails over to the
  test pattern after the first timeout.
