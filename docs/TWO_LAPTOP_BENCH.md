# Two-laptop Wi-Fi test bench (TEST SETUP ONLY - not the flight configuration)

```
 CubeSat                                              Ground
 ┌───────────────────────────────┐   Wi-Fi           ┌──────────────────────────┐
 │ ESP32 OBC (+ HW-290 sensors)  │◄═ CUBESAT-1 ═════►│ GS laptop                │
 │  bench_wifi firmware          │   TCP 4000:       │  server.py               │
 │  192.168.4.1                  │   TM down,        │  socket://192.168.4.1:4000│
 │        ▲ TCP 5000 (Pi ICD)    │   TC up as CLTUs  └──────────────────────────┘
 │ "Pi 5" laptop: run_payload_laptop.py (webcam = camera, products -> GS over Wi-Fi)
 └───────────────────────────────┘
```
The OBC makes its own network, so no router or internet is needed. Telecommands go up as full CCSDS CLTUs
(Task 4 chain: TC frame, randomizer, BCH) and the OBC decodes them (BCH single-error correction, SCID 0x123,
FECF check) before executing. Images/video and the live ADCS side channel go Pi-laptop -> GS directly over Wi-Fi.

## 1. Flash the ESP32 (once)
```
cd CubeSat_Fixed/OBC_Firmware
pio run -e bench_wifi -t upload            # boot log: "Wi-Fi network CUBESAT-1 (password set by AP_PASS in main/bench_wifi.c) up"
```
The ESP32 can be powered from either laptop's USB (or a power bank). Its USB console still works too.

## 2. Both laptops: join Wi-Fi **CUBESAT-1**, the password set by `AP_PASS` in `1_OBC_ESP32/main/bench_wifi.c`
They get 192.168.4.2, .3, ... Note the GS laptop's address (`ip -4 addr` / `ipconfig`).
(Joining drops your normal internet on that laptop while the test runs.)

## 3. GS laptop
```
cd CubeSat_Fixed/ground_station_dashboard
python3 server.py socket://192.168.4.1:4000          # open http://localhost:8000
```
Header shows "Test bench"; send TIME_SYNC, then use the console as usual (20 Hz live mode on Tasks 8-10).

## 4. Payload ("Pi 5") laptop
```
cd sat_payload
pip install numpy opencv-python-headless pyserial onnxruntime
python3 run_payload_laptop.py --gs <GS laptop IP, e.g. 192.168.4.2>
```
Then from the GS: Payload chain (Task 3) -> schedule imaging, or Telecommand -> CAPTURE_OPTICAL / THERMAL /
FUSION. Products arrive on the GS and are analysed automatically (Tasks 11-13). Thermal frames are synthetic
(no MLX90640 on a laptop).

## Checked on the bench (8 Oct)
* ESP32 Wi-Fi build boots, CUBESAT-1 visible (WPA2), TCP servers up.
* CLTU uplink on the real OBC: every TC decoded and executed; 1-bit error corrected; 2 errors in a codeblock
  and a wrong SCID rejected. OBC decoder host test 529/529.
* GS over `socket://` against the real OBC (via a local bridge): 44.7 frames/s, 0 CRC errors, 20 Hz live ADCS.
* Payload daemon over `socket://` against a stand-in OBC: command executed and acknowledged, telemetry flowing.
* **Not yet tested: the two laptops actually on CUBESAT-1** (joining it here would have cut the session's
  internet). If something fails, the ESP32's USB console prints which laptop connected from which address.

## Team setup
Both laptops and the ESP32 use the **Redmi Note 13 hotspot** (AP band 2.4 GHz, WPA2-PSK). Put its name and
password in `CubeSat_Fixed/OBC_Firmware/main/bench_wifi_creds.h` and flash `pio run -e bench_wifi -t upload`;
the OBC prints its address on the USB console.

## Variants
* Join an existing network instead: add `-DBENCH_WIFI_SSID=\"name\" -DBENCH_WIFI_PASS=\"pass\"` to the
  bench_wifi build_flags; the console then prints the OBC's address to use instead of 192.168.4.1.
* Send bare PUS packets instead of CLTUs: `GS_UPLINK=pus python3 server.py ...`.
* Flight build (Heltecs + ESP-NOW + Pi UART): `pio run -t upload` - reflash it before integration.
