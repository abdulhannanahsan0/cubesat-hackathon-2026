# Task 6 — CubeSat Multi-Client Ground Station for CORTEX

One application, four independent TCP/IP clients of the CORTEX server —
**Control, Monitoring, Telecommand, Telemetry** — with telemetry decoding and
display defined entirely by a JSON file.

```
python3 mock_server/cortex_mock.py --speedup 15 &   # simulated spacecraft behind a mock CORTEX
python3 cortex_gs.py --connect                       # GUI at http://127.0.0.1:8100 -> Telemetry -> Start TM
python3 cortex_gs.py --server 10.0.0.5 --connect
python3 tests/test_end_to_end.py          # 28 automated checks -> results/test_report.md
```

Python 3.9+, standard library only (no installs; works offline). The GUI is
a local web page because Tk is not guaranteed on the evaluation laptop.

> **The CORTEX ICD was not available while building this.** Framing, message
> codes and ports in `config/protocol.json` are placeholders. When the
> organisers' documents are issued, edit that file — the code reads every
> protocol constant from it. Verified only against our mock server.

## Architecture (the separation the brief asks for)

| Concern | Module |
|---|---|
| TCP/IP communication (connect, maintain, reconnect, terminate) | `gs/clients.py` → `LinkClient` |
| Protocol / message handling (framing, codes, encodings) | `gs/framing.py` + `config/protocol.json` |
| TC processing (BD segment, TC frame, CLTU build + validation) | `gs/tc_processing.py` |
| TM processing (frame validation, extraction) | `gs/tm_processing.py` |
| JSON configuration | `config/tm_config*.json`, loaded by `TmProcessor` |
| Telemetry decoding | `Parameter.extract` (types, endianness, bit fields) |
| Engineering conversion | `gs/equation.py` (safe parser, no `eval`) |
| GUI presentation | `gs/webui.py` + `web/index.html` |
| Application core (shared by GUI and tests) | `gs/app.py` |

Each client runs its own socket and reader thread, so all four operate
simultaneously. Every request ends in exactly one of: **OK**, **NACK**
(server rejected), **TIMEOUT** (no response), **COMM_FAILURE** (not
connected / socket error), **LOCAL_REJECT** (failed validation, not sent),
**INVALID_RESPONSE**. The GUI shows connection state per client (live
indicators that flash on traffic), TX/RX/error counters, and a full event log.

## Clients

* **Control** — form generated from `control_parameters` in protocol.json;
  local range checks (can be bypassed to show the server's NACK); shows ACK/NACK.
* **Monitoring** — request any names or `ALL`; distinguishes valid response,
  invalid request (NAK), communication failure and timeout.
* **Telecommand** — BD command segment, TC transfer frame or complete CLTU:
  paste hex, or generate all three from PUS fields (APID, service, subtype,
  data, SCID, VCID, MAP, FSN, randomisation). Validated before sending (packet
  length/CRC, frame header/FECF, CLTU start/tail/BCH + embedded frame);
  history of every transmission with its outcome.
* **Telemetry** — start/stop the stream; each frame is checked (length, sync
  marker, CRC, frame-counter gaps). Frames that fail are counted but never
  displayed. Parameters are extracted, converted and shown with name,
  engineering value, unit, raw value (dec + hex), status (OK / LIMIT /
  INVALID / STALE) and time since last update.

## Runtime-configurable telemetry

```json
{"name": "Battery Voltage", "position": 20, "length": 2, "dataType": "UInt16",
 "endianness": "big", "equation": "RAW * 0.01", "unit": "V",
 "display": {"format": "{:.2f}", "min": 6.0, "max": 8.4, "group": "EPS"}}
```

`numberOfParameters`, name, id, position, length, dataType (UInt8…Int32,
Float32/64), endianness, optional `bitOffset`/`bitLength`, equation (any
arithmetic in `RAW`, conditionals, `sqrt/log/exp/sin/cos/abs/min/max/round`),
unit, display format, limits, enum labels, group. Loading a new file (preset
list or file picker) rebuilds the display — 5 parameters become 10 with no
restart. A file that is inconsistent (count mismatch, field outside the
frame, length/type mismatch, unsafe equation) is rejected and the previous
definition stays active.

## Results — `results/`

* `test_report.md`: **28/28 checks pass** — connectivity on four ports;
  Control ACK, server NACK and local rejection; Monitoring response, NAK and
  timeout; all three TC levels ACKed, corrupted frame NACKed by the server,
  truncated CLTU and bad hex rejected locally; TM start/stop, CRC-corrupted
  and truncated frames detected, counter gaps detected, 5 → 10 parameters
  at runtime incl. little-endian, bit-field and polynomial conversions;
  simultaneous TC + Monitoring + Control during TM; COMM_FAILURE when
  disconnected; server loss detected on all four links and automatic
  reconnection when it returns.
* `gui_*.png`: screenshots of the running GUI against the mock server.

## Adapting to the real CORTEX server (evaluation day)

1. Read the issued ICD; set `framing` (preamble/postamble, length-field size and
   what it counts, type-field size, byte order), `messages` (codes) and `ports`.
2. TC and TM bodies are already raw binary. Control and Monitoring bodies are
   JSON in this build; if the ICD defines binary parameter tables instead,
   only two functions change — `ControlClient.set_config` and
   `MonitoringClient.query` (body builders) and the matching response parsing.
3. Put the supplied TM frame format and parameters into a `tm_config` JSON and
   load it from the Telemetry tab.
4. Point *Connections → Server IP* at the server and **Connect all**.

## Mission-control features (beyond the brief)

Modelled on Yamcs, OpenC3 COSMOS and NASA Open MCT, so the station looks and behaves like
an operational one. All offline, no libraries.

| Page | What it shows |
|---|---|
| Header | UTC, mission elapsed time, spacecraft mode, AOS/LOS, elevation, TM rate, four CORTEX link lights, alarm counters (flash until acknowledged) |
| Overview | 3D attitude, ground track, limit-coloured gauges, live plots, alarms, command history, events |
| Attitude (ADCS) | 3U CubeSat model rotated by the downlinked quaternion (slerp-smoothed, drag/zoom), Euler angles, body rates, tumble indicator, field magnitude |
| Orbit & pass | offline world map, ground track, footprint, station visibility circle, elevation/azimuth/range/Doppler |
| Plots | grouped strip charts + custom plots, hover readout, pause, CSV export |
| Limits & alarms | Yamcs-style WARN/CRIT alarms, latched until acknowledged, stale-parameter detection |
| Telecommand | command database (`config/commands.json`) -> PUS -> segment -> frame -> CLTU with preview; ARM/EXECUTE for critical commands; history QUEUED -> SENT -> ACK -> VERIFYING -> **EXECUTED, verified in telemetry**; raw-hex sender kept |
| Packet viewer | hex dump of each received frame with parameter fields labelled |

All of it is driven by the TM JSON: `config/tm_cubesat.json` adds two-level `limits`, enum
`alarm` states and a `views` block naming the parameters for the attitude, orbit, gauge
and plot displays. Without `views` (e.g. `tm_config.json`) the GUI falls back to the
generic parameter grid. The mock server's spacecraft (`mock_server/spacecraft_sim.py`:
orbit, eclipse/power/thermal, tumbling attitude, field, RSSI) executes received
telecommands, so commanded changes appear in telemetry. "AOS" means TM is arriving over
the tabletop link; the orbit page shows whether the simulated satellite is really above
the horizon. Screenshots: `results/mcc_*.png`. The first GUI is kept as `web/index_v1.html`.
