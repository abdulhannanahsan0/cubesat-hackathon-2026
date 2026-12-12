# Task 5 — Onboard Housekeeping Telemetry Acquisition, Scheduling and Packetization

A PUS service 3 housekeeping (HK) function for the OBC: parameters from five
subsystems are acquired at independent, ground-configurable rates, grouped
into PUS reports by rate, buffered when the downlink is unavailable, and
protected so that safety-critical telemetry is never lost or slowed.

The **same C code** (`CubeSat_Fixed/OBC_Firmware/main/hk/hk_sched.c`) runs on
the ESP32 OBC (FreeRTOS task `hk_task`) and in a host test harness that drives
it with simulated subsystems and a scripted list of ground telecommands.

```
 db/hk_param_db.json ──gen_param_db.py──► OBC_Firmware/main/hk/hk_param_db.h
         │                                          │
         │                       ┌──────────────────┴─────────────────────┐
         │                       │ hk_sched.c  (portable, no RTOS calls)  │
         │                       │  acquisition scheduler  (absolute time)│
         │                       │  per-group sample buffers (super-comm.)│
         │                       │  PUS 3,25 / 3,10 packetizer            │
         │                       │  outage ring, critical-last eviction   │
         │                       │  TC validator (atomic, all-or-nothing) │
         │                       └───────┬──────────────────────┬─────────┘
         │                  hk_task.c (OBC, FreeRTOS)   host/hk_host_sim.c (PC)
         │                  real sensors, ESP-NOW TM    simulated EPS/ADCS/OBC/COMM/PL
         ▼
 ground/hk_decoder.py ── server.py → hk.html (live)  ·  analyze_run.py → rates, plots
```

## Parameter database (`db/hk_param_db.json`)

27 parameters across **EPS, ADCS, OBC, COMM, PAYLOAD** — id `(subsystem<<8)|n`,
type, unit, engineering scale, nominal range, maximum rate the source supports
and, for critical parameters, a minimum rate. Default groups:

| SID | Name | Rate | Parameters |
|---|---|---|---|
| 1 | ADCS_FAST | 4 Hz | Q_W, Q_X, Q_Y, Q_Z, GYRO_X, GYRO_Y, GYRO_Z |
| 2 | CORE | 1 Hz | BATT_V\*, BATT_I\*, BATT_TEMP\*, ADCS_MODE, OBC_TEMP\*, RSSI, LINK_STATUS |
| 3 | SLOW | 0.2 Hz | SOLAR_I, BUS_3V3, EPS_STATUS, UPTIME, FREE_HEAP, TC_COUNT, BOOT_COUNT, TX/RX_COUNT, PL_STATE, PL_CPU_TEMP, PL_STORAGE, PL_CPU_LOAD |

\* safety-critical. Supported rates: 0.1, 0.2, 0.5, 1, 2, 4, 5, 10 Hz.

## Telemetry packets (APID 0x120)

**HK report (3,25)** — self-describing, so the ground follows any regrouping:
`SID | config_version | rate_mHz | flags | n_params | n_samples | param ids… |
n_samples × (age_ms | values…)`. Flags: critical, replayed-from-buffer,
one-shot, source-unavailable. Each sample's acquisition time = packet time −
age, so timing survives buffering. Fast groups are super-commutated (a 4 Hz
group sends 4 samples per ~1 s packet; size-limited to the 128-byte OBC frame).

**Structure report (3,10)** — `SID | enabled | rate | config_version |
samples/packet | param ids…`, sent automatically after every configuration
change: this is the telemetry that "reflects the updated configuration".

## Telecommands (PUS service 3)

| TC | Data | Ground text command |
|---|---|---|
| (3,128) set rate of a parameter subset | selector (0 list / 1 subsystem / 2 SID), rate, activate, ids… | `HK_PARAMS <mHz> <0\|1> <pid,pid…>` · `HK_SUBSYS <ss> <mHz> <0\|1>` · `HK_GROUP <sid> <mHz> <0\|1>` |
| (3,31) set group rate | SID, rate | `HK_RATE <sid> <mHz>` |
| (3,5)/(3,6) enable / disable SID | SID | `HK_ENABLE` / `HK_DISABLE <sid>` |
| (3,9) report structures | SID / 0xFF | `HK_REPORT [sid]` |
| (3,27) one-shot report | SID | `HK_ONESHOT <sid>` |
| (3,140) downstream gate (test) | 0/1 | `HK_GATE <0\|1>` |
| (3,141) restore defaults | — | `HK_DEFAULTS` |

Changing the rate of a subset **moves** those parameters into a group of that
rate — an existing group at the same rate, or a newly allocated SID (4–8) —
so the change appears as a different PUS packet; emptied dynamic groups are
released. Every TC gets a PUS S1 acceptance and an execution report; failures
carry a reason code:

| Code | Rejected because… |
|---|---|
| 0x06 | wrong length |
| 0x20 | unknown SID |
| 0x21 | unknown / unavailable parameter |
| 0x22 | unsupported rate |
| 0x23 | rate above what the parameter's source allows |
| 0x24 | would deactivate, disable or slow safety-critical HK |
| 0x25 | no free SID for the regrouped subset |
| 0x26 | resulting group cannot fit one sample in a packet |
| 0x27 | conflicting request (duplicate parameter, bad selector) |

Validation runs on a scratch copy first: a rejected command changes nothing.

## Robustness

* **Scheduling** uses absolute due-times (`next += period`), so jitter never
  accumulates into drift; missed slots are counted as overruns, not burst.
* **No loss on reconfiguration**: partial sample buffers are flushed as a
  packet before any group changes.
* **Buffering**: if the downlink refuses a packet (ESP-NOW queue full, link
  paused by the Task 3 payload hand-over, or the test gate), packets go to a
  64-entry ring, flagged *replayed*, and are flushed oldest-first.
* **Priority**: when the ring overflows the oldest *non-critical* packet is
  evicted first; critical HK is dropped only if the ring holds nothing else.
  Critical parameters also cannot be deactivated or slowed below their floor.
* **Unavailable sources** (payload off, sensor absent) still produce a sample
  (value 0) with the packet flagged *source-unavailable*.

## Run it

```bash
./run_demo.sh            # gen DB -> build flight code for host -> run scenario -> analyse
```

`host/scenario.txt` is plain text (time, subtype, hex) — edit it live in front
of the jury. On the tabletop: the ground's `server.py` decodes APID 0x120,
logs every acquisition to `telemetry_archive/hk_acq_<date>.csv` and serves
`http://localhost:8000/hk.html` (live table + TC form).

## Results (`results/run/`, 230 s scripted scenario)

* **22 telecommands**: all valid ones executed; all 10 invalid ones rejected
  with the expected code (`tc_log.txt`).
* **Measured rates match the configuration in every window**: 10.00, 4.00,
  2.00, 1.00 and 0.20 Hz (±7–15 ms jitter from the 20–27 ms simulated RTOS
  tick) — `rates_table.md`, `acq_rate.png`.
* **Other streams unaffected by a change**: e.g. moving the gyros 4 → 10 Hz
  leaves the quaternion at 4 Hz and the CORE group at 1 Hz.
* **30 s downlink outage**: 101 packets buffered, the ring overflowed and 32
  non-critical packets were evicted — **0 critical packets lost**; BATT_V,
  BATT_I, BATT_TEMP and OBC_TEMP stayed at exactly 1.00 Hz at the ground.
* **Timing integrity**: ground-reconstructed acquisition times match the
  onboard acquisition log to 0.0 ms; 0 CRC failures.

OBC integration compiles (ESP-IDF via PlatformIO); not yet run on the board.
On the OBC two sources are not instrumented and report *unavailable*
(BUS_3V3, RSSI — the RSSI lives on the Heltec in APID 0x500); BATT_TEMP uses
the BMP180 next to the pack as a proxy.
