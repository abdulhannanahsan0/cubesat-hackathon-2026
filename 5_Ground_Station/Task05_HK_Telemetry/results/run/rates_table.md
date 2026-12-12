# Task 5 run — measured acquisition rates and integrity

Run folder: `run` · 695 packets decoded (660 HK reports, 35 structure reports)

## Integrity

| Check | Result |
|---|---|
| CRC failures | 0 |
| Packet sequence gaps (packets evicted from the buffer during the outage) | 15 |
| Reports replayed from the onboard buffer | 69 |
| Reports flagged *source unavailable* | 2 |
| Reports carrying safety-critical parameters | 230 |
| Max difference, ground-reconstructed vs onboard acquisition time | 0.0 ms |

Samples acquired onboard but never received (evicted during the 30 s outage):

| Parameter | lost samples |
|---|---|
| GYRO_X | 56 |
| GYRO_Y | 56 |
| GYRO_Z | 56 |
| Q_W | 31 |
| Q_X | 31 |
| Q_Y | 31 |
| Q_Z | 31 |
| BOOT_COUNT | 3 |
| BUS_3V3 | 3 |
| EPS_STATUS | 3 |
| FREE_HEAP | 3 |
| PL_CPU_LOAD | 3 |
| PL_CPU_TEMP | 3 |
| PL_STATE | 3 |
| PL_STORAGE | 3 |
| RX_COUNT | 3 |
| SOLAR_I | 3 |
| TC_COUNT | 3 |
| TX_COUNT | 3 |
| UPTIME | 3 |

Safety-critical parameters with lost samples: **none**

## Measured acquisition frequency per configuration window

Windows start at each executed configuration telecommand (see tc_log.txt). Rate = (samples − 1) / (last − first acquisition time) inside the window, from ground-reconstructed timestamps; ± = jitter, the standard deviation of Δt. Each cell: **configured** rate (from the 3,10 structure reports the OBC downlinked) → measured rate. `off` = parameter deactivated or its group disabled.

| Window (s) | GYRO_X (Hz) | Q_W (Hz) | BATT_V (Hz) | BATT_TEMP (Hz) | OBC_TEMP (Hz) | SOLAR_I (Hz) | PL_CPU_TEMP (Hz) | RSSI (Hz) |
|---|---|---|---|---|---|---|---|---|
|    0.0 –   30.0 | **4** → 4.00 ±9ms | **4** → 4.00 ±9ms | **1** → 1.00 ±8ms | **1** → 1.00 ±8ms | **1** → 1.00 ±8ms | **0.2** → 0.20 ±6ms | **0.2** → 0.20 ±6ms | **1** → 1.00 ±8ms |
|   30.0 –   60.0 | **10** → 10.00 ±10ms | **4** → 4.00 ±10ms | **1** → 1.00 ±7ms | **1** → 1.00 ±7ms | **1** → 1.00 ±7ms | **0.2** → 0.20 ±10ms | **0.2** → 0.20 ±10ms | **1** → 1.00 ±7ms |
|   60.0 –   95.0 | **10** → 10.00 ±10ms | **2** → 2.00 ±9ms | **1** → 1.00 ±9ms | **1** → 1.00 ±9ms | **1** → 1.00 ±9ms | **0.2** → 0.20 ±8ms | **0.2** → 0.20 ±8ms | **1** → 1.00 ±9ms |
|   95.0 –  110.0 | **10** → 10.01 ±9ms | **2** → 2.00 ±10ms | **1** → 1.00 ±10ms | **1** → 1.00 ±10ms | **1** → 1.00 ±10ms | **0.2** → 0.20 ±0ms | off | **1** → 1.00 ±10ms |
|  110.0 –  115.0 | **10** → 9.98 ±11ms | **2** → 2.00 ±7ms | **1** → 1.00 ±10ms | **1** → 1.00 ±10ms | **1** → 1.00 ±10ms | **0.2** → window too short | **0.2** → window too short | **1** → 1.00 ±10ms |
|  115.0 –  175.0 | **4** → 3.06 ±1038ms | **2** → 1.49 ±1589ms | **1** → 1.00 ±9ms | **1** → 1.00 ±9ms | **1** → 1.00 ±9ms | **0.2** → 0.20 ±7ms | **0.2** → 0.20 ±7ms | **1** → 1.00 ±9ms |
|  175.0 –  190.0 | **4** → 4.01 ±11ms | off | **1** → 1.00 ±8ms | **1** → 1.00 ±8ms | **1** → 1.00 ±8ms | **0.2** → 0.20 ±0ms | **0.2** → 0.20 ±0ms | **1** → 1.00 ±8ms |
|  190.0 –  229.8 | **4** → 4.00 ±10ms | **2** → 2.00 ±8ms | **1** → 1.00 ±9ms | **1** → 1.00 ±9ms | **1** → 1.00 ±9ms | **0.2** → 0.20 ±15ms | **0.2** → 0.20 ±15ms | **1** → 1.00 ±9ms |

One-shot (3,27) reports: 185.0 s — Q_W, Q_X, Q_Y, Q_Z

## Configuration history (structure reports, 3,10)

| t (s) | cfg ver | SID | enabled | rate | samples/pkt | parameters |
|---|---|---|---|---|---|---|
| 1.0 | 1 | 1 | True | 4 Hz | 4 | Q_W, Q_X, Q_Y, Q_Z, GYRO_X, GYRO_Y, GYRO_Z |
| 1.0 | 1 | 2 | True | 1 Hz | 1 | BATT_V, BATT_I, BATT_TEMP, ADCS_MODE, OBC_TEMP, RSSI, LINK_STATUS |
| 1.0 | 1 | 3 | True | 0.2 Hz | 1 | SOLAR_I, BUS_3V3, EPS_STATUS, UPTIME, FREE_HEAP, TC_COUNT, BOOT_COUNT, TX_COUNT, RX_COUNT, PL_STATE, PL_CPU_TEMP, PL_STORAGE, PL_CPU_LOAD |
| 30.0 | 2 | 1 | True | 4 Hz | 4 | Q_W, Q_X, Q_Y, Q_Z |
| 30.0 | 2 | 2 | True | 1 Hz | 1 | BATT_V, BATT_I, BATT_TEMP, ADCS_MODE, OBC_TEMP, RSSI, LINK_STATUS |
| 30.0 | 2 | 3 | True | 0.2 Hz | 1 | SOLAR_I, BUS_3V3, EPS_STATUS, UPTIME, FREE_HEAP, TC_COUNT, BOOT_COUNT, TX_COUNT, RX_COUNT, PL_STATE, PL_CPU_TEMP, PL_STORAGE, PL_CPU_LOAD |
| 30.0 | 2 | 4 | True | 10 Hz | 10 | GYRO_X, GYRO_Y, GYRO_Z |
| 60.0 | 3 | 1 | True | 2 Hz | 2 | Q_W, Q_X, Q_Y, Q_Z |
| 60.0 | 3 | 2 | True | 1 Hz | 1 | BATT_V, BATT_I, BATT_TEMP, ADCS_MODE, OBC_TEMP, RSSI, LINK_STATUS |
| 60.0 | 3 | 3 | True | 0.2 Hz | 1 | SOLAR_I, BUS_3V3, EPS_STATUS, UPTIME, FREE_HEAP, TC_COUNT, BOOT_COUNT, TX_COUNT, RX_COUNT, PL_STATE, PL_CPU_TEMP, PL_STORAGE, PL_CPU_LOAD |
| 60.0 | 3 | 4 | True | 10 Hz | 10 | GYRO_X, GYRO_Y, GYRO_Z |
| 95.0 | 4 | 1 | True | 2 Hz | 2 | Q_W, Q_X, Q_Y, Q_Z |
| 95.0 | 4 | 2 | True | 1 Hz | 1 | BATT_V, BATT_I, BATT_TEMP, ADCS_MODE, OBC_TEMP, RSSI, LINK_STATUS |
| 95.0 | 4 | 3 | True | 0.2 Hz | 1 | SOLAR_I, BUS_3V3, EPS_STATUS, UPTIME, FREE_HEAP, TC_COUNT, BOOT_COUNT, TX_COUNT, RX_COUNT |
| 95.0 | 4 | 4 | True | 10 Hz | 10 | GYRO_X, GYRO_Y, GYRO_Z |
| 110.0 | 5 | 1 | True | 2 Hz | 2 | Q_W, Q_X, Q_Y, Q_Z |
| 110.0 | 5 | 2 | True | 1 Hz | 1 | BATT_V, BATT_I, BATT_TEMP, ADCS_MODE, OBC_TEMP, RSSI, LINK_STATUS |
| 110.0 | 5 | 3 | True | 0.2 Hz | 1 | SOLAR_I, BUS_3V3, EPS_STATUS, UPTIME, FREE_HEAP, TC_COUNT, BOOT_COUNT, TX_COUNT, RX_COUNT, PL_STATE, PL_CPU_TEMP, PL_STORAGE, PL_CPU_LOAD |
| 110.0 | 5 | 4 | True | 10 Hz | 10 | GYRO_X, GYRO_Y, GYRO_Z |
| 115.0 | 6 | 1 | True | 2 Hz | 2 | Q_W, Q_X, Q_Y, Q_Z |
| 115.0 | 6 | 2 | True | 1 Hz | 1 | BATT_V, BATT_I, BATT_TEMP, ADCS_MODE, OBC_TEMP, RSSI, LINK_STATUS |
| 115.0 | 6 | 3 | True | 0.2 Hz | 1 | SOLAR_I, BUS_3V3, EPS_STATUS, UPTIME, FREE_HEAP, TC_COUNT, BOOT_COUNT, TX_COUNT, RX_COUNT, PL_STATE, PL_CPU_TEMP, PL_STORAGE, PL_CPU_LOAD |
| 115.0 | 6 | 4 | True | 4 Hz | 4 | GYRO_X, GYRO_Y, GYRO_Z |
| 175.0 | 7 | 1 | False | 2 Hz | 2 | Q_W, Q_X, Q_Y, Q_Z |
| 175.0 | 7 | 2 | True | 1 Hz | 1 | BATT_V, BATT_I, BATT_TEMP, ADCS_MODE, OBC_TEMP, RSSI, LINK_STATUS |
| 175.0 | 7 | 3 | True | 0.2 Hz | 1 | SOLAR_I, BUS_3V3, EPS_STATUS, UPTIME, FREE_HEAP, TC_COUNT, BOOT_COUNT, TX_COUNT, RX_COUNT, PL_STATE, PL_CPU_TEMP, PL_STORAGE, PL_CPU_LOAD |
| 175.0 | 7 | 4 | True | 4 Hz | 4 | GYRO_X, GYRO_Y, GYRO_Z |
| 190.0 | 8 | 1 | True | 2 Hz | 2 | Q_W, Q_X, Q_Y, Q_Z |
| 190.0 | 8 | 2 | True | 1 Hz | 1 | BATT_V, BATT_I, BATT_TEMP, ADCS_MODE, OBC_TEMP, RSSI, LINK_STATUS |
| 190.0 | 8 | 3 | True | 0.2 Hz | 1 | SOLAR_I, BUS_3V3, EPS_STATUS, UPTIME, FREE_HEAP, TC_COUNT, BOOT_COUNT, TX_COUNT, RX_COUNT, PL_STATE, PL_CPU_TEMP, PL_STORAGE, PL_CPU_LOAD |
| 190.0 | 8 | 4 | True | 4 Hz | 4 | GYRO_X, GYRO_Y, GYRO_Z |
