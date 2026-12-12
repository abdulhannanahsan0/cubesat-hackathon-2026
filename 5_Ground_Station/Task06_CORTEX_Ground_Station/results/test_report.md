# Task 6 end-to-end test against the mock CORTEX server

Run 2026-12-12 22:47:10 · **28/28 checks passed**

Requirement groups: 1 connectivity · 2 control · 3 monitoring · 4 telecommand · 5 telemetry · 6 runtime JSON configuration · 7 simultaneous operation · 8 failure handling

| # | Check | Result | Evidence |
|---|---|---|---|
| 1 | Four independent TCP clients connect on four configured ports | PASS | `{'control': 'CONNECTED@13000', 'monitoring': 'CONNECTED@13001', 'telecommand': 'CONNECTED@13002', 'telemetry': 'CONNECTED@13003'}` |
| 2 | Control: valid configuration -> server ACK | PASS | `{'outcome': 'OK', 'type': 'ACK', 'body': {'applied': {'TM_FRAME_RATE_HZ': 20, 'MODULATION': 'QPSK'}}, 'rtt_ms': 0.4}` |
| 2 | Control: invalid value (sent anyway) -> server NACK displayed | PASS | `MODULATION: invalid value '8PSK'` |
| 2 | Control: out-of-range value caught locally before sending | PASS | `TC_BITRATE: 999999 outside 100..64000` |
| 3 | Monitoring: request -> parameters returned | PASS | `{'TM_BITRATE': 9600, 'TC_BITRATE': 2000, 'CARRIER_FREQ_HZ': 437500000, 'MODULATION': 'QPSK', 'TM_FRAME_RATE_HZ': 20, 'SPACECRAFT_ID': 171, 'UPTIME_S': 0.1, 'CAR` |
| 3 | Monitoring: invalid request -> NAK distinguished | PASS | `unknown parameter(s): NO_SUCH_PARAM` |
| 3 | Monitoring: no response -> TIMEOUT distinguished | PASS | `no response within 1.5s` |
| 4 | TC: segment generated and sent -> server ACK | PASS | `16 B, rtt 0.3 ms` |
| 4 | TC: frame generated and sent -> server ACK | PASS | `23 B, rtt 0.2 ms` |
| 4 | TC: cltu generated and sent -> server ACK | PASS | `42 B, rtt 0.3 ms` |
| 4 | TC: corrupted frame forced through -> server NACK | PASS | `FECF (CRC) mismatch` |
| 4 | TC: truncated CLTU rejected locally (tail missing) | PASS | `missing tail sequence; code blocks are not a multiple of 8 octets` |
| 4 | TC: non-hex input rejected | PASS | `not valid hexadecimal` |
| 5 | TM: start monitoring -> ACK | PASS | `{'outcome': 'OK', 'type': 'ACK', 'body': {'streaming': True}, 'rtt_ms': 1.5}` |
| 5 | TM: frames received and validated (20 Hz set via Control) | PASS | `{'frames': 79, 'valid': 73, 'invalid': 6, 'gaps': 8, 'last_error': 'CRC error'}` |
| 5 | TM: corrupted / truncated frames detected, not displayed | PASS | `6 invalid: CRC error` |
| 5 | TM: frame-counter gaps detected | PASS | `8 gaps` |
| 5 | TM: 5 configured parameters extracted + engineering conversion | PASS | `{'Battery Voltage': '802->8.02 V OK', 'Temperature': '806->40.6 °C OK', 'Battery Current': '-247->-0.247 A OK', 'Solar Array Power': '2.120065212249756->2.12 W ` |
| 5 | TM: parameter status evaluated (OK / LIMIT) | PASS | `['OK']` |
| 6 | Config: 10-parameter JSON loaded at runtime, 10 parameters decoded (no restart) | PASS | `['Battery Voltage=8.03V', 'Temperature=38.9°C', 'Battery Current=-0.364A', 'Solar Array Power=2.00W', 'OBC Mode=NOMINAL', 'Uptime=54.242h', 'Wheel Speed=3784rpm` |
| 6 | Config: little-endian, bit-field and polynomial equation parameters | PASS | `{'Uptime': '54.242', 'Heater On': 'ON', 'PA Temperature': '20.0'}` |
| 6 | Config: inconsistent JSON rejected, previous definition kept | PASS | `configuration rejected: numberOfParameters=11 but 10 parameters defined` |
| 6 | Config: unsafe equation refused by the equation parser | PASS | `configuration rejected: Battery Voltage: construct not allowed in '__import__('os').system('x')'` |
| 7 | Simultaneous: TC + Monitoring + Control while TM streams | PASS | `{'mon': 'OK', 'tc': 'OK', 'ctl': 'OK', 'tm_during': 5}` |
| 5 | TM: stop monitoring -> ACK and stream stops | PASS | `{'outcome': 'OK', 'type': 'ACK', 'body': {'streaming': False}, 'rtt_ms': 0.3}` |
| 8 | Communication failure reported when client is disconnected | PASS | `monitoring client not connected` |
| 8 | Server loss detected on every connection | PASS | `{'control': 'DISCONNECTED', 'monitoring': 'DISCONNECTED', 'telecommand': 'DISCONNECTED', 'telemetry': 'DISCONNECTED'}` |
| 8 | Automatic reconnection when the server returns | PASS | `{'control': 'CONNECTED', 'monitoring': 'CONNECTED', 'telecommand': 'CONNECTED', 'telemetry': 'CONNECTED'}` |
