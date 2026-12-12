"""
tc_builder.py — the ground Heltec's telecommand builder (ground_station_heltec/tc_builder.cpp)
in Python, byte for byte.

Normally the GS sends text ("TC PING 42") to the ground Heltec, which builds
the CCSDS/PUS TC packet and radios it. On the OBC bench link (OBC firmware env
"bench_usb", test only) there is no ground radio, so the laptop builds the
packet itself and sends it to the OBC as "TCPKT:<hex>".

    build("TC SET_TM_RATE 200 100") -> bytes        raises ValueError on a bad command
"""
import struct

APID_TC = 0x010
SVC_FUNCTION, SVC_HK = 8, 3
ACK_FLAGS = 0x01 | 0x08                      # acceptance + completion
_seq = 0

IDS = {"PING": 0x0A, "REBOOT_OBC": 0x01, "REBOOT_HELTEC": 0x02, "SAFE_MODE": 0x04, "SCHEDULE_IMAGING": 0x54,
       "ADCS_LOG": 0x47, "CHANNEL_POLICY": 0x55, "GPS_POWER": 0x06, "TIME_SYNC": 0x07, "PI5_CONTROL": 0x08,
       "SET_TM_RATE": 0x03, "REQUEST_HK": 0x09, "REQUEST_TM": 0x0B, "SDR_FREQ": 0x20, "SDR_RATE": 0x21,
       "SDR_GAIN": 0x22, "SDR_SCAN": 0x23, "SDR_RECORD": 0x24, "SDR_SPECTRUM": 0x25, "SET_MODE": 0x30,
       "EPS_RAIL": 0x31, "SET_BATT_THRESH": 0x32, "PI_POWER": 0x33, "GET_STATUS": 0x60, "CAPTURE_OPTICAL": 0x61,
       "CAPTURE_THERMAL": 0x64, "CAPTURE_FUSION": 0x70, "RECORD_VIDEO": 0x62, "START_COMINT": 0x65,
       "STOP_COMINT": 0x66, "START_LIVE_COMINT": 0x75, "STOP_LIVE_COMINT": 0x76, "START_SPECTRUM_SWEEP": 0x6E,
       "START_TRIGGER_REC": 0x6F, "SET_TEMP_THRESH": 0x6B, "START_THERM_MON": 0x6C, "STOP_THERM_MON": 0x6D,
       "RUN_MISSION_SEQ": 0x71, "ABORT_MISSION": 0x72, "ENTER_SAFE_MODE": 0x69, "EXIT_SAFE_MODE": 0x6A,
       "REQUEST_DATA_SVC": 0x67, "CLOSE_DATA_SVC": 0x68, "GET_MANIFEST": 0x73, "SHUTDOWN": 0x74,
       "CAM_CAPTURE": 0x50, "THERMAL_CAPTURE": 0x51, "CAM_INTERVAL": 0x52, "CAM_STOP": 0x53,
       "GET_FILE_LIST": 0x40, "DOWNLINK_FILE": 0x41, "SELF_TEST": 0x42, "GET_BOOT_INFO": 0x43,
       "SENSOR_RESET": 0x44, "MAG_SAMPLE": 0x46, "TX_ENABLE": 0x45, "ENABLE_TM": 0x0C}


def crc16(data, crc=0xFFFF):
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def packet(service, cmd_id, args=b""):
    global _seq
    data_len = 5 + len(args) + 2 - 1
    pkt = bytearray([(1 << 4) | (1 << 3) | ((APID_TC >> 8) & 0x07), APID_TC & 0xFF,
                     0xC0 | ((_seq >> 8) & 0x3F), _seq & 0xFF, data_len >> 8, data_len & 0xFF,
                     0x20 | ACK_FLAGS, service, cmd_id, 0x00, 0x01]) + bytes(args)
    _seq = (_seq + 1) & 0x3FFF
    return bytes(pkt + struct.pack(">H", crc16(pkt)))


def _int(s, default=0, base=10):
    """Arduino String.toInt / strtoul semantics: leading number, 0 if none."""
    s = (s or "").strip()
    try:
        return int(s, base) if base else int(s, 0)
    except ValueError:
        num = ""
        for c in s:
            if c.isdigit() or (c in "+-" and not num):
                num += c
            else:
                break
        return int(num) if num not in ("", "+", "-") else default


def _hk(cmd, toks):
    num = lambda i: _int(toks[i], base=0) if i < len(toks) else 0
    if cmd == "HK_ENABLE":
        return 5, bytes([num(0)])
    if cmd == "HK_DISABLE":
        return 6, bytes([num(0)])
    if cmd == "HK_REPORT":
        return 9, bytes([num(0) if toks else 0xFF])
    if cmd == "HK_ONESHOT":
        return 27, bytes([num(0)])
    if cmd == "HK_RATE":
        return 31, bytes([num(0)]) + struct.pack(">H", num(1))
    if cmd == "HK_GATE":
        return 140, bytes([1 if num(0) else 0])
    if cmd == "HK_DEFAULTS":
        return 141, b""
    if cmd in ("HK_PARAMS", "HK_SUBSYS", "HK_GROUP"):
        params = cmd == "HK_PARAMS"
        r = num(0) if params else num(1)
        act = 1 if (num(1) if params else num(2)) else 0
        b = bytes([0 if params else (1 if cmd == "HK_SUBSYS" else 2)]) + struct.pack(">H", r) + bytes([act])
        if params:
            ids = [int(x, 0) for x in (toks[2] if len(toks) > 2 else "").split(",") if x]
            b += bytes([len(ids)]) + b"".join(struct.pack(">H", i) for i in ids)
        else:
            b += bytes([num(0)])
        return 128, b
    return None


def build(line):
    line = line.strip()
    if not line.upper().startswith("TC "):
        raise ValueError("not a telecommand")
    rest = line[3:].strip()
    cmd, _, a = rest.partition(" ")
    cmd = cmd.upper()
    toks = a.split()
    if cmd.startswith("HK_"):
        r = _hk(cmd, toks)
        if r:
            return packet(SVC_HK, r[0], r[1])
    if cmd == "SET_LORA":
        raise ValueError("SET_LORA retired: the link is ESP-NOW")
    if cmd not in IDS:
        raise ValueError("unknown command " + cmd)
    t = lambda i, d=0: _int(toks[i], d) if i < len(toks) else d
    u32 = lambda v: struct.pack(">I", v & 0xFFFFFFFF)
    u16 = lambda v: struct.pack(">H", v & 0xFFFF)
    args = b""
    if cmd == "PING":
        args = u16(_int(a))
    elif cmd in ("SAFE_MODE", "GPS_POWER", "PI5_CONTROL", "SET_MODE", "SDR_SPECTRUM"):
        args = bytes([_int(a) & 0xFF])
    elif cmd == "SCHEDULE_IMAGING":
        delay, mode, dur = t(0), t(1, 0), t(2, 10) if len(toks) > 2 else 10
        if not (1 <= delay <= 3600) or mode > 1 or not (1 <= dur <= 120):
            raise ValueError("SCHEDULE_IMAGING <delay 1-3600 s> <mode 0|1> <duration 1-120 s>")
        args = u16(delay) + bytes([mode]) + u16(dur)
    elif cmd == "ADCS_LOG":
        args = u16(t(0)) + u16(t(1, 60) if len(toks) > 1 else 60) + bytes([t(2, 1) if len(toks) > 2 else 1])
    elif cmd in ("CHANNEL_POLICY", "PI_POWER", "TX_ENABLE"):
        args = bytes([1 if _int(a) else 0])
    elif cmd == "TIME_SYNC":
        ts = _int(a)
        if ts == 0:
            raise ValueError("TIME_SYNC requires non-zero UTC epoch timestamp")
        args = u32(ts)
    elif cmd == "SET_TM_RATE":
        if len(toks) >= 2:
            args = u16(int(toks[0], 16)) + u16(_int(toks[1]))
    elif cmd == "REQUEST_TM":
        args = u16(int(toks[0], 16) if toks else 0)
    elif cmd in ("SDR_FREQ", "SDR_RATE", "START_COMINT", "START_LIVE_COMINT", "START_TRIGGER_REC"):
        args = u32(_int(a))
    elif cmd == "SDR_GAIN":
        args = struct.pack(">b", _int(a))
    elif cmd == "SDR_SCAN":
        if len(toks) < 3:
            raise ValueError("SDR_SCAN needs <start> <stop> <step> in Hz")
        args = u32(t(0)) + u32(t(1)) + u16(t(2))
    elif cmd in ("SDR_RECORD", "RECORD_VIDEO", "START_THERM_MON", "CAM_INTERVAL"):
        args = u16(_int(a))
    elif cmd == "EPS_RAIL":
        args = bytes([t(0) & 0xFF, 1 if t(1) else 0])
    elif cmd == "SET_BATT_THRESH":
        args = u16(t(0)) + u16(t(1))
    elif cmd == "START_SPECTRUM_SWEEP":
        args = u32(t(0)) + u32(t(1))
    elif cmd == "SET_TEMP_THRESH":
        tf = float(a or 0) * 100.0
        args = struct.pack(">h", int(tf + (0.5 if tf >= 0 else -0.5)))
    elif cmd == "RUN_MISSION_SEQ":
        args = a.encode()[:32]
    elif cmd == "DOWNLINK_FILE":
        args = u16(t(0)) + u16(t(1))
    elif cmd == "SENSOR_RESET":
        args = bytes([_int(a, base=0) & 0xFF])
    elif cmd == "ENABLE_TM":
        if len(toks) >= 2:
            args = u16(int(toks[0], 16)) + bytes([_int(toks[1]) & 0xFF])
    return packet(SVC_FUNCTION, IDS[cmd], args)
