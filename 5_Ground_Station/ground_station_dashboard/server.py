#!/usr/bin/env python3
# =============================================================================
#  CUBESAT MISSION OPERATIONS CENTER — GROUND DATA SYSTEM (GDS)
#  ---------------------------------------------------------------------------
#  Telemetry & Telecommand server in the style of a NASA ground data system:
#
#    * Frame Synchronizer / Serial Front-End Processor (FEP)
#         auto-detects the Ground Station Heltec on /dev/ttyUSB* | /dev/ttyACM*
#    * Telemetry Processor
#         decodes JSON telemetry lines from the GS decoder AND raw CCSDS
#         space packets (RAW_CCSDS: hex dumps) with CRC-16-CCITT verification
#    * Command Uplink Processor
#         POST /api/command  -> serial "TC ..." lines to the GS transmitter
#    * Real-time distribution
#         Server-Sent Events on /events (telemetry | log | status | ack)
#    * Telemetry Archive
#         append-only JSONL in ./telemetry_archive/  (one file per session)
#    * REST endpoints
#         GET /api/telemetry   current decommutated state
#         GET /api/health      GDS health: MET, packet stats, CRC errors
#         GET /api/history     last N archived frames  (?n=100)
#
#  FIXES vs previous version:
#    * HTTPServer -> ThreadingHTTPServer. The old single-threaded server
#      dead-locked the moment one browser tab held the /events stream —
#      every other request (including commands) blocked forever.
#    * parse_ccsds_raw only understood APIDs 0x100/0x200/0x300 and never
#      verified the CRC; it now handles 0x400 (GPS), 0x500 (HK) and
#      0x600 (TC ACK) and rejects corrupted frames.
#    * Consistent locking around shared state; SSE queues cleaned up.
# =============================================================================

import os
import re
import sys
import json
import time
import glob
import struct
import hashlib
import shutil
import subprocess
import queue
import logging
import threading
from datetime import datetime, timezone, timedelta
from http.server import ThreadingHTTPServer, SimpleHTTPRequestHandler
from urllib.parse import urlparse, parse_qs, unquote, quote
import urllib.request
import urllib.error

# ---------------------------------------------------------------------------
#  Mission constants
# ---------------------------------------------------------------------------
MISSION_NAME   = "CUBESAT-1"
STATION_ID     = "GS-01 LHR"
HTTP_PORT      = int(os.environ.get("GDS_PORT", 8000))
SERIAL_BAUD    = 115200
ARCHIVE_DIR    = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                              "telemetry_archive")

# Bulk downlink goes over the payload's Wi-Fi server, not the LoRa link: a
# JPEG or a SigMF baseband is orders of magnitude too big for SF7 airtime.
# The catalogue is fetched straight from the Pi and proxied through here so
# the dashboard stays same-origin.
# 192.168.4.1 is the address the payload itself advertises when it is the
# access point (its _get_local_ip() falls back to exactly this, and its guide
# documents "WIFI_READY|IP=192.168.4.1:8080"). Overridable by env var and, at
# runtime, from the dashboard — the Pi's address depends on who is the AP, so
# hard-coding any single value is wrong more often than it is right.
PI_WIFI_HOST   = os.environ.get("PI_WIFI_HOST", "192.168.5.234")
PI_WIFI_PORT   = int(os.environ.get("PI_WIFI_PORT", "8080"))
PI_WIFI_TIMEOUT = 6.0        # manifest / status: small JSON, must fail fast
PI_WIFI_FILE_TIMEOUT = 120.0 # file bodies: a video is megabytes over Wi-Fi
PI_WIFI_CHUNK = 64 * 1024
# Task 3 live video: the payload's MJPEG server (video_streamer.py)
PI_MJPEG_PORT = int(os.environ.get("PI_MJPEG_PORT", "8081"))
# Downloaded payload products are also written here, so they land somewhere a
# person will actually look rather than only in the dashboard's own cache.
DOWNLOAD_DIR = os.environ.get(
    "GS_DOWNLOAD_DIR", os.path.expanduser("~/Downloads/cubesat_payload"))

APID_EPS_HEALTH   = 0x100
APID_ATTITUDE_NAV = 0x200
APID_PAYLOAD_DATA = 0x300
APID_GPS_POSITION = 0x400
APID_CUBESAT_HK   = 0x500
APID_TC_ACK       = 0x600
APID_OBC_HK       = 0x110
APID_SENSOR_RAW   = 0x210
# Pi 5 payload packets relayed by the OBC out of Artas's ICD.
APID_PAYLOAD_THERMAL_EVT = 0x310   # MLX90640 hotspot alert
APID_PAYLOAD_CMD_ACK     = 0x320   # 4-stage command lifecycle
APID_PAYLOAD_COMINT      = 0x330   # SDR detection + DOA bearing
APID_SUN_SENSOR          = 0x220   # ADS1115 photodiode coarse sun sensor

# 24-class ONNX modulation table — index order is Artas's AMC classifier and
# must stay byte-identical to MODULATION_CLASS_LIST in his protocol_codec.py.
MODULATION_CLASS_LIST = [
    "OOK", "4ASK", "8ASK", "BPSK", "QPSK", "8PSK", "16PSK", "32PSK",
    "16APSK", "32APSK", "64APSK", "128APSK", "16QAM", "32QAM", "64QAM",
    "128QAM", "256QAM", "AM-SSB-WC", "AM-SSB-SC", "AM-DSB-WC", "AM-DSB-SC",
    "FM", "GMSK", "OQPSK",
]

# Artas's CommandStatus / ExecutionState enums.
CMD_STATUS_NAMES = {0: "OK", 1: "INVALID_PARAM", 2: "BUSY_CONFLICT",
                    3: "DEVICE_ERROR", 4: "STORAGE_CRITICAL", 5: "TIMEOUT",
                    6: "UNKNOWN_COMMAND"}
EXEC_STATE_NAMES = {1: "RECEIVED", 2: "STARTED", 3: "RUNNING",
                    4: "COMPLETED", 5: "FAILED", 6: "TIMEOUT"}

APID_NAMES = {
    APID_EPS_HEALTH:   "EPS_HEALTH",
    APID_ATTITUDE_NAV: "ATTITUDE_NAV",
    APID_PAYLOAD_DATA: "PAYLOAD_DATA",
    APID_SENSOR_RAW:   "SENSOR_RAW",
    APID_GPS_POSITION: "GPS_POSITION",
    APID_CUBESAT_HK:   "CUBESAT_HK",
    APID_TC_ACK:       "TC_ACK",
    APID_OBC_HK:       "OBC_HK",
    APID_SENSOR_RAW:   "SENSOR_RAW",
    APID_SUN_SENSOR: "SUN_SENSOR",
}

T0_LAUNCH = time.time()          # GDS start = Mission Elapsed Time zero

MODE_NAMES = {0: "NOMINAL", 1: "SAFE", 2: "SURVIVAL"}

IMAGE_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "payload_images")
HERE_DIR = os.path.dirname(os.path.abspath(__file__))

def _find_tasks_dir(gds):
    """Folder holding the TaskNN_* trees: one level up in the submission layout
    (5_Ground_Station/), two levels up in the original Hackathon/CubeSat_Fixed layout."""
    for d in (os.path.join(gds, ".."), os.path.join(gds, "..", "..")):
        if os.path.isdir(os.path.join(d, "Task06_CORTEX_Ground_Station")):
            return os.path.abspath(d)
    return os.path.abspath(os.path.join(gds, "..", ".."))

def _find_payload_dir(tasks):
    """sat_payload / drone-detect-submission: beside the tasks, or in 4_Payload_Pi5/."""
    alt = os.path.join(tasks, "..", "4_Payload_Pi5")
    return os.path.abspath(alt) if os.path.isdir(alt) else tasks
TASKS_DIR = _find_tasks_dir(HERE_DIR)
TASK_RUN_DIR = os.path.join(HERE_DIR, "task_runs")
# interpreter for task analyses (needs numpy/matplotlib; detection also opencv + onnxruntime)
TASK_PYTHON = os.environ.get("TASK_PYTHON", sys.executable)
# Task 7 board (separate ESP32 + HW-290 on its own USB port) and Task 6 CORTEX client processes
TASK6_DIR = os.path.join(TASKS_DIR, "Task06_CORTEX_Ground_Station")
_cortex_procs = {}
_t7 = None


def t7_link():
    global _t7
    if _t7 is None:
        from t7_live import Task7Link
        _t7 = Task7Link(broadcast_event)
    return _t7


_live_adcs = None
_auto_ai = None
_singleton_lock = threading.Lock()      # products arrive on parallel HTTP threads


def live_adcs():
    """Tasks 8-10 running live (adcs_live.py)."""
    global _live_adcs
    with _singleton_lock:
        if _live_adcs is None:
            from adcs_live import LiveADCS
            _live_adcs = LiveADCS(broadcast_event)
    return _live_adcs


def auto_ai():
    """Tasks 11-13 on every downlinked product (ai_auto.py)."""
    global _auto_ai
    with _singleton_lock:
        if _auto_ai is None:
            from ai_auto import AutoAI
            os.makedirs(TASK_RUN_DIR, exist_ok=True)
            _auto_ai = AutoAI(IMAGE_DIR, TASK_RUN_DIR, TASK_PYTHON, os.path.join(HERE_DIR, "task_runner.py"),
                              broadcast_event, gds_log)
    return _auto_ai


def cortex_start(server_ip=None):
    """Start the Task 6 CORTEX client (and, without a server IP, the mock CORTEX server)."""
    out = {}
    for k, p in list(_cortex_procs.items()):
        if p.poll() is not None:
            _cortex_procs.pop(k)
    if not server_ip and "mock" not in _cortex_procs:
        _cortex_procs["mock"] = subprocess.Popen(
            [sys.executable, os.path.join(TASK6_DIR, "mock_server", "cortex_mock.py"), "--speedup", "15"],
            cwd=TASK6_DIR, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        time.sleep(1.0)
        out["mock"] = "started"
    if "client" not in _cortex_procs:
        cmd = [sys.executable, os.path.join(TASK6_DIR, "cortex_gs.py"), "--connect", "--no-browser"]
        if server_ip:
            cmd += ["--server", server_ip]
        _cortex_procs["client"] = subprocess.Popen(cmd, cwd=TASK6_DIR, stdout=subprocess.DEVNULL,
                                                   stderr=subprocess.DEVNULL)
        time.sleep(1.5)
        out["client"] = "started"
    out["running"] = {k: p.poll() is None for k, p in _cortex_procs.items()}
    return out


def cortex_stop():
    for p in _cortex_procs.values():
        p.terminate()
    _cortex_procs.clear()

# --- Sensor unit conversions to common units: accel mg | gyro dps | mag uT ---
def convert_raw_sensors(raw: dict) -> dict:
    """raw: pres, bno_a/bno_g/bno_m, mpu_a/mpu_g, mag, bmp_t, bmp_p (wire LSB).
    Returns per-sensor converted dict + merged triaxial (mean of live sources)."""
    pres = raw.get("pres", 0)
    have_bno = bool(pres & 0x01)
    have_bmp = bool(pres & 0x02)
    have_mpu = bool(pres & 0x04)
    have_mag = bool(pres & 0x08)
    mag_is_qmc = bool(pres & 0x20)
    heading_abs = bool(pres & 0x40)
    mag_age = raw.get("mag_age")

    def scale(v, k): return [round(x * k, 2) for x in v]

    # WHO_AM_I is what actually separates the parts. A GY-87/HW-123's IMU is an
    # MPU6050 and answers 0x68; a standalone MPU6500 answers 0x70. Reporting
    # both as "MPU9250" is what made two different boards look like one chip.
    IMU_NAMES = {0x68: "MPU6050 (GY-87/HW-123)", 0x70: "MPU6500",
                 0x60: "MPU6500 (clone)", 0x71: "MPU9250", 0x73: "MPU9255"}
    imu_addr = raw.get("imu_addr") or [0, 0]
    imu_who  = raw.get("imu_who")  or [0, 0]

    def imu_slot(i):
        if not imu_addr[i]:
            return None
        return {"chip": IMU_NAMES.get(imu_who[i], "unknown (0x%02X)" % imu_who[i]),
                "addr": "0x%02X" % imu_addr[i],
                "who_am_i": "0x%02X" % imu_who[i]}

    out = {
        # Yaw is magnetometer-referenced only when the BNO's fusion actually
        # runs a mag-referenced mode. Raw MAG_DATA reads zero during fusion on
        # this part — the mag is used internally, not exposed.
        "heading_absolute": heading_abs,
        "present": {"bno055": have_bno, "bmp180": have_bmp,
                    "mpu9250": (imu_slot(0)["chip"] if (have_mpu and imu_slot(0))
                                else ("HW-123 (MPU6050)" if have_mpu else False)),
                    "imu2": ((imu_slot(1)["chip"] if imu_slot(1) else "MPU6500") if (imu_slot(1) or bool(raw.get("imu2_a"))) else False),
                    "mag": ("QMC5883L" if mag_is_qmc else "HMC5883L") if have_mag else False},
        # BNO055: accel 1 LSB = 1 cm/s^2 -> mg = *1.01972 ; gyro 1/16 dps ; mag 1/16 uT
        "bno055": {
            "accel_mg": scale(raw.get("bno_a", [0,0,0]), 1.01972),
            "gyro_dps": scale(raw.get("bno_g", [0,0,0]), 1/16),
            "mag_uT":   scale(raw.get("bno_m", [0,0,0]), 1/16),
            # Seconds since that field reading was taken. Never 0 in flight:
            # no fusion mode on this BNO055 exposes raw MAG_DATA, so the value
            # comes from the last non-fusion (AMG) sample, not from this frame.
            "mag_age_s": mag_age,
        } if have_bno else None,
        # MPU9250: +/-2g -> mg = *1000/16384 ; +/-250dps -> dps = /131
        # Slot 0: whichever IMU answered first. Named from its own WHO_AM_I.
        "mpu9250": {
            "accel_mg": scale(raw.get("mpu_a", [0,0,0]), 1000/16384),
            "gyro_dps": scale(raw.get("mpu_g", [0,0,0]), 1/131),
            **(imu_slot(0) or {"chip": "HW-123 (MPU6050)", "addr": "0x68", "who_am_i": "0x68"}),
        } if have_mpu else None,
        # Slot 1: a second, physically different IMU at 0x69. Presence comes
        # from imu_addr[1] or imu2_a presence.
        "imu2": {
            "accel_mg": scale(raw.get("imu2_a", [0,0,0]), 1000/16384),
            "gyro_dps": scale(raw.get("imu2_g", [0,0,0]), 1/131),
            **(imu_slot(1) or {"chip": "MPU6500", "addr": "0x69", "who_am_i": "0x70"}),
        } if (imu_slot(1) or bool(raw.get("imu2_a"))) else None,
        # HMC 1090 LSB/G -> uT = *100/1090 ; QMC 12000 LSB/G -> uT = /120
        "mag": {
            "chip": "QMC5883L" if mag_is_qmc else "HMC5883L",
            "mag_uT": scale(raw.get("mag", [0,0,0]), (1/120) if mag_is_qmc else (100/1090)),
        } if have_mag else None,
        "bmp180": {
            "temp_c": round(raw.get("bmp_t", 0) / 100.0, 2),
            "pressure_pa": raw.get("bmp_p", 0),
            "pressure_hpa": round(raw.get("bmp_p", 0) / 100.0, 2),
        } if have_bmp else None,
    }

    # --- merged triaxial: mean of every live source, same units ---
    def merge(sources):
        srcs = [s_ for s_ in sources if s_]
        if not srcs:
            return None
        return [round(sum(v[i] for v in srcs) / len(srcs), 2) for i in range(3)]

    out["merged"] = {
        "accel_mg": merge([out["bno055"]["accel_mg"] if out["bno055"] else None,
                           out["mpu9250"]["accel_mg"] if out["mpu9250"] else None,
                           out["imu2"]["accel_mg"] if out.get("imu2") else None]),
        "gyro_dps": merge([out["bno055"]["gyro_dps"] if out["bno055"] else None,
                           out["mpu9250"]["gyro_dps"] if out["mpu9250"] else None,
                           out["imu2"]["gyro_dps"] if out.get("imu2") else None]),
        "mag_uT":   merge([out["bno055"]["mag_uT"] if out["bno055"] else None,
                           out["mag"]["mag_uT"] if out["mag"] else None]),
    }
    return out

# ---------------------------------------------------------------------------
#  Logging — NASA-ish event log format
# ---------------------------------------------------------------------------
logging.basicConfig(
    level=logging.INFO,
    format="%(asctime)s.%(msecs)03dZ | %(levelname)-5s | %(name)-8s | %(message)s",
    datefmt="%Y-%m-%dT%H:%M:%S",
)
logging.Formatter.converter = time.gmtime
log = logging.getLogger("GDS")

def met_string() -> str:
    """Mission Elapsed Time as +DDD:HH:MM:SS."""
    e = int(time.time() - T0_LAUNCH)
    d, r = divmod(e, 86400)
    h, r = divmod(r, 3600)
    m, s = divmod(r, 60)
    return f"+{d:03d}:{h:02d}:{m:02d}:{s:02d}"

# ---------------------------------------------------------------------------
#  Shared state
# ---------------------------------------------------------------------------
state_lock   = threading.Lock()
clients_lock = threading.Lock()
serial_lock  = threading.Lock()

clients_queue_list = []
serial_port_obj    = None

MODE_NAMES = {0: "NOMINAL", 1: "SAFE", 2: "SURVIVAL"}

telemetry_state = {
    "eps": None, "nav": None, "gps": None, "payload": None,
    "hk": None, "ack": None,
    "raw_sensors": None,          # per-sensor triaxial (APID 0x210)
    "imu_merged": None,           # merged accel/gyro/mag in common units
    "mode": None,                 # 0 NOMINAL / 1 SAFE / 2 SURVIVAL (eps_status bits 5-6)
    "lora_sf": 7, "lora_cr": 5, "lora_pwr": 14,
    "lora_pending": None,         # SF change handshake in progress
    "images": [],                 # payload image filenames, newest first "sensors": None,
    "mode": {"id": None, "name": "UNKNOWN"},
    "gs_radio": None,
    "last_raw_hex": "",
    "port_name": "DISCONNECTED",
    "port_connected": False,
    "packet_count": 0,
    "crc_errors": 0,
    "commands_sent": 0,
    # Uplink log: one entry per telecommand, updated in place when the
    # spacecraft's PUS S1 verification comes back. This is the record of what
    # the satellite actually RECEIVED and did, as opposed to what we sent.
    "command_log": [],
    "last_packet_time": 0,
    "mission": MISSION_NAME,
    "station": STATION_ID,
    "met": met_string(),
    # ---- Pi 5 payload, relayed from Artas's ICD ----
    "comint": None,          # last COMINT detection (APID 0x330)
    "thermal_alert": None,   # last hotspot alert (APID 0x310)
    "payload_cmds": [],      # command lifecycle, newest first (APID 0x320)
    "manifest": None,        # last fetched downlink catalogue
    "sun": None,             # coarse sun sensor (APID 0x220)
}

# ---------------------------------------------------------------------------
#  Telemetry archive (append-only JSONL, one file per GDS session)
# ---------------------------------------------------------------------------
os.makedirs(ARCHIVE_DIR, exist_ok=True)
os.makedirs(IMAGE_DIR, exist_ok=True)
try:
    os.makedirs(DOWNLOAD_DIR, exist_ok=True)
except OSError as _e:
    log.warning("Cannot create %s: %s", DOWNLOAD_DIR, _e)
_archive_path = os.path.join(
    ARCHIVE_DIR,
    datetime.now(timezone.utc).strftime("TLM_%Y%m%dT%H%M%SZ.jsonl"))
_archive_lock = threading.Lock()

PKT = timezone(timedelta(hours=5))          # Pakistan Standard Time, no DST

# One metadata line at the top of every archive so the file explains itself to
# whoever opens it later — mission, station, when it started, and which zone.
try:
    with open(_archive_path, "a") as _f:
        if _f.tell() == 0:
            _s = datetime.now(timezone.utc)
            _f.write(json.dumps({
                "source": "archive_header",
                "mission": MISSION_NAME, "station": STATION_ID,
                "started_utc": _s.isoformat(timespec="seconds"),
                "started_pkt": _s.astimezone(PKT).isoformat(timespec="seconds"),
                "date": _s.astimezone(PKT).strftime("%Y-%m-%d"),
                "tz": "PKT (UTC+05:00)",
                "note": "gds_utc is authoritative; gds_pkt/date/time_pkt are local.",
            }, separators=(",", ":")) + "\n")
except OSError:
    pass


def archive_frame(record: dict):
    record = dict(record)
    now_utc = datetime.now(timezone.utc)
    record["gds_utc"] = now_utc.isoformat(timespec="milliseconds")
    # Local time and a plain date alongside UTC. UTC stays authoritative for
    # anything computed; these exist so a person opening the archive months
    # later can tell when a frame was taken without converting time zones.
    local = now_utc.astimezone(PKT)
    record["gds_pkt"] = local.isoformat(timespec="milliseconds")
    record["date"] = local.strftime("%Y-%m-%d")
    record["time_pkt"] = local.strftime("%H:%M:%S")
    record["tz"] = "PKT (UTC+05:00)"
    record["met"] = met_string()
    try:
        with _archive_lock, open(_archive_path, "a") as f:
            f.write(json.dumps(record, separators=(",", ":")) + "\n")
    except OSError as e:
        log.error("Archive write failed: %s", e)

def read_history(n: int):
    try:
        with _archive_lock, open(_archive_path) as f:
            lines = f.readlines()[-n:]
        return [json.loads(l) for l in lines]
    except (OSError, json.JSONDecodeError):
        return []

# ---------------------------------------------------------------------------
#  Server-Sent Events fan-out
# ---------------------------------------------------------------------------
def broadcast_event(event_type: str, payload):
    msg = f"event: {event_type}\ndata: {json.dumps(payload)}\n\n"
    with clients_lock:
        dead = []
        for q in clients_queue_list:
            try:
                q.put_nowait(msg)
            except queue.Full:
                dead.append(q)
        for q in dead:
            clients_queue_list.remove(q)

def broadcast_telemetry():
    with state_lock:
        telemetry_state["met"] = met_string()
        snapshot = dict(telemetry_state)
    broadcast_event("telemetry", snapshot)

def gds_log(line: str):
    """Push a line to the dashboard's live event-log terminal."""
    broadcast_event("log", {"line": line, "time": time.strftime("%H:%M:%S", time.gmtime())})

# ---------------------------------------------------------------------------
#  CCSDS utilities
# ---------------------------------------------------------------------------
def crc16_ccitt(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


# ---------------------------------------------------------------------------
#  Sensor raw decommutation — converts each chip's native LSBs into SI units
#  and groups the triaxial channels so accel/gyro/mag from different sensors
#  land in one comparable structure.
# ---------------------------------------------------------------------------
# Telecommand id -> name, mirroring the TC_* defines in heltec_link_task.c.
# Without this an unsolicited verification logs as a bare "TC 0x42", which is
# unreadable in the uplink log — the operator has no way to tell which command
# the spacecraft actually acted on.
TC_NAMES = {
    0x01: "REBOOT_OBC",       0x02: "REBOOT_HELTEC",    0x03: "SET_TM_RATE",
    0x04: "SAFE_MODE",        0x05: "SET_LORA",         0x06: "GPS_POWER",
    0x07: "TIME_SYNC",        0x08: "PI5_CONTROL",      0x09: "REQUEST_HK",
    0x0A: "PING",             0x0B: "REQUEST_TM",       0x0C: "ENABLE_TM",
    0x20: "SDR_FREQ",         0x21: "SDR_RATE",         0x22: "SDR_GAIN",
    0x23: "SDR_SCAN",         0x24: "SDR_RECORD",       0x25: "SDR_SPECTRUM",
    0x30: "SET_MODE",         0x31: "EPS_RAIL",         0x32: "SET_BATT_THRESH",
    0x33: "PI_POWER",
    0x40: "GET_FILE_LIST",    0x41: "DOWNLINK_FILE",    0x42: "SELF_TEST",
    0x43: "GET_BOOT_INFO",    0x44: "SENSOR_RESET",     0x45: "TX_ENABLE",
    0x46: "MAG_SAMPLE",
    0x50: "CAM_CAPTURE",      0x51: "THERMAL_CAPTURE",  0x52: "CAM_INTERVAL",
    0x53: "CAM_STOP",
    0x60: "GET_STATUS",       0x61: "CAPTURE_OPTICAL",  0x62: "RECORD_VIDEO",
    0x64: "CAPTURE_THERMAL",  0x65: "START_COMINT",     0x66: "STOP_COMINT",
    0x67: "REQUEST_DATA_SVC", 0x68: "CLOSE_DATA_SVC",   0x69: "ENTER_SAFE_MODE",
    0x6A: "EXIT_SAFE_MODE",   0x6B: "SET_TEMP_THRESH",  0x6C: "START_THERM_MON",
    0x6D: "STOP_THERM_MON",   0x6E: "START_SPECTRUM_SWEEP",
    0x6F: "START_TRIGGER_REC", 0x70: "CAPTURE_FUSION",  0x71: "RUN_MISSION_SEQ",
    0x72: "ABORT_MISSION",    0x73: "GET_MANIFEST",     0x74: "SHUTDOWN",
    0x75: "START_LIVE_COMINT", 0x76: "STOP_LIVE_COMINT",
    0x54: "SCHEDULE_IMAGING", 0x55: "CHANNEL_POLICY", 0x47: "ADCS_LOG",
}


def tc_name(tc_id: int) -> str:
    return TC_NAMES.get(tc_id, "UNKNOWN")


def _hk_followup(cmd: str):
    """After an HK reconfiguration executes, ask for the structure reports so the GS shows the new
    groups and configured rates (PUS 3,9) - what an operator would do by hand."""
    def go():
        try:
            req = urllib.request.Request("http://127.0.0.1:%d/api/command" % HTTP_PORT, method="POST",
                                         data=json.dumps({"command": "TC HK_REPORT 255"}).encode(),
                                         headers={"Content-Type": "application/json"})
            urllib.request.urlopen(req, timeout=5).read()
        except Exception as e:
            log.debug("HK follow-up report failed: %s", e)
    if cmd.split()[1:2] and cmd.split()[1].upper() in ("HK_PARAMS", "HK_SUBSYS", "HK_GROUP", "HK_RATE",
                                                        "HK_ENABLE", "HK_DISABLE", "HK_DEFAULTS"):
        threading.Timer(0.8, go).start()


def record_verification(tc_id: int, subtype: int, failure: int):
    """Fold a PUS S1 report into the newest matching uplink log entry."""
    ok = subtype in (1, 7)
    stage = "accepted" if subtype in (1, 2) else "executed"
    fail = PUS_FAIL_CODES.get(failure, str(failure)) if not ok else None

    for e in telemetry_state["command_log"]:
        if e["id"] == tc_id or e["id"] is None:
            e["id"] = tc_id
            e[stage] = ok
            if ok:
                if e.get("executed") is None:
                    _hk_followup(e.get("cmd", ""))
                e["accepted"] = True
                e["executed"] = True
            if fail:
                e["failure"] = fail
            return

    telemetry_state["command_log"].insert(0, {
        "utc": datetime.now(timezone.utc).isoformat(timespec="seconds"),
        "cmd": "%s (unsolicited)" % tc_name(tc_id), "id": tc_id,
        "accepted": ok, "executed": ok, "failure": fail,
    })
    del telemetry_state["command_log"][60:]


def split_eps_status(status):
    """eps_status: bits0-4 sensor presence, bits5-6 OBC mode, bit7 time valid."""
    mode_id = (status >> 5) & 0x03
    return {
        "sensors": {
            "bno055":  bool(status & 0x01),
            "bmp180":  bool(status & 0x02),
            "mpu9250": bool(status & 0x04),
            "mag":     bool(status & 0x08),
            "mlx90640":bool(status & 0x10),
        },
        "mode_id": mode_id,
        "mode": MODE_NAMES.get(mode_id, "UNKNOWN"),
        # False means the timestamps are uptime since boot, not real UTC.
        "time_valid": bool(status & 0x80),
    }

# ---------------------------------------------------------------------------
#  Telemetry decommutation — JSON lines from the GS decoder
# ---------------------------------------------------------------------------
def parse_json_line(d: dict):
    now = time.time()
    # Free-text status from the board (bench GPS acquisition counters, the OBC
    # bridge's byte/frame tally). Surfaced in the dashboard log rather than
    # counted as a telemetry frame, which it is not.
    if d.get("type") == "INFO":
        gds_log(str(d.get("msg", ""))[:200])
        return
    if d.get("status") == "ok" and "lora" in d:
        with state_lock:
            telemetry_state["gs_radio"] = {**d["lora"],
                                           **d.get("stats", {}),
                                           "timestamp": now}
        broadcast_telemetry()
        return
    with state_lock:
        telemetry_state["last_packet_time"] = now
        telemetry_state["packet_count"] += 1

        # PUS S5 event report, arriving as JSON from the Heltec decoder.
        # (The raw-CCSDS path handles these too; this is the JSON equivalent.)
        if d.get("type") == "EVT":
            eid = d.get("id", 0)
            name = PUS_EVENTS.get(eid, "EVENT_0x%04X" % eid)
            p1, p2 = d.get("p1", 0), d.get("p2", 0)
            sev = d.get("sev", "INFO")
            detail = _describe_event(eid, p1, p2)
            telemetry_state.setdefault("events", [])
            telemetry_state["events"].insert(0, {
                "utc": datetime.now(timezone.utc).isoformat(timespec="seconds"),
                "seq": d.get("seq", 0),
                "severity": sev, "id": eid, "name": name,
                "label": EVENT_LABELS.get(eid, name.replace("_", " ").capitalize()),
                "p1": p1, "p2": p2, "detail": detail})
            del telemetry_state["events"][40:]
            gds_log("EVT [%s] %s %s" % (sev, name, detail))
            note_chain_event(eid, p1, p2, detail)

        if d.get("type") == "ACK":
            ST1 = {1: "ACCEPTED", 2: "ACCEPT_FAILED", 7: "EXECUTED", 8: "EXEC_FAILED"}
            record_verification(d.get("cmd", 0), d.get("subtype", 0), d.get("failure", 0))
            telemetry_state["ack"] = {
                "cmd": d.get("cmd", 0), "status": d.get("status", 0),
                "echo": d.get("echo", 0), "timestamp": now,
                "verdict": ST1.get(d.get("subtype"), ""),
                "failure": PUS_FAIL_CODES.get(d.get("failure", 0), ""),
            }
            ack = telemetry_state["ack"]
        else:
            ack = None

        if "eps" in d:
            e = d["eps"]
            st = split_eps_status(e.get("status", 0))
            telemetry_state["eps"] = {
                "bat_v": round(e.get("bat_v", 0) / 1000.0, 2),
                "bat_i": e.get("bat_i", 0),
                "sol": e.get("sol", [0] * 6),
                "obc_temp": round(e.get("obc_temp", 0) / 100.0, 1),
                "status": e.get("status", 0),
                "sensors": st["sensors"],
                # bit7: are the packet timestamps real UTC, or uptime since boot?
                "time_valid": st["time_valid"],
                "timestamp": now,
            }
            telemetry_state["mode"] = {"id": st["mode_id"], "name": st["mode"]}
        if "att" in d:
            a = d["att"]
            telemetry_state["nav"] = {
                "qw": round(a.get("qw", 16384) / 16384.0, 4),
                "qx": round(a.get("qx", 0) / 16384.0, 4),
                "qy": round(a.get("qy", 0) / 16384.0, 4),
                "qz": round(a.get("qz", 0) / 16384.0, 4),
                "lat": round(a.get("lat", 0) / 1e7, 6),
                "lon": round(a.get("lon", 0) / 1e7, 6),
                "alt": round(a.get("alt", 0) / 1000.0, 1),
                "fix": a.get("fix", 0),
                "timestamp": now,
            }
        if "gps" in d:
            g = d["gps"]
            telemetry_state["gps"] = {
                "lat": round(g.get("lat", 0) / 1e7, 6),
                "lon": round(g.get("lon", 0) / 1e7, 6),
                "alt": round(g.get("alt", 0) / 1000.0, 1),
                "spd": round(g.get("spd", 0) / 1000.0, 2),
                "sats": g.get("sats", 0),
                "fix": g.get("fix", 0),
                "timestamp": now,
            }
        if "obc_hk" in d:
            o = d["obc_hk"]
            telemetry_state["obc_hk"] = {
                "mounted": bool(o.get("sd_mounted", 0)),
                "file_index": o.get("sd_file", 0),
                "packets_written": o.get("sd_written", 0),
                "write_errors": o.get("sd_err", 0),
                "packets_dropped": o.get("sd_drop", 0),
                "free_mb": o.get("sd_free_mb", 0),
                "uptime_s": o.get("uptime", 0),
                "timestamp": now,
            }
        if "hk" in d:
            h = d["hk"]
            telemetry_state["hk"] = {
                "cs_rssi": h.get("cs_rssi", 0), "cs_snr": h.get("cs_snr", 0),
                "tx_cnt": h.get("tx_cnt", 0), "rx_cnt": h.get("rx_cnt", 0),
                "gps_st": h.get("gps_st", 0), "obc_st": h.get("obc_st", 0),
                "timestamp": now,
            }
        if "payload" in d:
            p = d["payload"]
            _prev_payload = telemetry_state.get("payload") or {}
            telemetry_state["payload"] = {
                "pi5_status": p.get("pi5", 0),
                "cpu_pct": p.get("cpu", 0),
                "mem_pct": p.get("mem", 0),
                "cpu_temp": round(p.get("cpu_temp", 0) / 100.0, 1),
                "sdr_active": p.get("sdr_on", 0),
                "sdr_freq": p.get("sdr_freq", 0),
                "sdr_rate": p.get("sdr_rate", 0),
                "timestamp": now,
            }
            # Thermal is NOT part of the payload's periodic telemetry — the Pi
            # sends 0/0/0 in these fields whether or not an MLX90640 exists.
            # Writing those zeros through unconditionally made "no camera"
            # indistinguishable from "camera reading 0 degrees", and the UI
            # tests `therm_max != null`, so an absent camera reported "reading".
            # A real frame never returns min == max == avg == 0, so treat that
            # exact triple as "no data" and keep whatever a capture ACK or a
            # hotspot alert last established.
            tmin, tmax, tavg = (p.get("therm_min", 0), p.get("therm_max", 0),
                                p.get("therm_avg", 0))
            if tmin or tmax or tavg:
                telemetry_state["payload"].update({
                    "therm_min": round(tmin / 100.0, 1),
                    "therm_max": round(tmax / 100.0, 1),
                    "therm_avg": round(tavg / 100.0, 1),
                    "therm_source": "periodic",
                })
            else:
                for k in ("therm_min", "therm_max", "therm_avg",
                          "therm_source", "therm_utc"):
                    if k in _prev_payload:
                        telemetry_state["payload"][k] = _prev_payload[k]
        if "sun" in d:
            s = d["sun"]
            ch = s.get("ch", [0, 0, 0, 0])
            az = s.get("az", 0)
            el = s.get("el", 0)
            flags = s.get("flags", 0)
            addr = s.get("addr", 0)
            telemetry_state["sun"] = {
                "ch_mv": ch,
                "azimuth": (az / 10.0) if (flags & 0x01) else None,
                "elevation": (el / 10.0) if (flags & 0x01) else None,
                "valid": bool(flags & 0x01),
                "eclipse": bool(flags & 0x02),
                "saturated": bool(flags & 0x04),
                "present": addr != 0 or any(c > 0 for c in ch),
                "i2c_addr": ("0x%02X" % addr) if addr else None,
                "timestamp": now,
            }
        # APID 0x210 per-sensor raw. This branch was `if False:` and called a
        # decode_sensor_raw() that does not exist, so raw_sensors stayed null
        # forever on the JSON path even while 0x210 frames arrived at 1 Hz.
        if "raw" in d:
            conv = convert_raw_sensors(d["raw"])
            conv["timestamp"] = now
            telemetry_state["raw_sensors"] = conv
            telemetry_state["sensors"]     = conv
            telemetry_state["imu_merged"]  = conv["merged"]

    apid_txt = d.get("apid", "ACK" if d.get("type") == "ACK" else "?")
    log.info("TLM frame apid=%s rssi=%s snr=%s", apid_txt, d.get("rssi"), d.get("snr"))
    archive_frame({"source": "json", "frame": d})
    if ack:
        broadcast_event("ack", ack)
    broadcast_telemetry()

# ---------------------------------------------------------------------------
#  Telemetry decommutation — raw CCSDS space packets (hex dumps)
# ---------------------------------------------------------------------------
# --- PUS (ECSS-E-ST-70-41 subset: S1, S3, S5, S17) ------------------------
PUS_TM_SEC_HDR_LEN = 11

PUS_SERVICES = {1: "VERIFICATION", 3: "HOUSEKEEPING", 5: "EVENT",
                8: "FUNCTION", 17: "TEST"}

PUS_SEVERITY = {1: "INFO", 2: "LOW", 3: "MEDIUM", 4: "HIGH"}

# Plain-English labels. The enum names above are the wire vocabulary; these
# are what an operator should read at a glance without decoding a bitmap.
EVENT_LABELS = {
    0x0001: "Spacecraft booted",       0x0002: "Operating mode changed",
    0x0003: "Mode change rejected",    0x0004: "Battery low",
    0x0005: "Battery critical",        0x0006: "Clock set",
    0x0010: "Sensor lost",             0x0011: "Sensor recovered",
    0x0012: "Sensor absent",           0x0013: "Magnetometer dead",
    0x0014: "I2C bus fault",           0x0015: "Magnetometer sampled",
    0x0016: "Magnetometer calibrated",
    0x0020: "Payload link lost",       0x0021: "Payload link up",
    0x0022: "Payload storage failure", 0x0030: "SDR started",
    0x0031: "SDR stopped",             0x0032: "Image captured",
    0x0040: "Telecommand rejected",    0x0050: "Radio link lost",
    0x0051: "Radio link up",
    0x0060: "Imaging scheduled",
    0x0061: "Imaging executed",
    0x0062: "Channel handed to payload",
    0x0063: "Channel returned to TM/TC",
    0x0064: "Channel request denied",
    0x0065: "Imaging failed",
    0x0070: "ADCS high-rate log started",
    0x0071: "ADCS high-rate log stopped",
}


PUS_EVENTS = {
    0x0001: "BOOT",                 0x0002: "MODE_CHANGE",
    0x0003: "MODE_REJECTED",        0x0004: "BATTERY_LOW",
    0x0005: "BATTERY_CRITICAL",     0x0006: "TIME_SET",
    0x0010: "SENSOR_LOST",
    0x0011: "SENSOR_RECOVERED",     0x0012: "SENSOR_ABSENT",
    0x0013: "BNO055_MAG_DEAD",      0x0014: "I2C_BUS_FAULT",
    0x0015: "MAG_SAMPLED",
    0x0016: "MAG_CALIBRATED",
    0x0020: "PI_LINK_LOST",         0x0021: "PI_LINK_UP",
    0x0022: "PI_STORE_FAIL",        0x0030: "SDR_STARTED",
    0x0031: "SDR_STOPPED",          0x0032: "IMAGE_CAPTURED",
    0x0040: "TC_REJECTED",          0x0050: "HELTEC_LINK_LOST",
    0x0051: "HELTEC_LINK_UP",
    0x0060: "IMAGING_SCHEDULED",
    0x0061: "IMAGING_FIRED",
    0x0062: "CHANNEL_HANDOVER",
    0x0063: "CHANNEL_RESUMED",
    0x0064: "CHANNEL_DENIED",
    0x0065: "IMAGING_FAILED",
    0x0070: "ADCS_LOG_STARTED",
    0x0071: "ADCS_LOG_STOPPED",
}

PUS_FAIL_CODES = {
    0: "-", 1: "ILLEGAL_APID", 2: "INCOMPLETE", 3: "CRC",
    4: "ILLEGAL_TYPE", 5: "ILLEGAL_SUBTYPE", 6: "ILLEGAL_DATA",
    7: "UNAVAILABLE",
    # Task 5 housekeeping service (OBC hk_sched.h)
    0x20: "HK: unknown SID", 0x21: "HK: unknown parameter", 0x22: "HK: unsupported rate",
    0x23: "HK: rate above a parameter's limit", 0x24: "HK: would drop or slow safety-critical HK",
    0x25: "HK: no free group", 0x26: "HK: group too large", 0x27: "HK: duplicate/conflicting request",
}

PUS_ST1 = {1: "ACCEPTED", 2: "ACCEPT_FAILED", 7: "EXECUTED", 8: "EXEC_FAILED"}


def parse_pus_tm_header(data: bytes):
    """PUS TM secondary header: version, service, subtype, counter, time."""
    if len(data) < 6 + PUS_TM_SEC_HDR_LEN:
        return None
    ver, svc, sub, ctr, t_s, t_ms = struct.unpack(">BBBHIH", data[6:6 + PUS_TM_SEC_HDR_LEN])
    return {"pus_version": ver >> 4, "service": svc, "subtype": sub,
            "counter": ctr, "t_s": t_s, "t_ms": t_ms}


# --- Task 5 housekeeping service (APID 0x120, PUS service 3) -----------------
# Packets are self-describing (each report lists its parameter ids), so the
# ground follows any regrouping commanded in flight. The parameter database
# only supplies names, types and units; it is the same JSON the OBC's C table
# is generated from.
APID_HK_SERVICE = 0x120
_HK_DIR = os.environ.get("HK_TOOLS", os.path.join(TASKS_DIR, "Task05_HK_Telemetry", "ground"))
try:
    sys.path.insert(0, _HK_DIR)
    from hk_decoder import HkDecoder
    _hk_decoder = HkDecoder()
except Exception as _e:            # tools folder missing: the rest of the GDS still runs
    _hk_decoder = None
    print("HK decoder unavailable (%s) — APID 0x120 will be shown raw" % _e)
_hk_times = {}                     # param -> recent acquisition times (measured rate)
_hk_csv = None


def hk_ingest(data: bytes):
    global _hk_csv
    d = _hk_decoder.decode(data) if _hk_decoder else None
    if not d:
        return False
    hk = telemetry_state.setdefault("hk_service", {"params": {}, "groups": {}, "packets": 0,
                                                   "replayed": 0, "config_version": 0})
    hk["packets"] += 1
    if d["kind"] == "structure":
        hk["groups"][str(d["sid"])] = {k: d[k] for k in ("sid", "enabled", "rate_mhz", "config_version",
                                                        "samples_per_packet", "params")}
        hk["config_version"] = max(hk["config_version"], d["config_version"])
        # Immediately update rate_cfg/sid for params in this group so the
        # "Configured" column in hk.html reflects the new rate without waiting
        # for the next data packet (which may be 10 s away at a slow rate).
        for name in d["params"]:
            if name in hk["params"]:
                hk["params"][name]["rate_cfg"] = d["rate_mhz"] / 1000
                hk["params"][name]["sid"] = d["sid"]
        # parameters no longer listed in any group are inactive
        listed = {p for g in hk["groups"].values() for p in g["params"]}
        for name, pv in hk["params"].items():
            pv["active"] = name in listed
    else:
        hk["config_version"] = max(hk["config_version"], d["config_version"])
        if "replayed" in d["flag_names"]:
            hk["replayed"] += 1
        if _hk_csv is None:
            path = os.path.join(ARCHIVE_DIR, "hk_acq_%s.csv" % datetime.now(timezone.utc).strftime("%Y%m%d"))
            new = not os.path.exists(path)
            _hk_csv = open(path, "a", buffering=1)
            if new:
                _hk_csv.write("t_acq_utc,sid,config_version,param,raw,eng,unit,flags\n")
        # Before TIME_SYNC the OBC stamps uptime-since-boot, not UTC: put such samples on the ground
        # clock (the newest sample of the packet ~= now), so they never look decades old.
        if d["samples"]:
            t_new = max(sm["t_acq"] for sm in d["samples"])
            if t_new < 1e9:
                off = time.time() - t_new
                for sm in d["samples"]:
                    sm["t_acq"] += off
        for smp in d["samples"]:
            for name, v in smp["values"].items():
                ts = _hk_times.setdefault(name, [])
                if ts and smp["t_acq"] < ts[-1] - 5:
                    ts.clear()                  # OBC time base jumped (reboot / TIME_SYNC): restart the rate estimate
                if "one-shot" not in d["flag_names"]:
                    ts.append(smp["t_acq"])
                    ts.sort()
                    del ts[:-20]
                rate = (len(ts) - 1) / (ts[-1] - ts[0]) if len(ts) > 2 and ts[-1] > ts[0] else None
                hk["params"][name] = {"eng": round(v["eng"], 4), "raw": v["raw"], "unit": v["unit"],
                                      "sid": d["sid"], "rate_cfg": d["rate_mhz"] / 1000,
                                      "rate_meas": round(rate, 3) if rate else None,
                                      "t": smp["t_acq"], "flags": d["flag_names"], "active": True}
                _hk_csv.write("%.3f,%d,%d,%s,%d,%.6g,%s,%s\n" % (
                    smp["t_acq"], d["sid"], d["config_version"], name, v["raw"], v["eng"], v["unit"],
                    "|".join(d["flag_names"])))
    broadcast_event("hk", hk)
    return True


# --- Task 3 payload chain: ground-side view of the hand-over state machine ---
CHAIN_EVENTS = {0x0060: "ARMED", 0x0061: "FIRED", 0x0062: "PAYLOAD_TX",
                0x0063: "TMTC", 0x0064: "TMTC", 0x0065: "TMTC"}


def note_chain_event(eid: int, p1: int, p2: int, detail: str):
    if eid not in CHAIN_EVENTS:
        return
    ch = telemetry_state.setdefault("payload_chain", {"state": "TMTC", "log": []})
    now = time.time()
    ch["state"] = CHAIN_EVENTS[eid]
    if eid == 0x0060:
        ch.update(plan=p2, fire_at=now + p1, delay_s=p1)
    elif eid == 0x0061:
        ch.update(plan=p2, mode="video" if p1 else "still", fired_at=now)
    elif eid == 0x0062:
        ch.update(policy="SHARED" if p1 else "EXCLUSIVE", grant_s=p2, handover_at=now)
    elif eid == 0x0063:
        ch.update(replayed=p1, resumed_at=now,
                  outage_s=round(now - ch.get("handover_at", now), 1))
    ch["log"] = ([{"t": now, "id": eid, "name": PUS_EVENTS.get(eid, eid), "detail": detail}]
                 + ch.get("log", []))[:20]
    broadcast_event("chain", ch)


def _describe_event(eid: int, p1: int, p2: int) -> str:
    """Turn the two generic event parameters into something an operator reads."""
    sensors = {
        1: "BNO055",
        2: "BMP180",
        4: "HW-123 (MPU6050)",
        8: "Magnetometer",
        16: "MLX90640",
        32: "ADS1115 sun sensor",
        256: "MPU6500",
    }
    modes = {0: "NOMINAL", 1: "SAFE", 2: "SURVIVAL"}
    if eid in (0x0010, 0x0011, 0x0012):
        names = [n for b, n in sensors.items() if p1 & b] or ["unknown sensor"]
        live = [n for b, n in sensors.items() if p2 & b]
        live_str = ", ".join(live) if live else "none"
        if eid == 0x0010:
            return "%s is now OFFLINE (remaining online: %s)" % ("+".join(names), live_str)
        elif eid == 0x0012:
            return "%s is ABSENT (OFFLINE)" % ("+".join(names))
        else:
            return "%s is now ONLINE (online sensors: %s)" % ("+".join(names), live_str)
    if eid == 0x0016:
        return "hard-iron offsets learnt (%s, smallest axis span %d uT) - heading now covers the full circle" % (
            "QMC" if p2 else "HMC", p1)
    if eid == 0x0015:
        return "%d of %d samples valid" % (p1, p2) if p2 else "sampled"
    if eid == 0x0001:
        return "reset reason %d, boot count %d" % (p1, p2)
    if eid == 0x0002:
        return "%s -> %s" % (modes.get(p1, p1), modes.get(p2, p2))
    if eid in (0x0004, 0x0005):
        return "%d mV (threshold %d mV)" % (p1, p2)
    if eid == 0x0040:
        return "cmd 0x%02X, reason %s" % (p1, PUS_FAIL_CODES.get(p2, p2))
    if eid == 0x0032:
        # Optical, thermal and fusion captures all raise IMAGE_CAPTURED and are
        # told apart only by p1. Without this every capture read identically in
        # the event log, so there was no way to see which camera had fired.
        return {0: "optical camera", 1: "thermal camera",
                2: "fusion (thermal over optical)"}.get(p1, "camera %d" % p1)
    if eid == 0x0070:
        return "%d Hz, %s" % (p1, "SD file ADCS%03d.CSV" % p2 if p2 != 0xFFFF else "console only")
    if eid == 0x0071:
        return "%d samples, %d read errors" % (p1, p2)
    if eid == 0x0060:
        return "plan #%d fires in %d s" % (p2, p1)
    if eid == 0x0061:
        return "plan #%d: %s commanded with ADCS snapshot" % (p2, "live video" if p1 else "still image")
    if eid == 0x0062:
        return "%s policy, grant %d s" % ("SHARED" if p1 else "EXCLUSIVE", p2)
    if eid == 0x0063:
        how = {0: "released by payload", 1: "payload reported failure", 0xFF: "grant expired, revoked by OBC"}
        return "%d buffered TM packets replayed, %s" % (p1, how.get(p2, "result %d" % p2))
    if eid == 0x0064:
        return {1: "payload locked out by spacecraft mode", 2: "channel already handed over"}.get(p1, "reason %d" % p1)
    if eid == 0x0065:
        return {1: "bad arguments", 2: "another plan in progress",
                3: "payload never requested the channel"}.get(p1, "reason %d" % p1)
    if eid == 0x0030:
        return "SDR started (%d)" % p1
    if eid == 0x0001:
        return "mode %s" % modes.get(p1, p1)
    if eid == 0x0032:
        return "thermal" if p1 else "optical"
    if eid == 0x0015:
        # params are the x and y components as signed 16-bit raw counts
        sx = p1 - 65536 if p1 > 32767 else p1
        sy = p2 - 65536 if p2 > 32767 else p2
        return "field x=%.1f y=%.1f uT" % (sx / 16.0, sy / 16.0)
    if eid == 0x0006:
        # the two generic params carry the epoch split high/low
        epoch = (p1 << 16) | p2
        try:
            dt_utc = datetime.fromtimestamp(epoch, timezone.utc)
            dt_pkt = dt_utc + timedelta(hours=5)
            return "%s PKT (%s UTC)" % (
                dt_pkt.strftime("%H:%M:%S"),
                dt_utc.strftime("%H:%M:%S")
            )
        except (OverflowError, OSError, ValueError):
            return "epoch %d" % epoch
    return "" if (p1 == 0 and p2 == 0) else "p=(%d,%d)" % (p1, p2)


def parse_ccsds_raw(data: bytes):
    # Primary(6) + PUS secondary(11) + CRC(2) minimum
    if len(data) < 6 + PUS_TM_SEC_HDR_LEN + 2:
        return

    # FIX: CRC-16-CCITT verified before decommutation (was missing entirely)
    if crc16_ccitt(data[:-2]) != struct.unpack(">H", data[-2:])[0]:
        with state_lock:
            telemetry_state["crc_errors"] += 1
        log.warning("RAW frame rejected: CRC mismatch (%d bytes)", len(data))
        return

    apid = ((data[0] & 0x07) << 8) | data[1]
    pus = parse_pus_tm_header(data)
    payload = data[6 + PUS_TM_SEC_HDR_LEN:-2]
    now = time.time()

    if apid == APID_HK_SERVICE and hk_ingest(data):
        with state_lock:
            telemetry_state["packet_count"] += 1
        return

    # --- Pi 5 payload packets (APID 0x310/0x320/0x330) --------------------
    #     These are checked BEFORE the generic PUS service branches below:
    #     the thermal alert rides on service 5 and the command ACK on
    #     service 1, so the generic handlers would otherwise swallow them
    #     and decommutate the payload against the wrong layout.
    if apid == APID_PAYLOAD_THERMAL_EVT and len(payload) >= 13:
        mx, mn, av, hx, hy, area, thr, saved = struct.unpack(">hhhBBHhB", payload[:13])
        alert = {
            "utc": datetime.now(timezone.utc).isoformat(timespec="seconds"),
            "max_temp": mx / 100.0, "min_temp": mn / 100.0, "avg_temp": av / 100.0,
            "hotspot_x": hx, "hotspot_y": hy, "cluster_area_px": area,
            "threshold_c": thr / 100.0, "auto_saved": bool(saved),
        }
        with state_lock:
            telemetry_state["packet_count"] += 1
            telemetry_state["last_packet_time"] = now
            telemetry_state["thermal_alert"] = alert
        gds_log("HOTSPOT max %.2fC at grid (%d,%d), %d px (threshold %.2fC)"
                % (alert["max_temp"], hx, hy, area, alert["threshold_c"]))
        archive_frame({"source": "payload_thermal_evt", **alert})
        broadcast_telemetry()
        return

    if apid == APID_PAYLOAD_CMD_ACK and len(payload) >= 21:
        seq, status, exec_state, dlen = struct.unpack(">HBBB", payload[:5])
        # Field widened 16 -> 48 bytes. Sized from the frame rather than a
        # constant so both the old and new form decode.
        details = payload[5:][:min(dlen, len(payload) - 5)] \
            .decode("utf-8", "replace").strip("\x00")
        rec = {
            "seq": seq,
            "status": CMD_STATUS_NAMES.get(status, str(status)),
            "status_id": status,
            "state": EXEC_STATE_NAMES.get(exec_state, str(exec_state)),
            "state_id": exec_state,
            "details": details,
            "updated_at": datetime.now(timezone.utc).isoformat(timespec="seconds"),
        }
        with state_lock:
            telemetry_state["packet_count"] += 1
            telemetry_state["last_packet_time"] = now
            # Four ACKs arrive per command (RECEIVED/STARTED/RUNNING/
            # COMPLETED) so this keys on seq and updates in place rather
            # than appending — otherwise one command fills the whole table.
            cmds = telemetry_state["payload_cmds"]
            for c in cmds:
                if c["seq"] == seq:
                    c.update(rec)
                    break
            else:
                cmds.insert(0, rec)
                del cmds[40:]
        # The payload reports a successful thermal capture only in the ack
        # text ("MIN=21.1C|MAX=52.4C|AVG=30.2C|HOT=(16,12)|SAVED:..."); it
        # emits a TM_EVENT solely when a hotspot crosses the threshold. So a
        # working camera looked dead in telemetry between alerts. Recover the
        # readings from the ack, which now carries 48 characters rather than
        # the 16 that used to truncate this string away entirely.
        m = re.search(r"MIN=(-?[\d.]+)C\|MAX=(-?[\d.]+)C\|AVG=(-?[\d.]+)C", details)
        if m:
            th = telemetry_state.get("payload") or {}
            th["therm_min"] = float(m.group(1))
            th["therm_max"] = float(m.group(2))
            th["therm_avg"] = float(m.group(3))
            th["therm_source"] = "capture"
            th["therm_utc"] = datetime.now(timezone.utc).isoformat(timespec="seconds")
            hs = re.search(r"HOT=\((\d+),(\d+)\)", details)
            if hs:
                th["therm_hot_x"] = int(hs.group(1))
                th["therm_hot_y"] = int(hs.group(2))
            telemetry_state["payload"] = th
        gds_log("PAYLOAD ACK seq=%d %s/%s %s"
                % (seq, rec["state"], rec["status"], details))
        archive_frame({"source": "payload_cmd_ack", **rec})
        broadcast_event("payload_ack", rec)
        broadcast_telemetry()
        return

    if apid == APID_PAYLOAD_COMINT and len(payload) >= 15:
        (carrier_khz, rel_pwr, snr, bw_khz,
         mod_id, conf, doa, doa_valid) = struct.unpack(">IhhHBBhB", payload[:15])
        det = {
            "utc": datetime.now(timezone.utc).isoformat(timespec="seconds"),
            "carrier_mhz": carrier_khz / 1000.0,
            "rel_power_db": rel_pwr / 10.0,
            "snr_db": snr / 10.0,
            "bw_khz": bw_khz,
            "mod_id": mod_id,
            "mod_name": (MODULATION_CLASS_LIST[mod_id]
                         if mod_id < len(MODULATION_CLASS_LIST) else "UNKNOWN"),
            "confidence_pct": conf,
            # A bearing is only meaningful when the DOA solver actually
            # converged; the needle must read NO LOCK rather than 0 deg.
            "doa_bearing_deg": (doa / 10.0) if doa_valid else None,
            "doa_valid": bool(doa_valid),
        }
        with state_lock:
            telemetry_state["packet_count"] += 1
            telemetry_state["last_packet_time"] = now
            telemetry_state["comint"] = det
        gds_log("COMINT %.3f MHz SNR %.1f dB %s (%d%%) bearing %s"
                % (det["carrier_mhz"], det["snr_db"], det["mod_name"], conf,
                   ("%+.1f deg" % det["doa_bearing_deg"]) if det["doa_valid"] else "no lock"))
        archive_frame({"source": "payload_comint", **det})
        broadcast_telemetry()
        return

    # --- PUS S5 event reports: the reason this layer exists at all. These
    #     used to be serial-log lines nobody on the ground could ever see.
    if pus and pus["service"] == 5 and len(payload) >= 6:
        eid, p1, p2 = struct.unpack(">HHH", payload[:6])
        name = PUS_EVENTS.get(eid, "EVENT_0x%04X" % eid)
        sev = PUS_SEVERITY.get(pus["subtype"], "?")
        detail = _describe_event(eid, p1, p2)
        with state_lock:
            telemetry_state["packet_count"] += 1
            telemetry_state.setdefault("events", [])
            telemetry_state["events"].insert(0, {
                "utc": datetime.now(timezone.utc).isoformat(timespec="seconds"),
                "seq": pus.get("counter", 0),
                "severity": sev, "id": eid, "name": name,
                "label": EVENT_LABELS.get(eid, name.replace("_", " ").capitalize()),
                "p1": p1, "p2": p2, "detail": detail})
            del telemetry_state["events"][40:]
        gds_log("EVT [%s] %s %s" % (sev, name, detail))
        note_chain_event(eid, p1, p2, detail)
        archive_frame({"source": "pus_event", "severity": sev, "id": eid,
                       "name": name, "p1": p1, "p2": p2, "detail": detail})
        broadcast_telemetry()
        return

    # --- PUS S1 telecommand verification
    if pus and pus["service"] == 1 and len(payload) >= 2:
        tc_id, fail = payload[0], payload[1]
        verdict = PUS_ST1.get(pus["subtype"], "ST%d" % pus["subtype"])
        ok = pus["subtype"] in (1, 7)
        with state_lock:
            record_verification(tc_id, pus["subtype"], fail)
        msg = "TC 0x%02X %s" % (tc_id, verdict)
        if not ok:
            msg += " (%s)" % PUS_FAIL_CODES.get(fail, str(fail))
        gds_log(msg)
        broadcast_event("ack", {"cmd_id": tc_id, "status": 0 if ok else 1,
                                "verdict": verdict,
                                "failure": PUS_FAIL_CODES.get(fail, str(fail))})
        return

    with state_lock:
        telemetry_state["last_raw_hex"] = data.hex().upper()
        telemetry_state["last_packet_time"] = now
        telemetry_state["packet_count"] += 1

        if apid == APID_EPS_HEALTH and len(payload) >= 19:
            v, i, *sol, t, st = struct.unpack(">Hh6hhB", payload[:19])
            stx = split_eps_status(st)
            telemetry_state["eps"] = {
                "bat_v": round(v / 1000.0, 2), "bat_i": i, "sol": sol,
                "obc_temp": round(t / 100.0, 1), "status": st,
                "sensors": stx["sensors"], "time_valid": stx["time_valid"],
                "timestamp": now,
            }
            telemetry_state["mode"] = {"id": stx["mode_id"], "name": stx["mode"]}
        elif apid == APID_ATTITUDE_NAV and len(payload) >= 8:
            qw, qx, qy, qz = struct.unpack(">4h", payload[:8])
            # Wire units are q * 2^14 (the BNO055's native fixed point). The
            # JSON path already divides by 16384; this path did not, so a
            # quaternion arriving as raw CCSDS reached the attitude view about
            # 16384x too large and the 3D body was scaled off the canvas.
            nav = {"qw": round(qw / 16384.0, 4), "qx": round(qx / 16384.0, 4),
                   "qy": round(qy / 16384.0, 4), "qz": round(qz / 16384.0, 4),
                   "timestamp": now}
            # The 21-byte form carried lat/lon/alt/fix. The OBC has no GNSS and
            # never populated them, so the current 8-byte form omits them
            # entirely; position comes from the Heltec's APID 0x400. Older
            # frames are still decoded so a part-upgraded stack keeps working.
            if len(payload) >= 21:
                lat, lon, alt, fix = struct.unpack(">3iB", payload[8:21])
                if lat or lon or fix:
                    nav.update({"lat": round(lat / 1e7, 6),
                                "lon": round(lon / 1e7, 6),
                                "alt": round(alt / 1000.0, 1), "fix": fix})
            telemetry_state["nav"] = nav

        elif apid == APID_PAYLOAD_DATA and len(payload) >= 20:
            pi5, cpu, mem, ct, tmin, tmax, tavg, sdr_on, f, r = \
                struct.unpack(">3B4hB2I", payload[:20])
            pay = {
                "pi5_status": pi5, "cpu_pct": cpu, "mem_pct": mem,
                "cpu_temp": round(ct / 100.0, 1),
                "sdr_active": sdr_on,
                "sdr_freq": f, "sdr_rate": r, "timestamp": now,
            }
            # Thermal is NOT produced by the payload's periodic telemetry — the
            # Pi sends 0/0/0 here whether or not an MLX90640 exists. Writing
            # those zeros through made "no camera" indistinguishable from
            # "camera reading 0 C", and the UI tests `therm_max != null`, so an
            # absent camera reported "reading". A real frame never returns
            # min == max == avg == 0, so treat that exact triple as no data and
            # keep whatever a capture ACK or hotspot alert last established.
            if tmin or tmax or tavg:
                pay.update({
                    "therm_min": round(tmin / 100.0, 1),
                    "therm_max": round(tmax / 100.0, 1),
                    "therm_avg": round(tavg / 100.0, 1),
                    "therm_source": "periodic",
                })
            else:
                _prev = telemetry_state.get("payload") or {}
                for k in ("therm_min", "therm_max", "therm_avg",
                          "therm_source", "therm_utc"):
                    if k in _prev:
                        pay[k] = _prev[k]
            # ICD v2 widened this packet from 20 to 28 bytes. Older frames
            # are still decoded above, so a spacecraft running the previous
            # firmware keeps reporting rather than failing the length check.
            if len(payload) >= 28:
                stor, up, sysst, act, bat = struct.unpack(">BIBBB", payload[20:28])
                pay.update({
                    "storage_pct": stor,
                    "uptime_sec": up,
                    "system_state": sysst,
                    "payload_activity": act,
                    "battery_ok": bool(bat),
                })
            telemetry_state["payload"] = pay
        elif apid == APID_SUN_SENSOR and len(payload) >= 14:
            ch = list(struct.unpack(">4H", payload[0:8]))
            az, el = struct.unpack(">2h", payload[8:12])
            flags, addr = payload[12], payload[13]
            telemetry_state["sun"] = {
                "ch_mv": ch,
                # Only report a bearing when the OBC says the solve is good.
                # A sun sensor in eclipse would otherwise read as a confident
                # 0 degrees, which is worse than reporting nothing.
                "azimuth": (az / 10.0) if (flags & 0x01) else None,
                "elevation": (el / 10.0) if (flags & 0x01) else None,
                "valid": bool(flags & 0x01),
                "eclipse": bool(flags & 0x02),
                "saturated": bool(flags & 0x04),
                "present": addr != 0,
                "i2c_addr": ("0x%02X" % addr) if addr else None,
                "timestamp": now,
            }
        elif apid == APID_SENSOR_RAW and len(payload) >= 43:
            pres = payload[0]
            vals = struct.unpack(">18h", payload[1:37])
            bmp_t, = struct.unpack(">h", payload[37:39])
            bmp_p, = struct.unpack(">i", payload[39:43])
            conv = convert_raw_sensors({
                "pres": pres,
                "bno_a": list(vals[0:3]),  "bno_g": list(vals[3:6]),
                "bno_m": list(vals[6:9]),  "mpu_a": list(vals[9:12]),
                "mpu_g": list(vals[12:15]), "mag": list(vals[15:18]),
                "bmp_t": bmp_t, "bmp_p": bmp_p,
                "mag_age": struct.unpack(">H", payload[43:45])[0] if len(payload) >= 45 else None,
                # Appended tail, length-gated exactly like the Pi ICD: 49 bytes
                # adds the per-slot chip identity, 61 adds the second IMU's
                # accel/gyro. Older 45-byte frames still parse unchanged.
                "imu_addr": list(payload[45:47]) if len(payload) >= 49 else None,
                "imu_who":  list(payload[47:49]) if len(payload) >= 49 else None,
                "imu2_a": list(struct.unpack(">3h", payload[49:55])) if len(payload) >= 61 else None,
                "imu2_g": list(struct.unpack(">3h", payload[55:61])) if len(payload) >= 61 else None,
            })
            conv["timestamp"] = now
            # Number of BNO055s the OBC averaged (trailing byte; 50- or 62-byte payloads)
            if len(payload) in (50, 62):
                conv["bno_count"] = payload[-1]
            # Tasks 8-10 live: BNO055 accel/gyro + magnetometer with the BNO055 quaternion as reference
            nav = telemetry_state.get("nav")
            # Flight: the BNO055. OBC bench link only (test build, no BNO055 on the bench board): the MPU6050.
            imu = conv.get("bno055") or (conv.get("mpu9250") if BENCH_LINK["on"] else None)
            if imu and nav and not (_live_adcs and _live_adcs.usb):
                b = imu
                mag = conv["mag"]["mag_uT"] if conv.get("mag") else b.get("mag_uT", [0.0, 0.0, 0.0])
                t_pkt = (pus["t_s"] + pus["t_ms"] / 1000.0) if pus else now
                src = "CubeSat TM (ESP-NOW)" if conv.get("bno055") else "OBC bench link (MPU6050, no BNO055)"
                try:
                    live_adcs().feed(t_pkt, [v * 9.80665 / 1000 for v in b["accel_mg"]], b["gyro_dps"], mag,
                                     [nav["qw"], nav["qx"], nav["qy"], nav["qz"]], src)
                except Exception as e:
                    log.debug("live ADCS: %s", e)
            telemetry_state["raw_sensors"] = conv
            telemetry_state["sensors"]     = conv          # alias, same object
            telemetry_state["imu_merged"]  = conv["merged"]
        elif apid == APID_GPS_POSITION and len(payload) >= 16:
            # FIX: GPS APID was never handled in the raw path
            lat, lon, alt, spd, sats, fix = struct.unpack(">3iHBB", payload[:16])
            telemetry_state["gps"] = {
                "lat": round(lat / 1e7, 6), "lon": round(lon / 1e7, 6),
                "alt": round(alt / 1000.0, 1), "spd": round(spd / 1000.0, 2),
                "sats": sats, "fix": fix, "timestamp": now,
            }
        elif apid == APID_CUBESAT_HK and len(payload) >= 8:
            rssi, snr, tx, rx, gst, ost = struct.unpack(">2b2H2B", payload[:8])
            telemetry_state["hk"] = {
                "cs_rssi": rssi, "cs_snr": snr, "tx_cnt": tx, "rx_cnt": rx,
                "gps_st": gst, "obc_st": ost, "timestamp": now,
            }
        elif apid == APID_OBC_HK and len(payload) >= 17:
            mnt, fidx, wr, err, drp, free, up = struct.unpack(">BHIHHHI", payload[:17])
            telemetry_state["obc_hk"] = {
                "mounted": bool(mnt), "file_index": fidx, "packets_written": wr,
                "write_errors": err, "packets_dropped": drp, "free_mb": free,
                "uptime_s": up, "timestamp": now,
            }
        elif apid == APID_TC_ACK and len(payload) >= 4:
            cmd, status, echo = struct.unpack(">2BH", payload[:4])
            telemetry_state["ack"] = {
                "cmd": cmd, "status": status, "echo": echo, "timestamp": now,
            }
            # Commands the satellite transceiver executes itself (PING, REQUEST_HK, GPS_POWER, TX_ENABLE,
            # REBOOT_HELTEC, SET_LORA) never reach the OBC, so this ACK is their only verification.
            # Everything else is verified by the OBC's own PUS service 1 reports.
            local = {0x02: "REBOOT_HELTEC", 0x05: "SET_LORA", 0x06: "GPS_POWER", 0x09: "REQUEST_HK",
                     0x0A: "PING", 0x45: "TX_ENABLE"}
            if cmd in local:
                for e in telemetry_state["command_log"]:
                    parts = e.get("cmd", "").split()
                    if len(parts) > 1 and parts[1].upper() == local[cmd] and e.get("executed") is None:
                        e["accepted"] = e["executed"] = status == 0
                        if status:
                            e["failure"] = "NACK from transceiver"
                        break
                if cmd == 0x0A and status == 0:
                    gds_log("PING echo %d returned" % echo)

    log.info("TLM raw frame apid=0x%03X (%s) %d bytes",
             apid, APID_NAMES.get(apid, "UNKNOWN"), len(data))
    archive_frame({"source": "raw", "apid": apid,
                   "apid_name": APID_NAMES.get(apid, "UNKNOWN"),
                   "hex": data.hex().upper()})
    broadcast_telemetry()

# ---------------------------------------------------------------------------
#  Serial front-end processor
# ---------------------------------------------------------------------------
SF_NOW_RE     = re.compile(r"LORA_CHANGE: Now on SF=(\d+) CR=(\d+) PWR=(-?\d+)")
SF_PENDING_RE = re.compile(r"LORA_CHANGE: ACK received")
SF_ABORT_RE   = re.compile(r"LORA_CHANGE: (Timeout|NACK)")

def track_lora_lines(line: str):
    m = SF_NOW_RE.search(line)
    if m:
        with state_lock:
            telemetry_state["lora_sf"]  = int(m.group(1))
            telemetry_state["lora_cr"]  = int(m.group(2))
            telemetry_state["lora_pwr"] = int(m.group(3))
            telemetry_state["lora_pending"] = None
        log.info("LoRa params now SF%s CR4/%s PWR%s", m.group(1), m.group(2), m.group(3))
        broadcast_telemetry()
    elif SF_PENDING_RE.search(line):
        with state_lock:
            telemetry_state["lora_pending"] = "SWITCHING"
        broadcast_telemetry()
    elif SF_ABORT_RE.search(line):
        with state_lock:
            telemetry_state["lora_pending"] = None
        broadcast_telemetry()
    else:
        # GS "STATUS" reply carries current radio params
        if line.startswith("{") and '"lora"' in line:
            try:
                st = json.loads(line).get("lora", {})
                with state_lock:
                    telemetry_state["lora_sf"]  = st.get("sf", telemetry_state["lora_sf"])
                    telemetry_state["lora_cr"]  = st.get("cr", telemetry_state["lora_cr"])
                    telemetry_state["lora_pwr"] = st.get("pwr", telemetry_state["lora_pwr"])
            except json.JSONDecodeError:
                pass

def process_raw_line(line: str):
    line = line.strip()
    if not line:
        return
    if "OBC BENCH USB LINK" in line and not BENCH_LINK["on"]:
        BENCH_LINK["on"] = True
        gds_log("*** OBC BENCH LINK: talking to the OBC directly over USB (test build, not the flight radio chain) ***")
        with state_lock:
            telemetry_state["bench_link"] = True
    if line.startswith("# GS READY"):
        return
    gds_log(line)
    track_lora_lines(line)
    if line.startswith("{") and line.endswith("}"):
        try:
            parse_json_line(json.loads(line))
        except json.JSONDecodeError:
            log.debug("Malformed JSON line ignored")
    elif "RAW_CCSDS:" in line:
        try:
            parse_ccsds_raw(bytes.fromhex(line.split("RAW_CCSDS:")[1].strip()))
        except ValueError:
            log.debug("Malformed RAW_CCSDS hex ignored")

# Ports positively identified as an OBC console. Sticky for the life of the
# process so a momentarily quiet console cannot be mistaken for a candidate
# ground station on a later scan.
_OBC_CONSOLE_PORTS = set()
BENCH_LINK = {"on": False}          # set when the OBC bench-test firmware announces itself
BENCH_SCID = 0x123                  # must match OBC_SCID in OBC_Firmware/main/cltu_rx.h
_cltu_fsn = [0]


def cltu_encode(pkt: bytes) -> bytes:
    """PUS TC -> TC Transfer Frame (BD, VC 0, segment header, FECF) -> TC randomizer -> BCH -> CLTU.
    The same encoder as the Task 6 client, verified byte-identical to the Task 4 generator."""
    sys.path.insert(0, TASK6_DIR)
    from gs import tc_processing as tcp
    frame = tcp.build_frame(tcp.build_segment(pkt), BENCH_SCID, 0, _cltu_fsn[0] & 0xFF, bypass=True)
    _cltu_fsn[0] += 1
    return tcp.build_cltu(frame, randomise=True)

def find_active_serial_port():
    if len(sys.argv) > 1 and not sys.argv[1].startswith("-"):
        return sys.argv[1]
    if os.environ.get("GS_PORT"):
        return os.environ.get("GS_PORT")
    import serial as _serial
    if sys.platform.startswith('win') or os.name == 'nt':
        try:
            import serial.tools.list_ports
            candidates = sorted([p.device for p in serial.tools.list_ports.comports()])
        except Exception:
            candidates = [f"COM{i}" for i in range(1, 33)]
    else:
        candidates = sorted(glob.glob("/dev/ttyACM*") + glob.glob("/dev/ttyUSB*") + glob.glob("/dev/tty.*"))
    # The ground station is a laptop with the GS Heltec on USB. During bring-up
    # the OBC is often plugged in as well, and its console is ALSO a 115200
    # serial port — falling back to it blindly once cost a long misdiagnosis:
    # the dashboard sat empty at NO SIGNAL while OBC log text scrolled past.
    # So ports that look like an ESP-IDF console are excluded from the
    # fallback rather than treated as a candidate ground station.
    OBC_SIGNS = (b"HELTEC_LINK:", b"PI5_LINK:", b"PACKETIZER:", b"cpu_start:",
                 b"SD_ARCHIVE:", b"I2C0_TASK:")
    # Rejection has to persist across scans. It used to be rebuilt every call,
    # so any scan where the OBC console happened to be quiet for the 3.2 s
    # sniff window found nothing to reject and the fallback below grabbed the
    # OBC port. That is not just a wrong dashboard: holding the OBC's port
    # makes esptool fail with "device reports readiness to read but returned
    # no data (device disconnected or multiple access on port?)", so the
    # dashboard silently blocks every attempt to flash the OBC.
    rejected = list(_OBC_CONSOLE_PORTS)
    for p in candidates:
        try:
            with _serial.Serial(p, 115200, timeout=0.4) as sp:
                sp.dtr = False
                sp.rts = False
                blob = b""
                for _ in range(8):
                    blob += sp.read(512)
                    if b'"type":"TM"' in blob or b"GS READY" in blob:
                        # Clear any stale rejection: boards move between ports.
                        _OBC_CONSOLE_PORTS.discard(p)
                        log.info("Ground Station board identified on %s", p)
                        return p
                if any(sig in blob for sig in OBC_SIGNS):
                    _OBC_CONSOLE_PORTS.add(p)
                    if p not in rejected:
                        rejected.append(p)
                    log.warning("%s is the OBC console, not a ground station "
                                "board — skipping it", p)
        except (OSError, _serial.SerialException):
            continue

    usable = [p for p in candidates if p not in rejected]
    if usable:
        log.warning("No board emitted ground-station JSON; falling back to %s. "
                    "If the dashboard stays at NO SIGNAL, check the GS Heltec "
                    "is flashed and connected.", usable[0])
        return usable[0]
    if rejected:
        log.error("Only the OBC console was found (%s). Connect the ground "
                  "station Heltec — the dashboard receives telemetry over "
                  "LoRa, not from the OBC's USB port.", ", ".join(rejected))
    return None

def serial_reader_thread():
    global serial_port_obj
    try:
        import serial
    except ImportError:
        log.error("pyserial is not installed — run:  pip install pyserial")
        log.error("GDS will serve the dashboard but cannot reach the Ground Station board.")
        while True:
            with state_lock:
                telemetry_state["port_name"] = "PYSERIAL MISSING"
                telemetry_state["port_connected"] = False
            broadcast_event("status", {"port": "PYSERIAL MISSING", "status": "ERROR"})
            time.sleep(5)

    log.info("Serial FEP online — scanning for Ground Station board...")
    while True:
        port = find_active_serial_port()
        if not port:
            with state_lock:
                telemetry_state["port_name"] = "NO BOARD CONNECTED"
                telemetry_state["port_connected"] = False
            broadcast_event("status", {"port": "NO BOARD CONNECTED", "status": "WAITING"})
            time.sleep(2)
            continue

        try:
            # serial_for_url: a USB port, or socket://192.168.4.1:4000 for the OBC Wi-Fi test bench
            ser = serial.serial_for_url(port, baudrate=SERIAL_BAUD, timeout=1)
            with serial_lock:
                serial_port_obj = ser
            with state_lock:
                telemetry_state["port_name"] = port
                telemetry_state["port_connected"] = True
            log.info("AOS — Ground Station board acquired on %s @ %d baud", port, SERIAL_BAUD)
            broadcast_event("status", {"port": port, "status": "CONNECTED"})
            gds_log(f">>> AOS: ground station on {port}")
            try:
                ser.write(b"STATUS\r\n")   # sync current LoRa params into state
            except Exception:
                pass

            last_status_poll = 0.0
            while True:
                raw = ser.readline()
                if raw:
                    process_raw_line(raw.decode("utf-8", errors="ignore"))
                # Poll the GS board's radio status (current SF/CR/PWR) so the
                # dashboard SF selector always reflects reality.
                if time.time() - last_status_poll > 10.0:
                    try:
                        ser.write(b"STATUS\r\n")
                    except Exception:
                        raise
                    last_status_poll = time.time()
        except Exception as e:
            log.warning("LOS — serial link dropped: %s", e)
            with serial_lock:
                serial_port_obj = None
            with state_lock:
                telemetry_state["port_name"] = "DISCONNECTED"
                telemetry_state["port_connected"] = False
            broadcast_event("status", {"port": "DISCONNECTED", "status": "DISCONNECTED"})
            gds_log(">>> LOS: serial link dropped")
            time.sleep(2)

# ---------------------------------------------------------------------------
#  HTTP layer
# ---------------------------------------------------------------------------
# ---------------------------------------------------------------------------
#  Payload Wi-Fi bulk downlink
# ---------------------------------------------------------------------------
#  The payload's manifest entries come in two different shapes. Files picked up
#  by its _auto_discover_files() carry name/type/hash; files registered at
#  capture time by register_file() carry filename/category/sha256 and none of
#  the former. Live missions produce the second shape, so reading only the
#  first works on a pre-populated bench directory and silently shows
#  "undefined" for every real capture. Normalising here rather than in the
#  browser means the cached copy and the UI agree on one shape.
IMAGE_EXT = (".jpg", ".jpeg", ".png")

def normalise_manifest_entry(e: dict) -> dict:
    if not isinstance(e, dict):
        return {}
    name = e.get("filename") or e.get("name") or ""
    size_kb = e.get("size_kb")
    if size_kb is None and e.get("size_bytes") is not None:
        size_kb = round(e["size_bytes"] / 1024.0, 1)
    return {
        "name":    name,
        "type":    e.get("category") or e.get("type") or "",
        "size_kb": size_kb,
        "sha256":  e.get("sha256") or e.get("hash") or "",
        "is_image": name.lower().endswith(IMAGE_EXT),
        "rel_path": e.get("rel_path"),
        "utc":      e.get("utc_datetime"),
    }


def pi_wifi_url(path: str) -> str:
    return "http://%s:%d%s" % (PI_WIFI_HOST, PI_WIFI_PORT, path)


def _copy_to_downloads(src: str, safe: str):
    """Put a second copy where a person will actually look for it.

    Prefixed with the local date so a folder holding several sessions' worth
    of OPT_*.jpg stays sortable and identifiable without opening each one.
    """
    try:
        os.makedirs(DOWNLOAD_DIR, exist_ok=True)
        stamp = datetime.now(timezone.utc).astimezone(PKT).strftime("%Y-%m-%d")
        out = os.path.join(DOWNLOAD_DIR, "%s_%s" % (stamp, safe))
        if not os.path.exists(out):
            shutil.copyfile(src, out)
            gds_log("saved %s to %s" % (safe, DOWNLOAD_DIR))
    except OSError as e:
        log.warning("Could not copy %s into %s: %s", safe, DOWNLOAD_DIR, e)


def cache_payload_file(name: str):
    """Fetch one file from the payload and cache it under IMAGE_DIR.

    Returns (local_path, sha256_hex) or raises. Streamed in chunks: the whole
    body used to be buffered under the 6 s manifest timeout, so any video
    reliably failed. The payload's HTTP server is single-threaded, so files are
    pulled one at a time and reused from cache afterwards rather than re-pulled
    for every thumbnail render.
    """
    safe = unquote(os.path.basename(name))
    if not safe or any(c not in
                       "abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789._-"
                       for c in safe):
        raise ValueError("unsafe filename")
    dest = os.path.join(IMAGE_DIR, safe)
    if os.path.isfile(dest):
        h = hashlib.sha256()
        with open(dest, "rb") as f:
            for blk in iter(lambda: f.read(PI_WIFI_CHUNK), b""):
                h.update(blk)
        # Also on the cached path: a file already in the dashboard's cache
        # still has to reach the user's folder, or a re-download after the
        # first one silently puts nothing where they are looking.
        _copy_to_downloads(dest, safe)
        return dest, h.hexdigest()

    # The payload serves files at /download/<name>, NOT /api/download/<name>.
    url = pi_wifi_url("/download/%s" % safe)
    h = hashlib.sha256()
    tmp = dest + ".part"
    with urllib.request.urlopen(url, timeout=PI_WIFI_FILE_TIMEOUT) as r, \
         open(tmp, "wb") as f:
        while True:
            blk = r.read(PI_WIFI_CHUNK)
            if not blk:
                break
            h.update(blk)
            f.write(blk)
    os.replace(tmp, dest)
    _copy_to_downloads(dest, safe)
    return dest, h.hexdigest()


def guess_ctype(name: str) -> str:
    n = name.lower()
    if n.endswith((".jpg", ".jpeg")): return "image/jpeg"
    if n.endswith(".png"):            return "image/png"
    if n.endswith(".mp4"):            return "video/mp4"
    if n.endswith(".csv"):            return "text/csv"
    if n.endswith(".json"):           return "application/json"
    return "application/octet-stream"


class GDSHandler(SimpleHTTPRequestHandler):
    server_version = "CubeSatGDS/2.0"

    def end_headers(self):
        self.send_header("Cache-Control", "no-cache, no-store, must-revalidate")
        self.send_header("Pragma", "no-cache")
        self.send_header("Expires", "0")
        super().end_headers()

    def log_message(self, fmt, *args):
        log.debug("HTTP %s", fmt % args)

    def _json(self, obj, code=200):
        body = json.dumps(obj).encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Access-Control-Allow-Origin", "*")
        self.end_headers()
        self.wfile.write(body)

    # ------------------------------- GET --------------------------------
    def do_GET(self):
        parsed = urlparse(self.path)

        if parsed.path == "/events":
            return self._serve_sse()

        if parsed.path == "/api/telemetry":
            with state_lock:
                telemetry_state["met"] = met_string()
                return self._json(dict(telemetry_state))

        if parsed.path == "/api/health":
            with state_lock:
                s = dict(telemetry_state)
            age = time.time() - s["last_packet_time"] if s["last_packet_time"] else None
            return self._json({
                "mission": MISSION_NAME,
                "station": STATION_ID,
                "met": met_string(),
                "utc": datetime.now(timezone.utc).isoformat(timespec="seconds"),
                "serial_port": s["port_name"],
                "serial_connected": s["port_connected"],
                "packets_received": s["packet_count"],
                "crc_errors": s["crc_errors"],
                "commands_sent": s["commands_sent"],
                "last_frame_age_s": round(age, 1) if age is not None else None,
                "link": "NOMINAL" if (age is not None and age < 15) else "NO SIGNAL",
                "sse_clients": len(clients_queue_list),
                "archive_file": os.path.basename(_archive_path),
                "download_dir": DOWNLOAD_DIR,
            })

        if parsed.path == "/api/downlink_manifest":
            url = pi_wifi_url("/api/manifest")
            try:
                with urllib.request.urlopen(url, timeout=PI_WIFI_TIMEOUT) as r:
                    data = json.loads(r.read().decode("utf-8", "replace"))
            except Exception as e:
                # An unreachable payload is the normal case with no Wi-Fi
                # link up, so this reports rather than raises.
                return self._json({"status": "UNREACHABLE", "host": url,
                                   "msg": str(e), "files": [],
                                   "hint": "Check the IP path to the payload, then "
                                           "uplink REQUEST_DATA_SVC (TC 0x67) — its "
                                           "server self-closes after 600 s idle."}, 200)
            # The payload returns a bare JSON array, not a {"files": [...]} object.
            raw = data.get("files", data) if isinstance(data, dict) else data
            files = [normalise_manifest_entry(e) for e in (raw or [])]
            files = [f for f in files if f.get("name")]
            cached = set(os.listdir(IMAGE_DIR))
            for f in files:
                f["cached"] = f["name"] in cached
            with state_lock:
                telemetry_state["manifest"] = files
            return self._json({"status": "OK", "host": url, "files": files})

        if parsed.path == "/api/pi_scan":
            # Find the payload by its API signature rather than by address.
            # The Pi's IP changes with the network it is on, and its DHCP lease
            # is only visible to us when this laptop is the access point — so
            # on a shared LAN the only reliable identifier is "the host that
            # answers /api/manifest like the payload does".
            import concurrent.futures, ipaddress, socket as _sock
            base = None
            try:
                probe = _sock.socket(_sock.AF_INET, _sock.SOCK_DGRAM)
                probe.connect(("8.8.8.8", 80))
                base = ipaddress.ip_interface(probe.getsockname()[0] + "/24").network
                probe.close()
            except Exception as e:
                return self._json({"status": "ERROR", "msg": str(e), "found": []}, 200)

            def _try(ip):
                for port in (PI_WIFI_PORT, 8080):
                    try:
                        u = "http://%s:%d/api/manifest" % (ip, port)
                        with urllib.request.urlopen(u, timeout=1.2) as r:
                            body = r.read(4096).decode("utf-8", "replace")
                        data = json.loads(body)
                        entries = data.get("files", data) if isinstance(data, dict) else data
                        if isinstance(entries, list):
                            return {"ip": str(ip), "port": port, "files": len(entries)}
                    except Exception:
                        pass
                return None

            hosts = [h for h in base.hosts()]
            found = []
            with concurrent.futures.ThreadPoolExecutor(max_workers=64) as ex:
                for res in ex.map(_try, hosts):
                    if res:
                        found.append(res)
            if found:
                gds_log("payload found at %s:%d" % (found[0]["ip"], found[0]["port"]))
            return self._json({"status": "OK", "found": found,
                               "searched": str(base),
                               "current": {"host": PI_WIFI_HOST, "port": PI_WIFI_PORT}})

        if parsed.path == "/api/pi_discover":
            # When the laptop is the access point, the Pi's address is already
            # known locally from the DHCP lease table — no telemetry round trip
            # and no guessing needed.
            found = []
            for lease in glob.glob("/var/lib/NetworkManager/dnsmasq-*.leases"):
                try:
                    with open(lease) as fh:
                        for line in fh:
                            parts = line.split()
                            if len(parts) >= 4:
                                found.append({"ip": parts[2], "host": parts[3],
                                              "mac": parts[1]})
                except OSError:
                    continue
            return self._json({"status": "OK", "leases": found,
                               "current": {"host": PI_WIFI_HOST, "port": PI_WIFI_PORT}})

        if (parsed.path.startswith("/api/downlink_file/") or
                parsed.path.startswith("/api/downlink_image/")):
            inline = parsed.path.startswith("/api/downlink_image/")
            name = unquote(os.path.basename(parsed.path))
            try:
                path, digest = cache_payload_file(name)
            except Exception as e:
                return self._json({"status": "ERROR", "msg": str(e)}, 502)
            size = os.path.getsize(path)
            self.send_response(200)
            self.send_header("Content-Type", guess_ctype(name))
            self.send_header("Content-Length", str(size))
            self.send_header("X-SHA256", digest)
            if not inline:
                # An inline copy backs <img> previews; the attachment copy is
                # what the download button uses. Same cached bytes either way.
                self.send_header("Content-Disposition",
                                 'attachment; filename="%s"' % name)
            self.end_headers()
            # Streamed, not read whole: a 20 MB video would otherwise be held
            # in memory twice over on a machine also running the decoder.
            with open(path, "rb") as f:
                shutil.copyfileobj(f, self.wfile, PI_WIFI_CHUNK)
            return

        if parsed.path.startswith("/api/downlink_sync/"):
            # One file: fetch, cache, and verify against the manifest hash.
            # Publishing SHA-256 is pointless if nothing ever checks it.
            name = os.path.basename(parsed.path)
            want = parse_qs(parsed.query).get("sha256", [""])[0].lower()
            try:
                path, digest = cache_payload_file(name)
            except Exception as e:
                return self._json({"status": "ERROR", "name": name, "msg": str(e)}, 200)
            ok = (not want) or (digest == want)
            if not ok:
                gds_log("INTEGRITY FAIL %s: expected %s got %s"
                        % (name, want[:16], digest[:16]))
            else:
                gds_log("downlinked %s (%d bytes), SHA-256 %s"
                        % (name, os.path.getsize(path),
                           "verified" if want else "unverified"))
            return self._json({"status": "OK" if ok else "HASH_MISMATCH",
                               "name": name, "sha256": digest,
                               "expected": want,
                               "verified": bool(want) and ok,
                               "size": os.path.getsize(path),
                               "url": "/payload_images/%s" % name})

        # ---- Task 3 payload chain -----------------------------------------
        if parsed.path.startswith("/api/payload/meta/"):
            name = os.path.basename(parsed.path)
            fpath = os.path.join(IMAGE_DIR, name + ".meta.json")
            if not os.path.isfile(fpath):
                return self._json({"status": "ERROR", "msg": "no metadata"}, 404)
            with open(fpath) as f:
                return self._json(json.load(f))

        if parsed.path == "/api/payload/latest":
            metas = sorted(glob.glob(os.path.join(IMAGE_DIR, "*.meta.json")),
                           key=os.path.getmtime, reverse=True)
            if not metas:
                return self._json({"status": "EMPTY"})
            name = os.path.basename(metas[0])[:-len(".meta.json")]
            with open(metas[0]) as f:
                return self._json({"name": name, "url": f"/payload_images/{name}", "meta": json.load(f)})

        # Task 4 (team-mate's CLTU generator): its console page, and any GS telecommand as a PUS packet
        if parsed.path == "/cltu_console.html":
            try:
                with open(os.path.join(TASKS_DIR, "Task04_CLTU_Generator", "web", "cltu_console.html"), "rb") as f:
                    body = f.read()
            except OSError:
                return self._json({"error": "Task04_CLTU_Generator/web/cltu_console.html not found"}, 404)
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
            return
        if parsed.path == "/api/tc/packet":
            try:
                import tc_builder
                cmd = parse_qs(parsed.query).get("cmd", [""])[0]
                return self._json({"ok": True, "cmd": cmd, "packet": tc_builder.build(cmd).hex().upper()})
            except Exception as e:
                return self._json({"ok": False, "error": str(e)})
        if parsed.path == "/api/adcs/live":
            la = live_adcs()
            return self._json({"last": la.last, "usb": la.usb["port"] if la.usb else None, "ports": la.usb_ports()})
        if parsed.path == "/api/ai":
            return self._json(auto_ai().list())
        if parsed.path == "/api/hk/db":
            # Task 5 parameter database: names, ids, subsystems, rate limits for the TC pickers
            try:
                with open(os.path.join(_HK_DIR, "..", "db", "hk_param_db.json")) as f:
                    return self._json(json.load(f))
            except Exception as e:
                return self._json({"error": str(e)}, 404)
        if parsed.path == "/api/t7/status":
            st = t7_link().status()
            st["ports"] = t7_link().ports()
            return self._json(st)
        if parsed.path == "/api/cortex/status":
            return self._json({k: p.poll() is None for k, p in _cortex_procs.items()})

        if parsed.path == "/api/hk":
            with state_lock:
                return self._json(telemetry_state.get("hk_service", {"params": {}, "groups": {}}))

        if parsed.path == "/api/payload_chain":
            with state_lock:
                return self._json(telemetry_state.get("payload_chain", {"state": "TMTC", "log": []}))

        if parsed.path == "/api/live/adcs":
            url = "http://%s:%d/adcs" % (PI_WIFI_HOST, PI_MJPEG_PORT)
            try:
                with urllib.request.urlopen(url, timeout=1.5) as r:
                    data = json.loads(r.read().decode())
                return self._json({"status": "OK", "adcs": data})
            except Exception as e:
                return self._json({"status": "OFFLINE", "msg": str(e)[:80]})

        if parsed.path == "/api/live/stream":
            # Same-origin proxy of the payload's MJPEG stream: the dashboard
            # need not know the Pi's address, and the stream is relayed
            # chunk by chunk without buffering frames.
            url = "http://%s:%d/stream.mjpg" % (PI_WIFI_HOST, PI_MJPEG_PORT)
            try:
                upstream = urllib.request.urlopen(url, timeout=5)
            except Exception as e:
                return self._json({"status": "OFFLINE", "msg": str(e)[:80]}, 503)
            self.send_response(200)
            self.send_header("Content-Type", upstream.headers.get("Content-Type", "multipart/x-mixed-replace"))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            try:
                while True:
                    blk = upstream.read1(64 * 1024) if hasattr(upstream, "read1") else upstream.read(16 * 1024)
                    if not blk:
                        break
                    self.wfile.write(blk)
            except (BrokenPipeError, ConnectionResetError, OSError):
                pass
            finally:
                upstream.close()
            return

        if parsed.path == "/api/payload/images":
            files = sorted((f for f in os.listdir(IMAGE_DIR) if not f.endswith(".meta.json")),
                           reverse=True)[:100]
            return self._json({"count": len(files),
                               "images": [f"/payload_images/{f}" for f in files]})

        if parsed.path.startswith("/payload_images/"):
            name = os.path.basename(parsed.path)
            fpath = os.path.join(IMAGE_DIR, name)
            if not os.path.isfile(fpath):
                return self._json({"status": "ERROR", "msg": "not found"}, 404)
            ctype = ("video/mp4" if name.lower().endswith(".mp4") else
                     "image/jpeg" if name.lower().endswith((".jpg", ".jpeg"))
                     else "image/png" if name.lower().endswith(".png")
                     else "application/json" if name.lower().endswith(".json")
                     else "application/octet-stream")
            with open(fpath, "rb") as f:
                body = f.read()
            self.send_response(200)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
            return

        if parsed.path == "/api/history":
            n = 100
            try:
                n = max(1, min(2000, int(parse_qs(parsed.query).get("n", ["100"])[0])))
            except ValueError:
                pass
            return self._json({"count": n, "frames": read_history(n)})

        return super().do_GET()

    def _serve_sse(self):
        self.send_response(200)
        self.send_header("Content-Type", "text/event-stream")
        self.send_header("Cache-Control", "no-cache")
        self.send_header("Connection", "keep-alive")
        self.send_header("Access-Control-Allow-Origin", "*")
        self.end_headers()

        q = queue.Queue(maxsize=200)
        with clients_lock:
            clients_queue_list.append(q)
        log.info("SSE client connected (%d active)", len(clients_queue_list))

        try:
            with state_lock:
                telemetry_state["met"] = met_string()
                init = f"event: telemetry\ndata: {json.dumps(telemetry_state)}\n\n"
            self.wfile.write(init.encode("utf-8"))
            self.wfile.flush()

            while True:
                try:
                    msg = q.get(timeout=15)
                    self.wfile.write(msg.encode("utf-8"))
                except queue.Empty:
                    self.wfile.write(b": keepalive\n\n")
                self.wfile.flush()
        except (BrokenPipeError, ConnectionResetError, OSError):
            pass
        finally:
            with clients_lock:
                if q in clients_queue_list:
                    clients_queue_list.remove(q)
            log.info("SSE client disconnected (%d active)", len(clients_queue_list))

    # ------------------------------- POST -------------------------------
    def do_POST(self):
        # --- payload Wi-Fi endpoint, settable at runtime ---------------------
        # Whether the Pi is 192.168.4.1 (payload is the AP), 10.42.0.x (laptop
        # is the AP) or a DHCP address on a shared LAN depends on how the link
        # was brought up that day, so the operator has to be able to say.
        if self.path == "/api/pi_wifi":
            global PI_WIFI_HOST, PI_WIFI_PORT
            try:
                length = int(self.headers.get("Content-Length", 0))
                body = json.loads(self.rfile.read(length).decode("utf-8"))
                host = str(body.get("host", "")).strip()
                port = int(body.get("port", PI_WIFI_PORT))
                if not host or port <= 0 or port > 65535:
                    return self._json({"status": "ERROR", "msg": "bad host/port"}, 400)
                PI_WIFI_HOST, PI_WIFI_PORT = host, port
                gds_log("payload Wi-Fi endpoint set to %s:%d" % (host, port))
                return self._json({"status": "OK", "host": host, "port": port})
            except Exception as e:
                return self._json({"status": "ERROR", "msg": str(e)}, 400)

        # --- WiFi image uplink from the Pi 5 payload agent ---
        if self.path == "/api/payload/image":
            if not os.environ.get("PI_WIFI_HOST") and PI_WIFI_HOST != self.client_address[0]:
                PI_WIFI_HOST = self.client_address[0]          # live video comes from wherever products come from
                gds_log("payload computer found at %s (live video from there)" % PI_WIFI_HOST)
            try:
                length = int(self.headers.get("Content-Length", 0))
                if length <= 0 or length > 30 * 1024 * 1024:
                    return self._json({"status": "ERROR", "msg": "bad length"}, 400)
                name = os.path.basename(self.headers.get("X-Filename", "")) or \
                       datetime.now(timezone.utc).strftime("payload_%Y%m%dT%H%M%SZ.bin")
                # sanitize: allow only safe chars
                name = "".join(c for c in name if c.isalnum() or c in "._-") or "payload.bin"
                data = self.rfile.read(length)
                with open(os.path.join(IMAGE_DIR, name), "wb") as f:
                    f.write(data)
                # Task 3: capture metadata (incl. the OBC's ADCS snapshot at
                # the instant of imaging) travels in X-Meta; keep it beside
                # the image so the display can show both together.
                meta = None
                if self.headers.get("X-Meta"):
                    try:
                        meta = json.loads(unquote(self.headers["X-Meta"]))
                        meta["ground_rx_utc"] = datetime.now(timezone.utc).isoformat(timespec="milliseconds")
                        with open(os.path.join(IMAGE_DIR, name + ".meta.json"), "w") as f:
                            json.dump(meta, f, indent=2)
                    except (ValueError, OSError) as e:
                        log.warning("bad X-Meta on %s: %s", name, e)
                if name.lower().endswith((".jpg", ".jpeg", ".png")):
                    with state_lock:
                        telemetry_state["images"].insert(0, f"/payload_images/{name}")
                        telemetry_state["images"] = telemetry_state["images"][:50]
                auto_ai().on_file(name, meta)
                log.info("Payload image received via WiFi: %s (%d bytes)", name, length)
                gds_log(f">>> PAYLOAD IMAGE received: {name} ({length} B)")
                broadcast_event("image", {"url": f"/payload_images/{name}", "name": name,
                                          "size": length, "meta": meta})
                broadcast_telemetry()
                return self._json({"status": "STORED", "name": name})
            except Exception as e:
                log.error("Image upload error: %s", e)
                return self._json({"status": "ERROR", "msg": str(e)}, 400)

        # --- Task 7 live board and Task 6 launcher ----------------------------
        if self.path.startswith(("/api/t7/", "/api/cortex/", "/api/adcs/")):
            n = int(self.headers.get("Content-Length", 0) or 0)
            try:
                body = json.loads(self.rfile.read(n) or b"{}") if n else {}
            except ValueError:
                body = {}
            try:
                if self.path == "/api/t7/connect":
                    return self._json({"ok": True, **t7_link().connect(body.get("port") or "SIM")})
                if self.path == "/api/t7/disconnect":
                    t7_link().disconnect()
                    return self._json({"ok": True})
                if self.path == "/api/t7/send":
                    t7_link().send(body.get("cmd", ""))
                    return self._json({"ok": True})
                if self.path == "/api/t7/analyse":
                    run_dir = os.path.join(TASK_RUN_DIR, "ned_session_" + datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S"))
                    os.makedirs(run_dir, exist_ok=True)
                    cap = os.path.join(run_dir, "session_capture.txt")
                    if t7_link().dump(cap) < 50:
                        return self._json({"ok": False, "error": "not enough data in this session yet"})
                    p = subprocess.run([TASK_PYTHON, os.path.join(HERE_DIR, "task_runner.py"), "ned", run_dir, cap],
                                       capture_output=True, text=True, timeout=300, cwd=HERE_DIR)
                    return self._json(json.loads(p.stdout.strip().splitlines()[-1]) if p.stdout.strip()
                                      else {"ok": False, "error": p.stderr[-400:]})
                if self.path == "/api/adcs/reset":
                    live_adcs().reset()
                    return self._json({"ok": True})
                if self.path == "/api/adcs/q10":
                    live_adcs().set_q10(float(body.get("q", 10)))
                    return self._json({"ok": True})
                if self.path == "/api/adcs/usb":
                    if body.get("port"):
                        live_adcs().usb_connect(body["port"])
                    else:
                        live_adcs().usb_disconnect()
                    return self._json({"ok": True})
                if self.path == "/api/cortex/start":
                    return self._json({"ok": True, **cortex_start(body.get("server") or None)})
                if self.path == "/api/cortex/stop":
                    cortex_stop()
                    return self._json({"ok": True})
            except Exception as e:
                msg = str(e)
                if "Permission denied" in msg:
                    msg += " - your user may not open serial ports: run  sudo usermod -aG uucp $USER  (Arch; dialout on Ubuntu), then log out and back in"
                return self._json({"ok": False, "error": msg})
            return self._json({"ok": False, "error": "unknown endpoint"}, 404)

        # --- Hackathon task test bench: run a task's code on an upload or demo data ---
        if self.path.startswith("/api/task/"):
            task = self.path.rsplit("/", 1)[-1]
            if task not in ("adcs", "detect", "thermal", "fusion", "ned", "cltu"):
                return self._json({"ok": False, "error": "unknown task"}, 404)
            n = int(self.headers.get("Content-Length", 0) or 0)
            if n > 60 * 1024 * 1024:
                return self._json({"ok": False, "error": "upload too large"}, 413)
            run_dir = os.path.join(TASK_RUN_DIR, "%s_%s" % (task, datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%S%f")))
            os.makedirs(run_dir, exist_ok=True)
            args = []
            if n:
                fname = "".join(c for c in os.path.basename(self.headers.get("X-Filename", "upload.bin"))
                                if c.isalnum() or c in "._-") or "upload.bin"
                fpath = os.path.join(run_dir, "input_" + fname)
                with open(fpath, "wb") as f:
                    f.write(self.rfile.read(n))
                args.append(fpath)
            try:
                p = subprocess.run([TASK_PYTHON, os.path.join(HERE_DIR, "task_runner.py"), task, run_dir, *args],
                                   capture_output=True, text=True, timeout=900, cwd=HERE_DIR)
                out = json.loads(p.stdout.strip().splitlines()[-1]) if p.stdout.strip() else \
                    {"ok": False, "error": (p.stderr or "no output")[-400:]}
            except subprocess.TimeoutExpired:
                out = {"ok": False, "error": "analysis timed out"}
            except Exception as e:
                out = {"ok": False, "error": str(e)}
            gds_log("TASK %s %s" % (task, "OK" if out.get("ok") else "FAILED: " + str(out.get("error", ""))[:80]))
            return self._json(out)

        if self.path != "/api/command":
            return self._json({"status": "ERROR", "msg": "unknown endpoint"}, 404)

        try:
            length = int(self.headers.get("Content-Length", 0))
            req = json.loads(self.rfile.read(length).decode("utf-8"))
            cmd_str = req.get("command", "").strip()
            if not cmd_str:
                return self._json({"status": "ERROR", "msg": "Empty command"}, 400)

            # Ensure "TC " prefix is attached for telecommands if omitted
            cmd_upper = cmd_str.upper()
            if not cmd_upper.startswith("TC ") and not cmd_upper.startswith("STATUS"):
                cmd_str = f"TC {cmd_str}"

            # Auto-fill current UTC epoch if TIME_SYNC has no timestamp parameter or 0
            parts = cmd_str.split()
            if len(parts) >= 2 and parts[1].upper() == "TIME_SYNC":
                if len(parts) == 2 or parts[2] in ("0", "", "undefined", "null"):
                    cmd_str = f"TC TIME_SYNC {int(time.time())}"

            log.info("CMD uplink request: %s", cmd_str)
            wire = f"{cmd_str}\r\n".encode("utf-8")
            cltu_hex = None
            if BENCH_LINK["on"] and cmd_str.upper().startswith("TC "):
                # OBC bench link (test build): no ground radio, so the GS builds the telecommand itself -
                # as a full CCSDS CLTU (Task 4 chain), which the OBC decodes; GS_UPLINK=pus sends the bare packet.
                try:
                    import tc_builder
                    pkt = tc_builder.build(cmd_str)
                    if os.environ.get("GS_UPLINK", "cltu") == "pus":
                        wire = b"TCPKT:" + pkt.hex().upper().encode() + b"\n"
                    else:
                        cl = cltu_encode(pkt)
                        cltu_hex = cl.hex().upper()
                        wire = b"TCCLTU:" + cltu_hex.encode() + b"\n"
                        gds_log("CLTU %d B (SCID 0x%03X, FSN %d): %s" % (len(cl), BENCH_SCID, (_cltu_fsn[0] - 1) & 0xFF,
                                                                        " ".join(cltu_hex[i:i + 2] for i in range(0, min(len(cltu_hex), 48), 2)) + " ..."))
                except ValueError as e:
                    return self._json({"status": "ERROR", "msg": str(e)}, 400)
            with serial_lock:
                ser = serial_port_obj
                if ser and ser.is_open:
                    ser.write(wire)
                    ser.flush()
                    sent = True
                else:
                    sent = False

            if sent:
                parts = cmd_str.split()
                cmd_name = parts[1].upper() if len(parts) >= 2 else ""
                TC_NAME_TO_ID = {
                    "REBOOT_OBC": 0x01, "REBOOT_HELTEC": 0x02, "SET_TM_RATE": 0x03,
                    "SET_LORA": 0x05, "GPS_POWER": 0x06, "TIME_SYNC": 0x07, "PI5_CONTROL": 0x08,
                    "REQUEST_HK": 0x09, "PING": 0x0A, "REQUEST_TM": 0x0B, "ENABLE_TM": 0x0C,
                    "SDR_FREQ": 0x20, "SDR_RATE": 0x21, "SDR_GAIN": 0x22, "SDR_SCAN": 0x23,
                    "SDR_RECORD": 0x24, "SDR_GET_SPECTRUM": 0x25,
                    "SET_MODE": 0x30, "EPS_RAIL": 0x31, "SET_BATT_THRESH": 0x32, "PI_POWER": 0x33,
                    "GET_FILE_LIST": 0x40, "DOWNLINK_FILE": 0x41, "SELF_TEST": 0x42,
                    "GET_BOOT_INFO": 0x43, "SENSOR_RESET": 0x44, "TX_ENABLE": 0x45, "MAG_SAMPLE": 0x46,
                    "CAM_CAPTURE": 0x50, "THERMAL_CAPTURE": 0x51, "CAM_INTERVAL": 0x52, "CAM_STOP": 0x53,
                    "GET_STATUS": 0x60, "CAPTURE_OPTICAL": 0x61, "RECORD_VIDEO": 0x62,
                    "CAPTURE_THERMAL": 0x64, "START_COMINT": 0x65, "STOP_COMINT": 0x66,
                    "REQUEST_DATA_SVC": 0x67, "CLOSE_DATA_SVC": 0x68, "ENTER_SAFE_MODE": 0x69,
                    "EXIT_SAFE_MODE": 0x6A, "SET_TEMP_THRESH": 0x6B, "START_THERM_MON": 0x6C,
                    "STOP_THERM_MON": 0x6D, "SPECTRUM_SWEEP": 0x6E, "START_TRIGGER_REC": 0x6F,
                    "CAPTURE_FUSION": 0x70, "RUN_MISSION_SEQ": 0x71, "ABORT_MISSION": 0x72,
                    "GET_MANIFEST": 0x73, "SHUTDOWN": 0x74, "START_LIVE_COMINT": 0x75, "STOP_LIVE_COMINT": 0x76,
                    "SCHEDULE_IMAGING": 0x54, "CHANNEL_POLICY": 0x55, "ADCS_LOG": 0x47,
                }
                cmd_id_val = TC_NAME_TO_ID.get(cmd_name)
                with state_lock:
                    telemetry_state["commands_sent"] += 1
                    telemetry_state["command_log"].insert(0, {
                        "utc": datetime.now(timezone.utc).isoformat(timespec="seconds"),
                        "cmd": cmd_str,
                        "id": cmd_id_val,
                        "cltu": cltu_hex,
                        "accepted": None,    # None = still waiting for the spacecraft
                        "executed": None,
                        "failure": None,
                    })
                    del telemetry_state["command_log"][60:]
                    m = re.search(r"SET_LORA\s+SF=(\d+)", cmd_str)
                    if m:
                        telemetry_state["lora_pending"] = f"WAIT_ACK SF{m.group(1)}"
                gds_log(f">>> CMD UPLINK: {cmd_str}")
                return self._json({"status": "SENT", "command": cmd_str})

            gds_log(f">>> CMD REJECTED (no serial link): {cmd_str}")
            return self._json({"status": "PORT_CLOSED", "command": cmd_str,
                               "msg": "No active serial connection to Ground Station board"})
        except Exception as e:
            log.error("Command handling error: %s", e)
            return self._json({"status": "ERROR", "msg": str(e)}, 400)

# ---------------------------------------------------------------------------
#  Entry point
# ---------------------------------------------------------------------------
BANNER = r"""
=============================================================================
   ___  _   _  ___  ___  ___   _  _____     ___  ___  ___
  / __|| | | || _ )| __|/ __| /_\|_   _|   / __||   \/ __|
 | (__ | |_| || _ \| _| \__ \/ _ \ | |    | (_ ||  |)\__ \
  \___| \___/ |___/|___||___/_/ \_\|_|     \___||___/|___/

  {mission}  GROUND DATA SYSTEM          STATION: {station}
  MET {met}   UTC {utc}
  DASHBOARD  http://localhost:{port}
  TELEMETRY  GET /api/telemetry | /api/health | /api/history?n=100
  UPLINK     POST /api/command   {{"command": "TC PING 42"}}
  ARCHIVE    {archive}
=============================================================================
"""

def run():
    threading.Thread(target=serial_reader_thread, daemon=True).start()

    # Serve index.html from this script's directory
    os.chdir(os.path.dirname(os.path.abspath(__file__)))

    # FIX: ThreadingHTTPServer — the old single-threaded HTTPServer stalled
    # every request as soon as one client held the /events SSE stream open.
    httpd = ThreadingHTTPServer(("", HTTP_PORT), GDSHandler)
    httpd.daemon_threads = True

    print(BANNER.format(
        mission=MISSION_NAME, station=STATION_ID, met=met_string(),
        utc=datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
        port=HTTP_PORT, archive=os.path.relpath(_archive_path)))
    log.info("GDS online — awaiting telemetry.")

    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        log.info("GDS shutdown requested — closing.")
        httpd.shutdown()

if __name__ == "__main__":
    run()
