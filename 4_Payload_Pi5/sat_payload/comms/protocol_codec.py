"""
protocol_codec.py — ICD Binary Framing & Serialization Protocol (Pure Binary Mode)
Raspberry Pi 5 Satellite Payload System
ICD Version: 0x02 (Frozen with ESP32 OBC)
"""

import struct
from enum import IntEnum
from dataclasses import dataclass, field
from typing import Optional, Tuple, Dict, Any, List


class PacketType(IntEnum):
    CMD_REQUEST = 0x01
    CMD_ACK = 0x02
    TM_PERIODIC = 0x03
    TM_EVENT = 0x04
    TM_COMINT = 0x05
    HEARTBEAT = 0x06
    TLM_ARCHIVE = 0x07
    # Task 3 payload chain: RF channel arbitration with the OBC + live ADCS
    CHANNEL_REQ = 0x08      # Pi -> OBC : u8 kind, u32 bytes, u16 est_s
    CHANNEL_GRANT = 0x09    # OBC -> Pi : u8 granted, u8 policy, u16 max_s
    CHANNEL_RELEASE = 0x0A  # Pi -> OBC : u8 result, u32 bytes_sent
    ADCS_UPDATE = 0x0B      # OBC -> Pi : 27-byte ADCS snapshot @ 5 Hz


class CommandStatus(IntEnum):
    OK = 0x00
    INVALID_PARAM = 0x01
    BUSY_CONFLICT = 0x02
    DEVICE_ERROR = 0x03
    STORAGE_CRITICAL = 0x04
    TIMEOUT = 0x05
    UNKNOWN_COMMAND = 0x06


class ExecutionState(IntEnum):
    RECEIVED = 0x01
    STARTED = 0x02
    RUNNING = 0x03
    COMPLETED = 0x04
    FAILED = 0x05
    TIMEOUT = 0x06


class SystemState(IntEnum):
    BOOT = 0x00
    NORMAL = 0x01
    SAFE_MODE = 0x02
    FAULT = 0x03


class PayloadActivity(IntEnum):
    IDLE = 0x00
    OPTICAL_STILL = 0x01
    OPTICAL_VIDEO = 0x02
    THERMAL_POLL = 0x03
    THERMAL_MONITOR = 0x04
    COMINT_SINGLE_LOCK = 0x05
    COMINT_SWEEP = 0x06
    COMINT_TRIGGER = 0x07
    MISSION_SEQUENCE = 0x08
    DOWNLINK_ACTIVE = 0x09
    COMINT_STREAMING = 0x0A
    VIDEO_STREAMING = 0x0B


# 24-Class ONNX Modulation ID to Name Mapping Table (For Ground Station GUI & OBC)
MODULATION_CLASS_LIST: List[str] = [
    "OOK", "4ASK", "8ASK", "BPSK", "QPSK", "8PSK", "16PSK", "32PSK",
    "16APSK", "32APSK", "64APSK", "128APSK", "16QAM", "32QAM", "64QAM", "128QAM",
    "256QAM", "AM-SSB-WC", "AM-SSB-SC", "AM-DSB-WC", "AM-DSB-SC", "FM", "GMSK", "OQPSK"
]

MODULATION_NAME_TO_ID: Dict[str, int] = {name: idx for idx, name in enumerate(MODULATION_CLASS_LIST)}
MODULATION_ID_TO_NAME: Dict[int, str] = {idx: name for idx, name in enumerate(MODULATION_CLASS_LIST)}


@dataclass
class CommandRequest:
    seq_num: int
    action: str
    params: Dict[str, Any] = field(default_factory=dict)
    proto_ver: int = 0x02


@dataclass
class CommandAck:
    seq_num: int
    status: CommandStatus
    exec_state: ExecutionState
    details: str = ""
    proto_ver: int = 0x02


@dataclass
class TelemetryPacket:
    cpu_temp: float
    cpu_load_pct: float
    ram_used_pct: float
    storage_used_pct: float
    system_state: SystemState
    payload_activity: PayloadActivity
    uptime_sec: int
    battery_ok: bool = True
    proto_ver: int = 0x02


@dataclass
class ThermalAlertPacket:
    max_temp_c: float
    min_temp_c: float
    avg_temp_c: float
    hotspot_x: int
    hotspot_y: int
    cluster_area_px: int
    threshold_c: float
    auto_saved: bool = True
    proto_ver: int = 0x02


@dataclass
class ComintResultPacket:
    carrier_khz: int
    rel_power_db: float
    est_snr_db: float
    est_bw_khz: int
    mod_class_id: int
    confidence_pct: int
    doa_bearing_deg: Optional[float] = None
    doa_valid: bool = False
    proto_ver: int = 0x02


@dataclass
class HeartbeatPacket:
    uptime_sec: int
    system_state: SystemState
    payload_activity: PayloadActivity
    proto_ver: int = 0x02


class CRC16CCITT:
    """
    CRC-16/CCITT-FALSE implementation
    Polynomial: 0x1021, Initial: 0xFFFF, RefIn: False, RefOut: False, XorOut: 0x0000
    """
    @staticmethod
    def calculate(data: bytes) -> int:
        crc = 0xFFFF
        for byte in data:
            crc ^= (byte << 8)
            for _ in range(8):
                if crc & 0x8000:
                    crc = ((crc << 1) ^ 0x1021) & 0xFFFF
                else:
                    crc = (crc << 1) & 0xFFFF
        return crc


class ProtocolCodec:
    SYNC_BYTE_1 = 0xAA
    SYNC_BYTE_2 = 0x55
    CURRENT_VERSION = 0x02
    HEADER_SIZE = 7  # SYNC1(1B), SYNC2(1B), VER(1B), TYPE(1B), SEQ(2B), LEN(1B)
    CRC_SIZE = 2     # CRC16(2B)

    @classmethod
    def encode_binary_frame(cls, pkt_type: PacketType, seq_num: int, payload_bytes: bytes, proto_ver: int = 0x02) -> bytes:
        """
        Frame layout:
        [SYNC1 0xAA][SYNC2 0x55][PROTO_VER=0x02][PKT_TYPE][SEQ_NUM(2B)][PAYLOAD_LEN(1B)][PAYLOAD_DATA...][CRC16_H][CRC16_L]
        All multi-byte fields are Big-Endian.
        CRC16 covers: [PROTO_VER] through end of [PAYLOAD_DATA]
        """
        payload_len = min(len(payload_bytes), 255)
        payload_trimmed = payload_bytes[:payload_len]

        # Header payload excluding sync bytes
        header_core = struct.pack(">BBHB", proto_ver, int(pkt_type), seq_num & 0xFFFF, payload_len)
        data_to_crc = header_core + payload_trimmed
        crc16 = CRC16CCITT.calculate(data_to_crc)

        frame = struct.pack(">BB", cls.SYNC_BYTE_1, cls.SYNC_BYTE_2) + data_to_crc + struct.pack(">H", crc16)
        return frame

    @classmethod
    def decode_binary_frame(cls, buffer: bytes) -> Tuple[Optional[Tuple[PacketType, int, bytes]], int]:
        """
        Finds and decodes the first valid binary frame in buffer.
        Returns: ((pkt_type, seq_num, payload_bytes), bytes_consumed)
        If incomplete or corrupt, returns (None, bytes_consumed).
        """
        buf_len = len(buffer)
        if buf_len < cls.HEADER_SIZE + cls.CRC_SIZE:
            return None, 0

        # Find sync bytes
        sync_idx = -1
        for i in range(buf_len - 1):
            if buffer[i] == cls.SYNC_BYTE_1 and buffer[i + 1] == cls.SYNC_BYTE_2:
                sync_idx = i
                break

        if sync_idx == -1:
            return None, buf_len - 1

        if sync_idx > 0:
            return None, sync_idx  # Discard junk before sync

        if buf_len < cls.HEADER_SIZE + cls.CRC_SIZE:
            return None, 0

        proto_ver, pkt_type_raw, seq_num, payload_len = struct.unpack(">BBHB", buffer[2:7])
        total_frame_len = cls.HEADER_SIZE + payload_len + cls.CRC_SIZE

        if buf_len < total_frame_len:
            return None, 0  # Wait for full payload + CRC

        payload_bytes = buffer[7 : 7 + payload_len]
        received_crc = struct.unpack(">H", buffer[7 + payload_len : total_frame_len])[0]

        data_to_crc = buffer[2 : 7 + payload_len]
        computed_crc = CRC16CCITT.calculate(data_to_crc)

        if computed_crc != received_crc:
            # Corrupted frame, discard sync bytes and search again
            return None, 2

        try:
            pkt_type = PacketType(pkt_type_raw)
        except ValueError:
            return None, 2

        return (pkt_type, seq_num, payload_bytes), total_frame_len
