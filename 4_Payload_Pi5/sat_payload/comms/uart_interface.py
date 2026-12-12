"""
uart_interface.py — 3.3V UART Driver & Binary Telemetry/Command Transport Layer
Raspberry Pi 5 Satellite Payload System
ICD Version: 0x02 (Pure Binary Protocol)
"""

import os
import sys
import time
import struct
import logging
import threading
from typing import Optional, Callable, Dict, Any

try:
    import serial
except ImportError:
    serial = None

from .protocol_codec import (
    ProtocolCodec, PacketType, CommandRequest, CommandAck,
    TelemetryPacket, HeartbeatPacket, ThermalAlertPacket, ComintResultPacket
)

logger = logging.getLogger("UARTInterface")


class UARTInterface:
    def __init__(self, config: Dict[str, Any]):
        self.port = config.get("port", "/dev/ttyAMA0")
        self.baudrate = config.get("baudrate", 115200)
        self.timeout = config.get("timeout_sec", 0.1)
        self.base_data_dir = config.get("base_data_dir", "mission_data")

        self._ser: Optional[Any] = None
        self._running = False
        self._thread: Optional[threading.Thread] = None
        self._rx_buffer = bytearray()
        self._lock = threading.Lock()

        # Telemetry & Diagnostics
        self.rx_bytes_total = 0
        self.tx_bytes_total = 0
        self.crc_errors_total = 0
        self.frames_received_total = 0

        # Callbacks
        self.on_command_received: Optional[Callable[[CommandRequest], None]] = None
        self.on_archive_received: Optional[Callable[[bytes], None]] = None
        # Task 3 payload chain (see downlink/channel_negotiator.py)
        self.on_channel_grant: Optional[Callable[[bool, int, int], None]] = None
        self.on_adcs_update: Optional[Callable[[Dict[str, Any]], None]] = None

        # Archive log path
        self._archive_path = os.path.join(self.base_data_dir, "logs", "ccsds_archive.bin")

    def start(self) -> bool:
        """Opens UART port and starts background non-blocking listener thread."""
        if serial is None:
            logger.warning("pyserial module not installed. Running in UART Emulation/Mock mode.")
            self._running = True
            return True

        try:
            # serial_for_url: a device ("/dev/ttyAMA0") on the Pi, or "socket://192.168.4.1:5000" when a laptop
            # plays the payload computer on the Wi-Fi test bench (same ICD bytes, carried over TCP).
            self._ser = serial.serial_for_url(
                self.port,
                baudrate=self.baudrate,
                bytesize=serial.EIGHTBITS,
                parity=serial.PARITY_NONE,
                stopbits=serial.STOPBITS_ONE,
                timeout=self.timeout
            )
            self._running = True
            self._thread = threading.Thread(target=self._reader_loop, name="UARTReader", daemon=True)
            self._thread.start()
            logger.info(f"UART port {self.port} opened successfully at {self.baudrate} bps (8N1, Binary Mode).")
            return True
        except Exception as e:
            logger.warning(f"Could not open hardware UART port {self.port}: {e}. Falling back to virtual mock.")
            self._running = True
            return False

    def stop(self):
        """Stops background reader thread and closes UART port safely."""
        self._running = False
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=1.0)
        if self._ser and self._ser.is_open:
            try:
                self._ser.close()
            except Exception:
                pass
        logger.info("UART interface stopped.")

    def _reader_loop(self):
        """Continuous background loop accumulating bytes and extracting validated binary packets."""
        while self._running:
            try:
                if self._ser and self._ser.in_waiting > 0:
                    chunk = self._ser.read(self._ser.in_waiting)
                    if chunk:
                        with self._lock:
                            self.rx_bytes_total += len(chunk)
                            self._rx_buffer.extend(chunk)
                        self._process_rx_buffer()
                else:
                    time.sleep(0.005)
            except Exception as e:
                logger.error(f"UART read error: {e}")
                time.sleep(0.1)

    def _process_rx_buffer(self):
        """Processes accumulated buffer strictly for binary frames (0xAA 0x55 + CRC16)."""
        # Frames are extracted under the lock but dispatched AFTER releasing it:
        # handlers reply (send_ack -> _write_raw) and _write_raw takes the same
        # non-reentrant lock, so dispatching inside it deadlocked the reader
        # thread on the very first command.
        frames = []
        with self._lock:
            while len(self._rx_buffer) >= ProtocolCodec.HEADER_SIZE + ProtocolCodec.CRC_SIZE:
                decoded, consumed = ProtocolCodec.decode_binary_frame(bytes(self._rx_buffer))
                if decoded is not None:
                    self.frames_received_total += 1
                    del self._rx_buffer[:consumed]
                    frames.append(decoded)
                elif consumed > 0:
                    self.crc_errors_total += 1
                    del self._rx_buffer[:consumed]
                else:
                    break  # Incomplete frame, wait for more bytes
        for pkt_type, seq_num, payload_bytes in frames:
            self._dispatch_binary_packet(pkt_type, seq_num, payload_bytes)

    def _dispatch_binary_packet(self, pkt_type: PacketType, seq_num: int, payload_bytes: bytes):
        """Handles decoded binary packet and invokes registered application callbacks."""
        if pkt_type == PacketType.CMD_REQUEST:
            action_str = payload_bytes.decode('utf-8', errors='ignore')
            parts = action_str.split(";", 1)
            action = parts[0].upper()
            params = {}
            if len(parts) > 1 and parts[1]:
                for item in parts[1].split(";"):
                    if "=" in item:
                        k, v = item.split("=", 1)
                        params[k.strip().lower()] = v.strip()

            cmd = CommandRequest(seq_num=seq_num, action=action, params=params)
            logger.info(f"Binary Command Dispatched: SEQ={seq_num}, Action={action}")
            if self.on_command_received:
                self.on_command_received(cmd)

        elif pkt_type == PacketType.CHANNEL_GRANT and len(payload_bytes) >= 4:
            granted, policy, max_s = struct.unpack(">BBH", payload_bytes[:4])
            logger.info(f"OBC channel {'GRANT' if granted else 'DENY'}: policy={policy} max={max_s}s")
            if self.on_channel_grant:
                self.on_channel_grant(bool(granted), policy, max_s)
        elif pkt_type == PacketType.ADCS_UPDATE and len(payload_bytes) >= 27:
            if self.on_adcs_update:
                self.on_adcs_update(decode_adcs_update(payload_bytes))
        elif pkt_type == PacketType.TLM_ARCHIVE:
            # Dual-copy redundant archive of OBC CCSDS housekeeping packets
            try:
                os.makedirs(os.path.dirname(self._archive_path), exist_ok=True)
                with open(self._archive_path, "ab") as f:
                    f.write(payload_bytes)
                logger.debug(f"Archived {len(payload_bytes)} bytes of OBC telemetry to '{self._archive_path}'")
                if self.on_archive_received:
                    self.on_archive_received(payload_bytes)
            except Exception as e:
                logger.error(f"Error archiving TLM packet: {e}")

    def send_ack(self, ack: CommandAck) -> bool:
        """
        Transmits Command Acknowledgement to ESP32 (Binary Header + Details UTF-8).
        Payload Layout: [STATUS (1B)][EXEC_STATE (1B)][DETAILS (UTF-8 Bytes...)]
        """
        payload = struct.pack(">BB", int(ack.status) & 0xFF, int(ack.exec_state) & 0xFF) + ack.details.encode('utf-8')
        frame = ProtocolCodec.encode_binary_frame(PacketType.CMD_ACK, ack.seq_num, payload, proto_ver=ack.proto_ver)
        return self._write_raw(frame)

    def send_telemetry(self, tm: TelemetryPacket, seq_num: int = 0) -> bool:
        """
        Transmits periodic spacecraft payload health packet to ESP32 (Lossless 12-byte payload).
        Wire format: ">hBBBIBBB"
        [cpu_temp_x100(2B)][cpu_load(1B)][ram_used(1B)][stor_used(1B)][uptime(4B)][sys_st(1B)][act_st(1B)][bat_ok(1B)]
        """
        cpu_temp_x100 = int(round(max(min(tm.cpu_temp, 327.0), -327.0) * 100))
        cpu_load = int(round(max(min(tm.cpu_load_pct, 100.0), 0.0)))
        ram_used = int(round(max(min(tm.ram_used_pct, 100.0), 0.0)))
        stor_used = int(round(max(min(tm.storage_used_pct, 100.0), 0.0)))
        uptime = int(tm.uptime_sec) & 0xFFFFFFFF
        sys_st = int(tm.system_state) & 0xFF
        act_st = int(tm.payload_activity) & 0xFF
        bat_ok = 1 if tm.battery_ok else 0

        payload = struct.pack(">hBBBIBBB", cpu_temp_x100, cpu_load, ram_used, stor_used, uptime, sys_st, act_st, bat_ok)
        frame = ProtocolCodec.encode_binary_frame(PacketType.TM_PERIODIC, seq_num, payload, proto_ver=tm.proto_ver)
        return self._write_raw(frame)

    def send_thermal_alert(self, alert: ThermalAlertPacket, seq_num: int = 0) -> bool:
        """
        Transmits immediate event-driven thermal hotspot alert to ESP32 (Lossless 13-byte payload).
        Wire format: ">hhhBBHhB"
        [max_x100(2B)][min_x100(2B)][avg_x100(2B)][hx(1B)][hy(1B)][area(2B)][thresh_x100(2B)][saved(1B)]
        """
        max_t_x100 = int(round(max(min(alert.max_temp_c, 327.0), -327.0) * 100))
        min_t_x100 = int(round(max(min(alert.min_temp_c, 327.0), -327.0) * 100))
        avg_t_x100 = int(round(max(min(alert.avg_temp_c, 327.0), -327.0) * 100))
        hx = int(alert.hotspot_x) & 0xFF
        hy = int(alert.hotspot_y) & 0xFF
        area = int(alert.cluster_area_px) & 0xFFFF
        thresh_x100 = int(round(max(min(alert.threshold_c, 327.0), -327.0) * 100))
        saved = 1 if alert.auto_saved else 0

        payload = struct.pack(">hhhBBHhB", max_t_x100, min_t_x100, avg_t_x100, hx, hy, area, thresh_x100, saved)
        frame = ProtocolCodec.encode_binary_frame(PacketType.TM_EVENT, seq_num, payload, proto_ver=alert.proto_ver)
        return self._write_raw(frame)

    def send_comint(self, result: ComintResultPacket, seq_num: int = 0) -> bool:
        """
        Transmits live COMINT signal classification and DOA bearing to ESP32/LoRa (15-byte payload).
        Wire format: ">IhhHBBhB"
        [carrier_khz(4B)][pwr_x10(2B)][snr_x10(2B)][bw_khz(2B)][mod_id(1B)][conf_pct(1B)][doa_x10(2B)][doa_valid(1B)]
        """
        carrier_khz = int(result.carrier_khz) & 0xFFFFFFFF
        rel_pwr_x10 = int(round(max(min(result.rel_power_db, 327.0), -327.0) * 10))
        snr_x10 = int(round(max(min(result.est_snr_db, 327.0), -327.0) * 10))
        bw_khz = int(result.est_bw_khz) & 0xFFFF
        mod_id = int(result.mod_class_id) & 0xFF
        conf_pct = int(min(max(result.confidence_pct, 0), 100)) & 0xFF
        doa_deg = result.doa_bearing_deg if result.doa_bearing_deg is not None else 0.0
        doa_x10 = int(round(max(min(doa_deg, 327.0), -327.0) * 10))
        doa_valid = 1 if (result.doa_valid and result.doa_bearing_deg is not None) else 0

        payload = struct.pack(">IhhHBBhB", carrier_khz, rel_pwr_x10, snr_x10, bw_khz, mod_id, conf_pct, doa_x10, doa_valid)
        frame = ProtocolCodec.encode_binary_frame(PacketType.TM_COMINT, seq_num, payload, proto_ver=result.proto_ver)
        return self._write_raw(frame)

    def send_heartbeat(self, hb: HeartbeatPacket, seq_num: int = 0) -> bool:
        """
        Transmits keepalive heartbeat packet (6-byte payload).
        Wire format: ">IBB" [uptime_sec(4B)][sys_st(1B)][act_st(1B)]
        """
        payload = struct.pack(">IBB", hb.uptime_sec & 0xFFFFFFFF, int(hb.system_state) & 0xFF, int(hb.payload_activity) & 0xFF)
        frame = ProtocolCodec.encode_binary_frame(PacketType.HEARTBEAT, seq_num, payload, proto_ver=hb.proto_ver)
        return self._write_raw(frame)

    def send_channel_request(self, kind: int, nbytes: int, est_s: int) -> bool:
        """Ask the OBC for the RF channel. kind: 1 = file downlink, 2 = live video."""
        payload = struct.pack(">BIH", kind & 0xFF, min(int(nbytes), 0xFFFFFFFF), min(int(est_s), 0xFFFF))
        return self._write_raw(ProtocolCodec.encode_binary_frame(PacketType.CHANNEL_REQ, 0, payload))

    def send_channel_release(self, result: int, nbytes: int) -> bool:
        payload = struct.pack(">BI", result & 0xFF, min(int(nbytes), 0xFFFFFFFF))
        return self._write_raw(ProtocolCodec.encode_binary_frame(PacketType.CHANNEL_RELEASE, 0, payload))

    def _write_raw(self, data: bytes) -> bool:
        """Thread-safe raw transmit over UART."""
        if not self._running:
            return False
        try:
            with self._lock:
                if self._ser and self._ser.is_open:
                    self._ser.write(data)
                    self._ser.flush()
                self.tx_bytes_total += len(data)
            return True
        except Exception as e:
            logger.error(f"UART transmit error: {e}")
            return False

    def inject_mock_command(self, cmd: CommandRequest):
        """Allows testing without physical serial hardware attached."""
        if self.on_command_received:
            logger.info(f"Injecting Mock Command: SEQ={cmd.seq_num}, Action={cmd.action}")
            self.on_command_received(cmd)


def decode_adcs_update(b: bytes) -> Dict[str, Any]:
    """27-byte OBC ADCS snapshot (payload_chain.c snapshot_to_wire)."""
    t_s, t_ms = struct.unpack(">IH", b[0:6])
    q = [v / 16384.0 for v in struct.unpack(">4h", b[6:14])]
    rpy = [v / 100.0 for v in struct.unpack(">3h", b[14:20])]
    gyro = [v / 16.0 for v in struct.unpack(">3h", b[20:26])]
    valid = b[26]
    return {
        "adcs_t": round(t_s + t_ms / 1000.0, 3),
        "q": [round(v, 4) for v in q],
        "rpy_deg": [round(v, 2) for v in rpy],
        "gyro_dps": [round(v, 2) for v in gyro],
        "att_valid": bool(valid & 1), "rates_valid": bool(valid & 2), "time_valid": bool(valid & 4),
        "rx_time": round(time.time(), 3),
    }
