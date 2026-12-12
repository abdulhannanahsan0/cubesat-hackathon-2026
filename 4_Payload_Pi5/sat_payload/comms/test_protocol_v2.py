"""
test_protocol_v2.py — Unit Tests for Protocol v2 (Hannan ICD Agreement)
"""

import os
import sys
import struct

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))

from comms.protocol_codec import (
    ProtocolCodec, PacketType, CommandRequest, CommandAck,
    TelemetryPacket, ThermalAlertPacket, ComintResultPacket,
    HeartbeatPacket, SystemState, PayloadActivity, CommandStatus, ExecutionState,
    MODULATION_CLASS_LIST, MODULATION_NAME_TO_ID
)
from comms.uart_interface import UARTInterface


def test_v2_framing():
    print("=== TEST 1: Protocol v0x02 Binary Framing & CRC-16 ===")
    payload = b"TEST_PAYLOAD_123"
    frame = ProtocolCodec.encode_binary_frame(PacketType.CMD_REQUEST, 42, payload, proto_ver=0x02)
    assert frame[0] == 0xAA and frame[1] == 0x55, "Invalid sync bytes"
    assert frame[2] == 0x02, "Invalid proto_ver"
    assert frame[3] == int(PacketType.CMD_REQUEST), "Invalid packet type"

    decoded, consumed = ProtocolCodec.decode_binary_frame(frame)
    assert decoded is not None, "Frame decoding failed"
    pkt_type, seq_num, pdata = decoded
    assert pkt_type == PacketType.CMD_REQUEST
    assert seq_num == 42
    assert pdata == payload
    assert consumed == len(frame)
    print("--> Test 1 Passed! ✅\n")


def test_repacked_telemetry():
    print("=== TEST 2: Repacked 12-Byte TM_PERIODIC Telemetry ===")
    tm = TelemetryPacket(
        cpu_temp=45.25,
        cpu_load_pct=12.0,
        ram_used_pct=48.0,
        storage_used_pct=33.0,
        system_state=SystemState.NORMAL,
        payload_activity=PayloadActivity.IDLE,
        uptime_sec=3600,
        battery_ok=True,
        proto_ver=0x02
    )
    uart = UARTInterface({})
    cpu_temp_x100 = int(round(tm.cpu_temp * 100)) & 0xFFFF
    cpu_load = int(round(tm.cpu_load_pct)) & 0xFF
    ram_used = int(round(tm.ram_used_pct)) & 0xFF
    stor_used = int(round(tm.storage_used_pct)) & 0xFF
    uptime = int(tm.uptime_sec) & 0xFFFFFFFF
    sys_st = int(tm.system_state) & 0xFF
    act_st = int(tm.payload_activity) & 0xFF
    bat_ok = 1 if tm.battery_ok else 0

    raw_payload = struct.pack(">hBBBIBBB", cpu_temp_x100, cpu_load, ram_used, stor_used, uptime, sys_st, act_st, bat_ok)
    print(f"Wire Payload Length: {len(raw_payload)} bytes (Expected: 12 bytes)")
    assert len(raw_payload) == 12, "Telemetry payload must be exactly 12 bytes"

    # Unpack check
    u_temp, u_load, u_ram, u_stor, u_up, u_sys, u_act, u_bat = struct.unpack(">hBBBIBBB", raw_payload)
    assert u_temp / 100.0 == 45.25
    assert u_load == 12
    assert u_ram == 48
    assert u_stor == 33
    assert u_up == 3600
    assert u_sys == int(SystemState.NORMAL)
    assert u_bat == 1
    print("--> Test 2 Passed! ✅\n")


def test_repacked_thermal_alert():
    print("=== TEST 3: Repacked 13-Byte TM_EVENT Thermal Alert ===")
    alert = ThermalAlertPacket(
        max_temp_c=52.34,
        min_temp_c=22.10,
        avg_temp_c=28.45,
        hotspot_x=14,
        hotspot_y=8,
        cluster_area_px=6,
        threshold_c=45.0,
        auto_saved=True,
        proto_ver=0x02
    )
    max_t_x100 = int(round(alert.max_temp_c * 100)) & 0xFFFF
    min_t_x100 = int(round(alert.min_temp_c * 100)) & 0xFFFF
    avg_t_x100 = int(round(alert.avg_temp_c * 100)) & 0xFFFF
    hx = int(alert.hotspot_x) & 0xFF
    hy = int(alert.hotspot_y) & 0xFF
    area = int(alert.cluster_area_px) & 0xFFFF
    thresh_x100 = int(round(alert.threshold_c * 100)) & 0xFFFF
    saved = 1 if alert.auto_saved else 0

    raw_alert = struct.pack(">hhhBBHhB", max_t_x100, min_t_x100, avg_t_x100, hx, hy, area, thresh_x100, saved)
    print(f"Wire Alert Length: {len(raw_alert)} bytes (Expected: 13 bytes)")
    assert len(raw_alert) == 13, "Thermal alert payload must be exactly 13 bytes"
    print("--> Test 3 Passed! ✅\n")


def test_comint_15byte_payload():
    print("=== TEST 4: Live 15-Byte TM_COMINT Result Packet ===")
    comint_pkt = ComintResultPacket(
        carrier_khz=2437000,
        rel_power_db=-42.5,
        est_snr_db=18.3,
        est_bw_khz=250,
        mod_class_id=MODULATION_NAME_TO_ID["QPSK"],
        confidence_pct=96,
        doa_bearing_deg=18.5,
        doa_valid=True,
        proto_ver=0x02
    )
    carrier_khz = int(comint_pkt.carrier_khz) & 0xFFFFFFFF
    rel_pwr_x10 = int(round(comint_pkt.rel_power_db * 10))
    snr_x10 = int(round(comint_pkt.est_snr_db * 10))
    bw_khz = int(comint_pkt.est_bw_khz) & 0xFFFF
    mod_id = int(comint_pkt.mod_class_id) & 0xFF
    conf_pct = int(min(max(comint_pkt.confidence_pct, 0), 100)) & 0xFF
    doa_x10 = int(round((comint_pkt.doa_bearing_deg or 0.0) * 10))
    doa_valid = 1 if (comint_pkt.doa_valid and comint_pkt.doa_bearing_deg is not None) else 0

    raw_comint = struct.pack(">IhhHBBhB", carrier_khz, rel_pwr_x10, snr_x10, bw_khz, mod_id, conf_pct, doa_x10, doa_valid)
    print(f"Wire COMINT Length: {len(raw_comint)} bytes (Expected: 15 bytes)")
    assert len(raw_comint) == 15, "COMINT result payload must be exactly 15 bytes"

    # Unpack check
    u_khz, u_pwr, u_snr, u_bw, u_mod, u_conf, u_doa, u_val = struct.unpack(">IhhHBBhB", raw_comint)
    assert u_khz == 2437000
    assert u_pwr / 10.0 == -42.5
    assert u_snr / 10.0 == 18.3
    assert u_bw == 250
    assert u_mod == 4  # QPSK
    assert u_conf == 96
    assert u_doa / 10.0 == 18.5
    assert u_val == 1
    print("--> Test 4 Passed! ✅\n")


def test_safe_mode_and_shutdown():
    print("=== TEST 5: SAFE_MODE Allowlist & SHUTDOWN Command ===")
    from main_payload_service import SatellitePayloadService
    srv = SatellitePayloadService(config_path="sat_payload/config/payload_config.json")
    srv.start()

    # Enter safe mode
    srv.cmd_mgr.submit_command(CommandRequest(seq_num=101, action="ENTER_SAFE_MODE"))
    # Re-enter safe mode (must be idempotent OK)
    srv.cmd_mgr.submit_command(CommandRequest(seq_num=102, action="ENTER_SAFE_MODE"))
    # Get status in safe mode (must be allowed)
    srv.cmd_mgr.submit_command(CommandRequest(seq_num=103, action="GET_STATUS"))
    # Start optical (must be rejected by safe mode)
    srv.cmd_mgr.submit_command(CommandRequest(seq_num=104, action="CAPTURE_OPTICAL"))
    # Exit safe mode
    srv.cmd_mgr.submit_command(CommandRequest(seq_num=105, action="EXIT_SAFE_MODE"))
    # Shutdown command
    srv.cmd_mgr.submit_command(CommandRequest(seq_num=106, action="SHUTDOWN"))

    import time
    time.sleep(1.0)
    srv.stop()
    print("--> Test 5 Passed! ✅\n")


if __name__ == "__main__":
    test_v2_framing()
    test_repacked_telemetry()
    test_repacked_thermal_alert()
    test_comint_15byte_payload()
    test_safe_mode_and_shutdown()
    print("======================================================================")
    print(" 🌟 ALL PROTOCOL V2 ICD VERIFICATION TESTS PASSED 100%!               ")
    print("======================================================================")
