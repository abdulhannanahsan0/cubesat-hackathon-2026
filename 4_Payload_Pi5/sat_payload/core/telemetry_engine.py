"""
telemetry_engine.py — Telemetry Sampling, Circular Buffer & Periodic/Event Transmitter
Raspberry Pi 5 Satellite Payload System
ICD Version: 0x02 (2-Second Heartbeat + 10-Second Periodic + Live COMINT)
"""

import os
import time
import shutil
import logging
import threading
from collections import deque
from typing import Dict, Any, Optional

from comms.protocol_codec import (
    TelemetryPacket, ThermalAlertPacket, ComintResultPacket,
    HeartbeatPacket, SystemState, PayloadActivity
)
from comms.uart_interface import UARTInterface
from core.state_machine import PayloadStateMachine
from core.power_manager import PowerManager

logger = logging.getLogger("TelemetryEngine")


class TelemetryEngine:
    def __init__(self, config: Dict[str, Any], uart: UARTInterface, state_machine: PayloadStateMachine, power_mgr: PowerManager):
        self.config = config
        self.uart = uart
        self.state_machine = state_machine
        self.power_mgr = power_mgr

        tm_cfg = config.get("telemetry", {})
        self.sample_interval = tm_cfg.get("internal_sample_interval_sec", 1.0)
        self.lora_interval = tm_cfg.get("lora_periodic_interval_sec", 10.0)
        self.heartbeat_interval = tm_cfg.get("heartbeat_interval_sec", 2.0)
        self.buffer_size = tm_cfg.get("circular_buffer_size", 120)

        self._boot_time = time.time()
        self._circular_buffer = deque(maxlen=self.buffer_size)
        self._lock = threading.Lock()
        self._running = False
        self._thread: Optional[threading.Thread] = None

        self._log_file_path = os.path.join(config.get("system", {}).get("base_data_dir", "mission_data"), "logs", "telemetry.csv")
        self._init_log_file()

    def _init_log_file(self):
        """Ensures logs directory and CSV headers exist."""
        try:
            os.makedirs(os.path.dirname(self._log_file_path), exist_ok=True)
            if not os.path.exists(self._log_file_path):
                with open(self._log_file_path, "w") as f:
                    f.write("timestamp,uptime_sec,cpu_temp,cpu_load_pct,ram_used_pct,storage_used_pct,system_state,payload_activity\n")
        except Exception as e:
            logger.error(f"Could not initialize telemetry log file: {e}")

    def start(self):
        """Starts background sampling and telemetry transmission thread."""
        self._running = True
        self._thread = threading.Thread(target=self._telemetry_loop, name="TelemetryLoop", daemon=True)
        self._thread.start()
        logger.info("Telemetry Engine started (2s Heartbeat, 10s LoRa Periodic).")

    def stop(self):
        """Stops background telemetry thread."""
        self._running = False
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=1.0)
        logger.info("Telemetry Engine stopped.")

    def sample_telemetry(self) -> TelemetryPacket:
        """Samples instantaneous payload computer metrics."""
        now = time.time()
        uptime_sec = int(now - self._boot_time)
        cpu_temp = self.power_mgr.get_cpu_temperature()

        # System resource measurements
        cpu_load = 0.0
        ram_used_pct = 0.0
        storage_used_pct = 0.0

        try:
            import psutil
            cpu_load = psutil.cpu_percent(interval=None)
            ram_used_pct = psutil.virtual_memory().percent
        except ImportError:
            # Fallback approximations
            cpu_load = 5.0
            ram_used_pct = 25.0

        try:
            base_dir = self.config.get("system", {}).get("base_data_dir", ".")
            stat = shutil.disk_usage(base_dir)
            storage_used_pct = (stat.used / stat.total) * 100.0
        except Exception:
            storage_used_pct = 15.0

        pkt = TelemetryPacket(
            cpu_temp=round(cpu_temp, 1),
            cpu_load_pct=round(cpu_load, 1),
            ram_used_pct=round(ram_used_pct, 1),
            storage_used_pct=round(storage_used_pct, 1),
            system_state=self.state_machine.system_state,
            payload_activity=self.state_machine.payload_activity,
            uptime_sec=uptime_sec,
            battery_ok=True
        )

        with self._lock:
            self._circular_buffer.append(pkt)

        # Append to CSV log
        try:
            with open(self._log_file_path, "a") as f:
                f.write(f"{now:.2f},{uptime_sec},{pkt.cpu_temp},{pkt.cpu_load_pct},{pkt.ram_used_pct},{pkt.storage_used_pct},{pkt.system_state.name},{pkt.payload_activity.name}\n")
        except Exception:
            pass

        return pkt

    def _telemetry_loop(self):
        """Periodic loop: fast internal sampling + 2s Heartbeat + 10s LoRa Periodic."""
        last_lora_tx = 0.0
        last_hb_tx = 0.0

        while self._running:
            try:
                pkt = self.sample_telemetry()
                now = time.time()

                # 1. 2-Second Heartbeat to OBC (Item B3)
                if now - last_hb_tx >= self.heartbeat_interval:
                    self.emit_heartbeat()
                    last_hb_tx = now

                # 2. 10-Second LoRa Periodic Health Packet
                if now - last_lora_tx >= self.lora_interval:
                    self.uart.send_telemetry(pkt)
                    last_lora_tx = now

                time.sleep(self.sample_interval)
            except Exception as e:
                logger.error(f"Error in telemetry loop: {e}")
                time.sleep(1.0)

    def emit_thermal_alert(self, alert: ThermalAlertPacket):
        """Immediately transmits event-driven thermal alert over UART."""
        logger.warning(f"EMITTING THERMAL ALERT: Max={alert.max_temp_c}°C @ ({alert.hotspot_x}, {alert.hotspot_y})")
        self.uart.send_thermal_alert(alert)

    def emit_comint_result(self, result: ComintResultPacket, seq_num: int = 0):
        """Immediately transmits live COMINT result (DOA + AMC) to ESP32/LoRa."""
        logger.info(f"EMITTING COMINT RESULT: Freq={result.carrier_khz}kHz, ModID={result.mod_class_id}, DOA={result.doa_bearing_deg}°")
        self.uart.send_comint(result, seq_num)

    def emit_heartbeat(self):
        """Transmits instant keepalive heartbeat packet."""
        uptime_sec = int(time.time() - self._boot_time)
        hb = HeartbeatPacket(
            uptime_sec=uptime_sec,
            system_state=self.state_machine.system_state,
            payload_activity=self.state_machine.payload_activity
        )
        self.uart.send_heartbeat(hb)

    def get_latest(self) -> Optional[TelemetryPacket]:
        """Returns the most recent telemetry sample."""
        with self._lock:
            return self._circular_buffer[-1] if self._circular_buffer else None
