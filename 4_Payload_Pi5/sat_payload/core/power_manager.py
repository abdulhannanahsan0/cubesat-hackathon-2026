"""
power_manager.py — Software-Level Peripheral Idle, Thermal Guardrails & Inactivity Manager
Raspberry Pi 5 Satellite Payload System
Version: 3.4
"""

import os
import time
import logging
import threading
from typing import Dict, Any, Optional, Callable
from comms.protocol_codec import SystemState

logger = logging.getLogger("PowerManager")


class PowerManager:
    def __init__(self, config: Dict[str, Any]):
        power_cfg = config.get("power", {})
        self.cpu_warn_c = power_cfg.get("cpu_warn_c", 75.0)
        self.cpu_throttle_c = power_cfg.get("cpu_throttle_c", 82.0)
        self.cpu_critical_c = power_cfg.get("cpu_critical_c", 88.0)
        self.idle_timeout_sec = power_cfg.get("inactivity_idle_timeout_sec", 60.0)

        self._last_activity_time = time.time()
        self._lock = threading.Lock()
        self._running = False
        self._thread: Optional[threading.Thread] = None

        # Callbacks for thermal events
        self.on_thermal_critical: Optional[Callable[[float], None]] = None
        self.on_inactivity_idle: Optional[Callable[[], None]] = None

    def start(self):
        """Starts background power and thermal guardrail monitor."""
        self._running = True
        self._thread = threading.Thread(target=self._monitor_loop, name="PowerMonitor", daemon=True)
        self._thread.start()
        logger.info("Power and Thermal Guardrail Manager started.")

    def stop(self):
        """Stops background monitor."""
        self._running = False
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=1.0)
        logger.info("Power Manager stopped.")

    def record_activity(self):
        """Notifies manager of recent payload activity to reset idle timer."""
        with self._lock:
            self._last_activity_time = time.time()

    def get_cpu_temperature(self) -> float:
        """Reads Raspberry Pi 5 SoC temperature. Returns float degrees Celsius."""
        # 1. Standard Linux thermal zone
        try:
            thermal_path = "/sys/class/thermal/thermal_zone0/temp"
            if os.path.exists(thermal_path):
                with open(thermal_path, "r") as f:
                    temp_raw = f.read().strip()
                    return float(temp_raw) / 1000.0
        except Exception:
            pass

        # 2. Raspberry Pi vcgencmd utility
        try:
            import subprocess
            out = subprocess.check_output(["vcgencmd", "measure_temp"], stderr=subprocess.DEVNULL)
            # e.g. "temp=48.2'C\n"
            temp_str = out.decode('utf-8').strip().replace("temp=", "").replace("'C", "")
            return float(temp_str)
        except Exception:
            pass

        # 3. Development / Mock fallback
        return 42.5

    def _monitor_loop(self):
        """Periodic background evaluation of thermal limits and inactivity timeouts."""
        while self._running:
            try:
                temp_c = self.get_cpu_temperature()

                # Thermal Guardrail Evaluation
                if temp_c >= self.cpu_critical_c:
                    logger.critical(f"CPU TEMPERATURE CRITICAL: {temp_c:.1f}°C >= {self.cpu_critical_c}°C!")
                    if self.on_thermal_critical:
                        self.on_thermal_critical(temp_c)
                elif temp_c >= self.cpu_throttle_c:
                    logger.warning(f"CPU Temperature High: {temp_c:.1f}°C >= {self.cpu_throttle_c}°C (Throttling DSP)")
                elif temp_c >= self.cpu_warn_c:
                    logger.info(f"CPU Temperature Warning: {temp_c:.1f}°C >= {self.cpu_warn_c}°C")

                # Inactivity Evaluation
                with self._lock:
                    inactive_duration = time.time() - self._last_activity_time
                    if inactive_duration >= self.idle_timeout_sec:
                        if self.on_inactivity_idle:
                            self.on_inactivity_idle()
                        self._last_activity_time = time.time()  # Reset after trigger

                time.sleep(2.0)
            except Exception as e:
                logger.error(f"Error in power monitor loop: {e}")
                time.sleep(5.0)
