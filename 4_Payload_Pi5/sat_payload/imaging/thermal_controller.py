"""
thermal_controller.py — MLX90640 Module Driver, Capture & Continuous Threshold Monitoring
Raspberry Pi 5 Satellite Payload System
Version: 3.4
"""

import os
import time
import logging
import threading
from typing import Dict, Any, Tuple, Optional, Callable

try:
    import serial
    import numpy as np
except ImportError:
    serial = None
    np = None

from storage.mission_storage import MissionStorage
from storage.manifest_manager import ManifestManager
from imaging.thermal_analytics import ThermalAnalytics
from comms.protocol_codec import CommandStatus, ThermalAlertPacket

logger = logging.getLogger("ThermalController")


class ThermalController:
    def __init__(self, config: Dict[str, Any], storage: MissionStorage, manifest: ManifestManager):
        self.config = config
        self.storage = storage
        self.manifest = manifest

        img_cfg = config.get("imaging", {})
        self.port = img_cfg.get("thermal_uart_port", "/dev/ttyAMA1")
        self.baudrate = img_cfg.get("thermal_uart_baud", 115200)
        self.demo_threshold = img_cfg.get("thermal_demo_threshold_c", 45.0)

        self.analytics = ThermalAnalytics(config)
        self._lock = threading.Lock()

        # Continuous Monitoring State
        self._monitor_running = False
        self._monitor_thread: Optional[threading.Thread] = None
        self._current_threshold = self.demo_threshold
        self.on_threshold_alert: Optional[Callable[[ThermalAlertPacket], None]] = None

    def read_raw_grid(self) -> Any:
        """Reads 32x24 temperature matrix from hardware serial port or generates synthetic scene."""
        if serial is not None:
            try:
                ser = serial.Serial(self.port, self.baudrate, timeout=0.5)
                # Protocol specific read (e.g. read 768 float32 / raw frame)
                # If module transmits ASCII lines or raw bytes:
                data = ser.read(768 * 2)
                ser.close()
                if len(data) == 768 * 2 and np is not None:
                    raw_arr = np.frombuffer(data, dtype=np.int16).astype(np.float32) / 10.0
                    return raw_arr.reshape((24, 32))
            except Exception as e:
                logger.debug(f"Hardware thermal read fallback: {e}")

        # Synthetic realistic thermal array fallback
        if np is not None:
            base_temp = 24.0 + np.random.normal(0, 0.5)
            grid = np.full((24, 32), base_temp, dtype=np.float32)
            grid += np.random.uniform(-1.0, 1.0, (24, 32)).astype(np.float32)
            # Add synthetic target hotspot
            grid[10:14, 14:18] += 22.5
            return grid

        return [[25.0] * 32 for _ in range(24)]

    def set_threshold(self, threshold_c: float):
        """Updates runtime temperature alert threshold."""
        with self._lock:
            self._current_threshold = float(threshold_c)
            logger.info(f"Thermal alert threshold updated to {self._current_threshold:.1f}°C")

    def capture_thermal(self, threshold_override: Optional[float] = None) -> Tuple[CommandStatus, str]:
        """
        Captures single thermal frame, computes analytics, renders colormap image, and saves to storage.
        """
        with self._lock:
            can_capture, reason = self.storage.can_accept_capture("still")
            if not can_capture:
                return CommandStatus.STORAGE_CRITICAL, reason

            grid = self.read_raw_grid()
            analysis = self.analytics.analyze_grid(grid, threshold_override=threshold_override or self._current_threshold)

            npy_path = self.storage.get_timestamped_filepath("thermal", ".npy", "THM_RAW")
            jpg_path = self.storage.get_timestamped_filepath("thermal", ".jpg", "THM_IMG")

            if np is not None:
                np.save(npy_path, grid)
            else:
                with open(npy_path, "wb") as f:
                    f.write(b"MOCK_THERMAL_GRID_BYTES")

            self.analytics.render_colormap_image(grid, analysis, jpg_path)

            meta = {
                "instrument": "MLX90640 Thermal Sensor",
                "grid_size": [32, 24],
                "min_temp_c": analysis["min_temp_c"],
                "max_temp_c": analysis["max_temp_c"],
                "avg_temp_c": analysis["avg_temp_c"],
                "hotspot": {"x": analysis["hotspot_x"], "y": analysis["hotspot_y"], "area_px": analysis["cluster_area_px"]},
                "threshold_c": analysis["threshold_c"],
                "threshold_breached": analysis["threshold_breached"],
                # Task 12: classified anomaly regions (class, centroid, area m², dT, score, latency)
                "anomaly": {k: v for k, v in analysis.get("anomaly", {}).items() if k != "regions"} |
                           {"regions": [{k: v for k, v in r.items() if k != "pixels"}
                                        for r in analysis.get("anomaly", {}).get("regions", [])]}
            }
            meta_path = self.storage.write_metadata_json(jpg_path, meta)

            entry_jpg = self.manifest.register_file(jpg_path, "thermal", meta_path)
            entry_npy = self.manifest.register_file(npy_path, "thermal")
            self.last_capture = (npy_path, jpg_path, meta)      # for the downlink of the raw frame

            detail_str = (
                f"MAX={analysis['max_temp_c']}C|AVG={analysis['avg_temp_c']}C|"
                f"HOT=({analysis['hotspot_x']},{analysis['hotspot_y']})|SAVED:{entry_jpg['filename']}"
            )
            return CommandStatus.OK, detail_str

    def start_monitoring(self, interval_sec: float = 5.0, stop_event: Optional[threading.Event] = None) -> Tuple[CommandStatus, str]:
        """Starts continuous background thermal monitoring loop."""
        with self._lock:
            if self._monitor_running:
                return CommandStatus.OK, "ALREADY_MONITORING"
            self._monitor_running = True
            self._monitor_thread = threading.Thread(
                target=self._monitor_loop,
                args=(interval_sec, stop_event),
                name="ThermalMonitor",
                daemon=True
            )
            self._monitor_thread.start()
            logger.info(f"Thermal continuous monitor started (Interval: {interval_sec:.1f}s, Thresh: {self._current_threshold:.1f}°C)")
            return CommandStatus.OK, f"MONITOR_STARTED|INTERVAL={interval_sec}s|THRESH={self._current_threshold}C"

    def stop_monitoring(self) -> Tuple[CommandStatus, str]:
        """Stops continuous thermal monitoring loop."""
        with self._lock:
            if not self._monitor_running:
                return CommandStatus.OK, "ALREADY_STOPPED"
            self._monitor_running = False
            logger.info("Thermal monitor stopped.")
            return CommandStatus.OK, "MONITOR_STOPPED"

    def _monitor_loop(self, interval_sec: float, stop_event: Optional[threading.Event]):
        """Background continuous thermal monitoring loop logging trends and firing threshold alerts."""
        trend_file = self.storage.get_timestamped_filepath("thermal", ".csv", "TREND")
        try:
            with open(trend_file, "w") as f:
                f.write("timestamp,utc_time,min_temp,max_temp,avg_temp,hot_x,hot_y,breached\n")
        except Exception:
            pass

        while self._monitor_running and (stop_event is None or not stop_event.is_set()):
            try:
                grid = self.read_raw_grid()
                analysis = self.analytics.analyze_grid(grid, threshold_override=self._current_threshold)
                now = time.time()
                utc_str = time.strftime("%Y-%m-%d %H:%M:%S", time.gmtime(now))

                # Append to trend CSV
                try:
                    with open(trend_file, "a") as f:
                        f.write(f"{now:.2f},{utc_str},{analysis['min_temp_c']},{analysis['max_temp_c']},{analysis['avg_temp_c']},{analysis['hotspot_x']},{analysis['hotspot_y']},{analysis['threshold_breached']}\n")
                except Exception:
                    pass

                # If threshold breached, trigger autonomous capture and fire immediate alert
                if analysis["threshold_breached"]:
                    logger.warning(f"THRESHOLD BREACH DETECTED: {analysis['max_temp_c']}°C >= {self._current_threshold}°C!")
                    self.capture_thermal()

                    if self.on_threshold_alert:
                        alert = ThermalAlertPacket(
                            max_temp_c=analysis["max_temp_c"],
                            min_temp_c=analysis["min_temp_c"],
                            avg_temp_c=analysis["avg_temp_c"],
                            hotspot_x=analysis["hotspot_x"],
                            hotspot_y=analysis["hotspot_y"],
                            cluster_area_px=analysis["cluster_area_px"],
                            threshold_c=self._current_threshold,
                            auto_saved=True
                        )
                        self.on_threshold_alert(alert)

                time.sleep(max(interval_sec, 1.0))
            except Exception as e:
                logger.error(f"Error in thermal monitor loop: {e}")
                time.sleep(2.0)
