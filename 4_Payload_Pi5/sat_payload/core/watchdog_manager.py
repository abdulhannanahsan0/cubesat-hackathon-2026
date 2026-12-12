"""
watchdog_manager.py — Software Execution Watchdogs & Auto-Timeout Engine
Raspberry Pi 5 Satellite Payload System
Version: 3.4
"""

import time
import logging
import threading
from typing import Dict, Callable, Optional, Any

logger = logging.getLogger("WatchdogManager")


class WatchdogManager:
    def __init__(self, config: Optional[Dict[str, Any]] = None):
        cfg = config.get("watchdogs", {}) if config else {}
        self.default_timeout = cfg.get("command_default_timeout_sec", 30.0)
        self.video_slack = cfg.get("optical_video_slack_sec", 3.0)
        self.sweep_timeout = cfg.get("comint_sweep_timeout_sec", 300.0)
        self.download_timeout = cfg.get("download_session_timeout_sec", 600.0)

        self._active_watchdogs: Dict[str, Dict[str, Any]] = {}
        self._lock = threading.Lock()
        self._running = False
        self._thread: Optional[threading.Thread] = None

    def start(self):
        """Starts watchdog background check loop."""
        self._running = True
        self._thread = threading.Thread(target=self._checker_loop, name="WatchdogChecker", daemon=True)
        self._thread.start()
        logger.info("Watchdog Manager started.")

    def stop(self):
        """Stops watchdog background loop."""
        self._running = False
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=1.0)
        with self._lock:
            self._active_watchdogs.clear()
        logger.info("Watchdog Manager stopped.")

    def arm_watchdog(self, watchdog_id: str, timeout_sec: float, timeout_callback: Callable[[], None], context_info: str = ""):
        """Arms a timed watchdog with designated expiration callback."""
        expire_time = time.time() + max(timeout_sec, 0.5)
        with self._lock:
            self._active_watchdogs[watchdog_id] = {
                "expire_time": expire_time,
                "callback": timeout_callback,
                "context": context_info,
                "duration": timeout_sec
            }
        logger.debug(f"Armed Watchdog '{watchdog_id}' for {timeout_sec:.1f}s ({context_info})")

    def disarm_watchdog(self, watchdog_id: str):
        """Disarms and clears an active watchdog."""
        with self._lock:
            if watchdog_id in self._active_watchdogs:
                del self._active_watchdogs[watchdog_id]
                logger.debug(f"Disarmed Watchdog '{watchdog_id}'.")

    def pet_watchdog(self, watchdog_id: str, extend_sec: Optional[float] = None):
        """Extends/resets the expiration deadline for an active watchdog."""
        with self._lock:
            if watchdog_id in self._active_watchdogs:
                info = self._active_watchdogs[watchdog_id]
                duration = extend_sec if extend_sec is not None else info["duration"]
                info["expire_time"] = time.time() + duration
                logger.debug(f"Pet Watchdog '{watchdog_id}', reset by {duration:.1f}s.")

    def _checker_loop(self):
        """Periodically checks active watchdogs for expired timers."""
        while self._running:
            expired_callbacks = []
            now = time.time()

            with self._lock:
                to_delete = []
                for wd_id, data in self._active_watchdogs.items():
                    if now >= data["expire_time"]:
                        logger.warning(f"WATCHDOG EXPIRED: '{wd_id}' ({data['context']})!")
                        expired_callbacks.append((wd_id, data["callback"]))
                        to_delete.append(wd_id)

                for wd_id in to_delete:
                    del self._active_watchdogs[wd_id]

            # Execute callbacks outside lock
            for wd_id, cb in expired_callbacks:
                try:
                    cb()
                except Exception as e:
                    logger.error(f"Error executing watchdog callback for '{wd_id}': {e}")

            time.sleep(0.2)
