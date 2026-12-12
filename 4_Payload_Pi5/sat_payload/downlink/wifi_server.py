"""
wifi_server.py — On-Demand HTTP Bulk Data Download Server for Ground Station Passes
Raspberry Pi 5 Satellite Payload System
Version: 3.4
"""

import os
import json
import time
import socket
import logging
import threading
from http.server import HTTPServer, SimpleHTTPRequestHandler
from typing import Dict, Any, Tuple, Optional

from storage.manifest_manager import ManifestManager
from comms.protocol_codec import CommandStatus

logger = logging.getLogger("WiFiServer")


class PayloadHTTPRequestHandler(SimpleHTTPRequestHandler):
    def __init__(self, *args, **kwargs):
        # Set base directory to mission_data
        super().__init__(*args, **kwargs)

    def do_GET(self):
        # 1. API: Manifest Endpoint
        if self.path == "/api/manifest":
            self.server.parent.record_activity()
            manifest_data = self.server.parent.manifest.get_all_entries()
            payload = json.dumps(manifest_data, indent=2).encode('utf-8')
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(payload)))
            self.send_header("Access-Control-Allow-Origin", "*")
            self.end_headers()
            self.wfile.write(payload)
            return

        # 2. API: Status Endpoint
        if self.path == "/api/status":
            self.server.parent.record_activity()
            status_data = {
                "server": "Resolve Payload Downlink Server",
                "uptime_sec": time.time() - self.server.parent.start_time,
                "manifest_summary": self.server.parent.manifest.get_summary_string()
            }
            payload = json.dumps(status_data, indent=2).encode('utf-8')
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(payload)))
            self.send_header("Access-Control-Allow-Origin", "*")
            self.end_headers()
            self.wfile.write(payload)
            return

        # 3. Static File Downloads (Images, MP4, SigMF, CSV)
        self.server.parent.record_activity()
        super().do_GET()

    def log_message(self, format, *args):
        logger.debug(f"HTTP Server: {format % args}")


class WiFiDownlinkServer:
    def __init__(self, config: Dict[str, Any], manifest: ManifestManager):
        self.config = config
        self.manifest = manifest

        dl_cfg = config.get("downlink", {})
        self.port = dl_cfg.get("http_port", 8080)
        self.session_timeout = dl_cfg.get("session_timeout_sec", 600.0)
        self.base_dir = config.get("system", {}).get("base_data_dir", "mission_data")

        self._httpd: Optional[HTTPServer] = None
        self._server_thread: Optional[threading.Thread] = None
        self._is_active = False
        self._last_activity = time.time()
        self.start_time = time.time()
        self._lock = threading.Lock()

    def start_server(self, port: Optional[int] = None) -> Tuple[CommandStatus, str]:
        """Starts background HTTP file server for bulk data download."""
        with self._lock:
            if self._is_active:
                ip = self._get_local_ip()
                return CommandStatus.OK, f"WIFI_ALREADY_ACTIVE|IP={ip}:{self.port}"

            serve_port = port or self.port
            os.makedirs(self.base_dir, exist_ok=True)

            try:
                # Custom handler factory binding directory
                def handler_factory(*args, **kwargs):
                    return PayloadHTTPRequestHandler(*args, directory=self.base_dir, **kwargs)

                self._httpd = HTTPServer(("0.0.0.0", serve_port), handler_factory)
                self._httpd.parent = self  # Attach reference

                self._is_active = True
                self.start_time = time.time()
                self._last_activity = time.time()

                self._server_thread = threading.Thread(target=self._run_server, name="DownlinkHTTP", daemon=True)
                self._server_thread.start()

                ip = self._get_local_ip()
                logger.info(f"Wi-Fi Bulk Downlink Server started @ http://{ip}:{serve_port}/ (Dir: '{self.base_dir}')")
                return CommandStatus.OK, f"WIFI_READY|IP={ip}:{serve_port}|MANIFEST={self.manifest.get_summary_string()}"

            except Exception as e:
                logger.error(f"Error starting Wi-Fi server: {e}")
                return CommandStatus.DEVICE_ERROR, f"SERVER_START_ERROR:{str(e)[:40]}"

    def stop_server(self) -> Tuple[CommandStatus, str]:
        """Stops background HTTP file server and releases port."""
        with self._lock:
            if not self._is_active:
                return CommandStatus.OK, "SERVER_ALREADY_INACTIVE"

            self._is_active = False
            if self._httpd:
                try:
                    self._httpd.shutdown()
                    self._httpd.server_close()
                except Exception:
                    pass
                self._httpd = None

            logger.info("Wi-Fi Bulk Downlink Server stopped.")
            return CommandStatus.OK, "DOWNLINK_SESSION_CLOSED"

    def record_activity(self):
        """Resets session watchdog on file download."""
        with self._lock:
            self._last_activity = time.time()

    def _run_server(self):
        """Worker thread serving HTTP requests with session timeout watchdog."""
        while self._is_active:
            try:
                if self._httpd:
                    self._httpd.handle_request()

                # Session timeout check
                with self._lock:
                    if (time.time() - self._last_activity) >= self.session_timeout:
                        logger.warning("Downlink session timed out due to inactivity. Auto-closing server.")
                        break
            except Exception as e:
                logger.error(f"HTTP handler error: {e}")

        if self._is_active:
            self.stop_server()

    @staticmethod
    def _get_local_ip() -> str:
        """Resolves local wireless IP address."""
        try:
            s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            s.connect(("8.8.8.8", 80))
            ip = s.getsockname()[0]
            s.close()
            return ip
        except Exception:
            return "192.168.4.1"
