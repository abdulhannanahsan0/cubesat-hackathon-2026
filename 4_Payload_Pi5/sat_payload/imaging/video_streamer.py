"""
video_streamer.py — live MJPEG video + ADCS side channel over Wi-Fi (Task 3)
Raspberry Pi 5 Satellite Payload System

While the payload holds the RF channel, this serves

    GET /stream.mjpg   multipart/x-mixed-replace JPEG stream (any browser shows it)
    GET /adcs          latest ADCS snapshot from the OBC, JSON
    GET /status        stream statistics, JSON

Every frame is also written to an MP4 on the Pi's own storage, and each
frame carries a burnt-in ADCS overlay (attitude + body rates + OBC time),
so the recorded clip and the live view both hold telemetry and imagery
together. Video and ADCS are separate HTTP resources so the ground can
display telemetry even if the video decoder stalls.

Falls back to a moving synthetic test scene when no camera is attached,
so the full chain can be demonstrated on a bench.
"""
import json
import logging
import socket
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Any, Callable, Dict, Optional

try:
    import cv2
    import numpy as np
except ImportError:
    cv2 = None
    np = None

logger = logging.getLogger("VideoStreamer")
BOUNDARY = "resolveframe"


class _Shared:
    def __init__(self):
        self.cond = threading.Condition()
        self.jpeg: Optional[bytes] = None
        self.seq = 0
        self.running = False
        self.adcs: Dict[str, Any] = {}
        self.stats: Dict[str, Any] = {}


def _make_handler(shared: _Shared):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, fmt, *args):
            logger.debug("%s - %s", self.address_string(), fmt % args)

        def _json(self, obj):
            body = json.dumps(obj).encode()
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Access-Control-Allow-Origin", "*")
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

        def do_GET(self):
            if self.path.startswith("/adcs"):
                return self._json(shared.adcs)
            if self.path.startswith("/status"):
                return self._json(dict(shared.stats, running=shared.running))
            if not self.path.startswith("/stream.mjpg"):
                self.send_error(404)
                return
            self.send_response(200)
            self.send_header("Content-Type", f"multipart/x-mixed-replace; boundary={BOUNDARY}")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Access-Control-Allow-Origin", "*")
            self.end_headers()
            last = -1
            shared.stats["clients"] = shared.stats.get("clients", 0) + 1
            try:
                while shared.running:
                    with shared.cond:
                        shared.cond.wait_for(lambda: shared.seq != last or not shared.running, timeout=2.0)
                        if not shared.running:
                            break
                        jpeg, last = shared.jpeg, shared.seq
                    if jpeg is None:
                        continue
                    self.wfile.write(f"--{BOUNDARY}\r\nContent-Type: image/jpeg\r\n"
                                     f"Content-Length: {len(jpeg)}\r\n\r\n".encode())
                    self.wfile.write(jpeg)
                    self.wfile.write(b"\r\n")
                    shared.stats["bytes_sent"] = shared.stats.get("bytes_sent", 0) + len(jpeg)
            except (BrokenPipeError, ConnectionResetError):
                pass
            finally:
                shared.stats["clients"] = max(0, shared.stats.get("clients", 1) - 1)
    return Handler


class VideoStreamer:
    def __init__(self, config: Dict[str, Any]):
        img = config.get("imaging", {})
        dl = config.get("downlink", {})
        self.device_idx = img.get("optical_device_index", 0)
        self.res = tuple(img.get("stream_res", [640, 480]))
        self.fps = float(img.get("stream_fps", 12))
        self.jpeg_quality = int(img.get("stream_jpeg_quality", 70))
        self.port = int(dl.get("mjpeg_port", 8081))
        self.bind = dl.get("bind_address", "0.0.0.0")
        self._shared = _Shared()
        self._httpd: Optional[ThreadingHTTPServer] = None

    def update_adcs(self, adcs: Dict[str, Any]):
        self._shared.adcs = adcs

    # ----------------------------------------------------------- overlay
    def _overlay(self, frame, t0: float, n: int):
        a = self._shared.adcs
        lines = [f"RESOLVE-SAT LIVE  t+{time.time() - t0:5.1f}s  frame {n}"]
        if a:
            r, p, y = a.get("rpy_deg", [0, 0, 0])
            gx, gy, gz = a.get("gyro_dps", [0, 0, 0])
            lines.append(f"ROLL {r:7.2f}  PITCH {p:7.2f}  YAW {y:7.2f} deg")
            lines.append(f"RATE {gx:6.2f} {gy:6.2f} {gz:6.2f} dps")
            lines.append(f"OBC t {a.get('adcs_t', 0):.3f}  {'ATT OK' if a.get('att_valid') else 'ATT INVALID'}")
        else:
            lines.append("ADCS: waiting for OBC stream")
        h = 22 * len(lines) + 10
        cv2.rectangle(frame, (0, 0), (frame.shape[1], h), (0, 0, 0), -1)
        for i, txt in enumerate(lines):
            cv2.putText(frame, txt, (8, 22 + 22 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 160), 1, cv2.LINE_AA)

    def _synthetic(self, t: float):
        w, h = self.res
        f = np.zeros((h, w, 3), dtype=np.uint8)
        f[:] = (40, 30, 20)
        cx = int(w / 2 + (w / 3) * np.cos(t * 0.8))
        cy = int(h / 2 + (h / 4) * np.sin(t * 1.3))
        cv2.circle(f, (cx, cy), 40, (40, 160, 255), -1)
        cv2.putText(f, "NO CAMERA - SYNTHETIC TEST SCENE", (20, h - 20),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, (200, 200, 200), 1, cv2.LINE_AA)
        return f

    # ---------------------------------------------------------------- run
    def run(self, duration_s: float, record_path: Optional[str], stop_event: threading.Event,
            deadline: Optional[float] = None,
            on_started: Optional[Callable[[str], None]] = None) -> Dict[str, Any]:
        """Serve the live stream for duration_s (blocking). Returns statistics."""
        if cv2 is None:
            return {"ok": False, "error": "opencv not installed"}
        sh = self._shared
        sh.running = True
        sh.stats = {"frames": 0, "bytes_sent": 0, "clients": 0}
        self._httpd = ThreadingHTTPServer((self.bind, self.port), _make_handler(sh))
        self._httpd.daemon_threads = True
        threading.Thread(target=self._httpd.serve_forever, name="MJPEG", daemon=True).start()
        url = f"http://{_local_ip()}:{self.port}/stream.mjpg"
        logger.info(f"Live stream up: {url} for {duration_s:.0f}s")
        if on_started:
            on_started(url)

        cap = cv2.VideoCapture(self.device_idx)
        live_cam = cap.isOpened()
        if live_cam:
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.res[0])
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.res[1])
        writer = None
        if record_path:
            # H.264 plays in any browser; pip OpenCV usually lacks it, the Pi's
            # apt OpenCV (FFmpeg) usually has it. MPEG-4 Part 2 is the fallback.
            for fourcc in ("avc1", "mp4v"):
                writer = cv2.VideoWriter(record_path, cv2.VideoWriter_fourcc(*fourcc), self.fps, self.res)
                if writer.isOpened():
                    sh.stats["codec"] = fourcc
                    break
                writer.release()
                writer = None

        t0 = time.time()
        n = 0
        period = 1.0 / self.fps
        try:
            while time.time() - t0 < duration_s and not stop_event.is_set():
                if deadline and time.time() > deadline - 1.0:
                    logger.warning("Grant about to expire — ending stream early")
                    break
                tf = time.time()
                frame = None
                if live_cam:
                    ok, frame = cap.read()
                    if not ok:
                        # One V4L2 timeout costs ~10 s; switch to the synthetic
                        # scene for the rest of the stream instead of stalling.
                        logger.warning("Camera stopped delivering frames — synthetic scene from now on")
                        live_cam = False
                        frame = None
                if frame is None:
                    frame = self._synthetic(tf - t0)
                if (frame.shape[1], frame.shape[0]) != self.res:
                    frame = cv2.resize(frame, self.res)
                self._overlay(frame, t0, n)
                if writer is not None:
                    writer.write(frame)
                ok, buf = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, self.jpeg_quality])
                if ok:
                    with sh.cond:
                        sh.jpeg = buf.tobytes()
                        sh.seq += 1
                        sh.cond.notify_all()
                n += 1
                sh.stats["frames"] = n
                time.sleep(max(0.0, period - (time.time() - tf)))
        finally:
            elapsed = time.time() - t0
            sh.running = False
            with sh.cond:
                sh.cond.notify_all()
            if live_cam:
                cap.release()
            if writer is not None:
                writer.release()
            self._httpd.shutdown()
            self._httpd.server_close()
        stats = dict(sh.stats, ok=True, seconds=round(elapsed, 2),
                     fps=round(n / elapsed, 2) if elapsed > 0 else 0,
                     camera="live" if live_cam else "synthetic", url=url)
        logger.info(f"Live stream done: {stats}")
        return stats


def _local_ip() -> str:
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(("10.255.255.255", 1))
        ip = s.getsockname()[0]
        s.close()
        return ip
    except OSError:
        return "127.0.0.1"
