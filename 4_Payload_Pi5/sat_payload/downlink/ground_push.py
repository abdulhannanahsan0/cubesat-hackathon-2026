"""
ground_push.py — push a stored payload product to the ground station over Wi-Fi
Raspberry Pi 5 Satellite Payload System

POST <ground_url>/api/payload/image
  X-Filename : product name
  X-Meta     : URL-encoded JSON (capture metadata incl. ADCS snapshot)
  body       : raw file bytes (streamed, not loaded whole — videos are MB)

Standard library only, so it works on a bare Pi image.
"""
import json
import logging
import os
import time
import urllib.parse
import urllib.request
from typing import Any, Dict, Optional, Tuple

logger = logging.getLogger("GroundPush")


class _CountingReader:
    """File wrapper so urllib streams the body and we can count bytes sent."""

    def __init__(self, path: str, deadline: Optional[float]):
        self._f = open(path, "rb")
        self.sent = 0
        self.deadline = deadline

    def read(self, n: int = 65536) -> bytes:
        if self.deadline and time.time() > self.deadline:
            raise TimeoutError("channel grant expired mid-transfer")
        b = self._f.read(min(n, 65536))
        self.sent += len(b)
        return b

    def close(self):
        self._f.close()


def push_file(ground_url: str, path: str, meta: Dict[str, Any],
              deadline: Optional[float] = None, timeout: float = 30.0) -> Tuple[bool, int, str]:
    """Returns (ok, bytes_sent, message)."""
    if not ground_url:
        return False, 0, "no ground_url configured"
    size = os.path.getsize(path)
    name = os.path.basename(path)
    url = ground_url.rstrip("/") + "/api/payload/image"
    body = _CountingReader(path, deadline)
    req = urllib.request.Request(url, data=body, method="POST", headers={
        "Content-Type": "application/octet-stream",
        "Content-Length": str(size),
        "X-Filename": name,
        "X-Meta": urllib.parse.quote(json.dumps(meta, separators=(",", ":"))),
    })
    t0 = time.time()
    try:
        with urllib.request.urlopen(req, timeout=timeout) as r:
            reply = r.read(512).decode("utf-8", "replace")
        dt = time.time() - t0
        rate = size / dt / 1024 if dt > 0 else 0
        logger.info(f"Pushed {name} ({size} B) to ground in {dt:.2f}s ({rate:.0f} KiB/s)")
        return True, body.sent, f"PUSHED:{name}|{size}B|{dt:.1f}s"
    except Exception as e:
        logger.error(f"Push of {name} failed after {body.sent} B: {e}")
        return False, body.sent, f"PUSH_FAILED:{str(e)[:40]}"
    finally:
        body.close()
