"""
channel_negotiator.py — RF channel hand-over with the OBC (Task 3 payload chain)
Raspberry Pi 5 Satellite Payload System

The OBC owns the space-ground channel (ESP-NOW TM/TC). Before the payload
puts bulk data (an image, a video stream) on Wi-Fi it must ask for the
channel, and it must hand it back afterwards:

    Pi  --CHANNEL_REQ(kind, bytes, est_s)-->  OBC
    Pi  <--CHANNEL_GRANT(granted, policy, max_s)--  OBC   (EXCLUSIVE: TM paused)
        ... Wi-Fi transfer, ADCS_UPDATE frames arrive at 5 Hz ...
    Pi  --CHANNEL_RELEASE(result, bytes_sent)-->  OBC   (TM resumes)

The negotiator also keeps the latest ADCS snapshot streamed by the OBC, so
the video overlay and the ground's /adcs endpoint always show live attitude.
"""
import logging
import threading
import time
from typing import Any, Callable, Dict, List, Optional

logger = logging.getLogger("ChannelNegotiator")

KIND_FILE = 1
KIND_VIDEO = 2
POLICY_NAMES = {0: "EXCLUSIVE", 1: "SHARED"}


class ChannelGrant:
    def __init__(self, granted: bool, policy: int, max_s: int, bench: bool = False):
        self.granted = granted
        self.policy = policy
        self.max_s = max_s
        self.bench = bench
        self.t_granted = time.time()

    @property
    def deadline(self) -> float:
        return self.t_granted + self.max_s

    def __repr__(self):
        return (f"ChannelGrant(granted={self.granted}, policy={POLICY_NAMES.get(self.policy, self.policy)}, "
                f"max_s={self.max_s}{', BENCH' if self.bench else ''})")


class ChannelNegotiator:
    def __init__(self, config: Dict[str, Any], uart):
        dl = config.get("downlink", {})
        self.grant_timeout_s = float(dl.get("grant_timeout_sec", 6.0))
        # Bench mode: with no OBC attached nobody can grant. Never true in the
        # flight configuration — the payload must not take the channel unasked.
        self.require_grant = bool(dl.get("require_grant", True))
        self.uart = uart
        self._grant_evt = threading.Event()
        self._grant: Optional[ChannelGrant] = None
        self._held: Optional[ChannelGrant] = None
        self._lock = threading.Lock()
        self._adcs: Dict[str, Any] = {}
        self._adcs_listeners: List[Callable[[Dict[str, Any]], None]] = []
        self.history: List[Dict[str, Any]] = []      # for the mission log / tests
        uart.on_channel_grant = self._on_grant
        uart.on_adcs_update = self._on_adcs

    # ---------------------------------------------------------------- ADCS
    def _on_adcs(self, adcs: Dict[str, Any]):
        with self._lock:
            self._adcs = adcs
            listeners = list(self._adcs_listeners)
        for cb in listeners:
            try:
                cb(adcs)
            except Exception as e:  # a bad listener must not kill the UART thread
                logger.debug(f"ADCS listener error: {e}")

    def latest_adcs(self) -> Dict[str, Any]:
        with self._lock:
            return dict(self._adcs)

    def seed_adcs(self, adcs: Dict[str, Any]):
        """Capture-time snapshot passed in the OBC command; used until live updates arrive."""
        with self._lock:
            if not self._adcs:
                self._adcs = dict(adcs)

    def add_adcs_listener(self, cb: Callable[[Dict[str, Any]], None]):
        with self._lock:
            self._adcs_listeners.append(cb)

    # ---------------------------------------------------------- hand-over
    def _on_grant(self, granted: bool, policy: int, max_s: int):
        self._grant = ChannelGrant(granted, policy, max_s)
        self._grant_evt.set()

    def request(self, kind: int, nbytes: int, est_s: int) -> ChannelGrant:
        """Blocks until the OBC answers or the timeout expires."""
        if self._held is not None:
            return self._held
        self._grant_evt.clear()
        self._grant = None
        t0 = time.time()
        self.uart.send_channel_request(kind, nbytes, est_s)
        logger.info(f"CHANNEL_REQ sent: kind={kind} bytes={nbytes} est={est_s}s")
        got = self._grant_evt.wait(self.grant_timeout_s)
        if got and self._grant is not None:
            g = self._grant
        elif not self.require_grant:
            logger.warning("No OBC grant (bench mode, require_grant=false) — proceeding")
            g = ChannelGrant(True, 0, est_s + 20, bench=True)
        else:
            logger.error("No OBC grant within %.1fs — product kept onboard", self.grant_timeout_s)
            g = ChannelGrant(False, 0, 0)
        self.history.append({"event": "request", "kind": kind, "granted": g.granted,
                             "policy": g.policy, "latency_s": round(time.time() - t0, 3)})
        if g.granted:
            self._held = g
            with self._lock:
                self._adcs = {}          # wait for the OBC's live stream
        logger.info(f"Channel answer: {g}")
        return g

    def release(self, result: int, nbytes: int):
        if self._held is None:
            return
        held_s = time.time() - self._held.t_granted
        self.uart.send_channel_release(result, nbytes)
        self.history.append({"event": "release", "result": result, "bytes": nbytes,
                             "held_s": round(held_s, 2)})
        logger.info(f"CHANNEL_RELEASE sent: result={result} bytes={nbytes} held={held_s:.1f}s")
        self._held = None

    @property
    def holding(self) -> Optional[ChannelGrant]:
        return self._held
