"""
clients.py — the four logical CORTEX clients, each on its own TCP connection.

LinkClient handles everything TCP: connect / maintain / reconnect / close,
framing, a reader thread, request-response with timeout, and status events.
The four subclasses add only their protocol behaviour:

  ControlClient     CONTROL_SET            -> ACK / NACK
  MonitoringClient  MONITOR_REQUEST        -> MONITOR_RESPONSE / NACK
  TcClient          TC_BD_SEGMENT | TC_TRANSFER_FRAME | TC_CLTU -> ACK / NACK
  TmClient          TM_START / TM_STOP     -> ACK ; then TM_FRAME stream

Request outcomes are always one of: OK, NACK (server rejected), TIMEOUT
(no response in time), COMM_FAILURE (not connected / socket error),
LOCAL_REJECT (failed validation before sending).
"""
import queue
import socket
import threading
import time
from typing import Any, Callable, Dict, List, Optional

from .framing import Framer, Message
from .tc_processing import validate
from .tm_processing import TmProcessor

Event = Callable[[str, str, Dict[str, Any]], None]      # (client, kind, data)


class LinkClient:
    role = "link"

    def __init__(self, framer: Framer, host: str, port: int, emit: Event,
                 timeout_s: float = 3.0, reconnect_s: float = 3.0):
        self.framer, self.host, self.port, self.emit = framer, host, port, emit
        self.timeout_s, self.reconnect_s = timeout_s, reconnect_s
        self.sock: Optional[socket.socket] = None
        self.state = "DISCONNECTED"
        self.want_connected = False
        self.responses: "queue.Queue[Message]" = queue.Queue()
        self.req_lock = threading.Lock()
        self.stats = {"tx": 0, "rx": 0, "errors": 0, "connects": 0}
        self._send_lock = threading.Lock()
        self._thread: Optional[threading.Thread] = None

    # ------------------------------------------------------------ status
    def _set(self, state: str, detail: str = ""):
        self.state = state
        self.emit(self.role, "status", {"state": state, "detail": detail, "host": self.host, "port": self.port})

    def configure(self, host: str, port: int):
        changed = (host, port) != (self.host, self.port)
        self.host, self.port = host, int(port)
        if changed and self.want_connected:
            self.disconnect()
            self.connect()

    # -------------------------------------------------------- connection
    def connect(self):
        self.want_connected = True
        if self._thread and self._thread.is_alive():
            return
        self._thread = threading.Thread(target=self._run, name=f"{self.role}-link", daemon=True)
        self._thread.start()

    def disconnect(self):
        self.want_connected = False
        s, self.sock = self.sock, None
        if s:
            try:
                s.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass
            s.close()
        self._set("DISCONNECTED", "by operator")

    def _run(self):
        while self.want_connected:
            self._set("CONNECTING")
            try:
                s = socket.create_connection((self.host, self.port), timeout=self.timeout_s)
                s.settimeout(None)
                s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
                self.sock = s
                self.stats["connects"] += 1
                self._set("CONNECTED")
                self.on_connected()
                self._read_loop(s)
            except OSError as e:
                self.stats["errors"] += 1
                if self.want_connected:
                    self._set("ERROR", str(e))
            self.sock = None
            if self.want_connected:
                self._set("DISCONNECTED", f"retrying in {self.reconnect_s:.0f}s")
                for _ in range(int(self.reconnect_s * 10)):
                    if not self.want_connected:
                        return
                    time.sleep(0.1)

    def _read_loop(self, s: socket.socket):
        buf = bytearray()
        while self.want_connected:
            chunk = s.recv(65536)
            if not chunk:
                raise OSError("connection closed by server")
            buf += chunk
            while True:
                msg, used, err = self.framer.extract(buf)
                if used:
                    del buf[:used]
                if err:
                    self.stats["errors"] += 1
                    self.emit(self.role, "error", {"detail": f"framing: {err}"})
                if msg is None:
                    if not used:
                        break
                    continue
                self.stats["rx"] += 1
                if msg.name != "TM_FRAME":           # TM frames are reported via 'tm' events + counters
                    self.emit(self.role, "rx", {"type": msg.name, "octets": len(msg.body)})
                if not self.on_message(msg):
                    self.responses.put(msg)

    # ----------------------------------------------------------- traffic
    def send(self, name: str, body: Any = b"") -> bool:
        s = self.sock
        if s is None or self.state != "CONNECTED":
            return False
        data = self.framer.encode(name, body)
        try:
            with self._send_lock:
                s.sendall(data)
        except OSError as e:
            self.stats["errors"] += 1
            self.emit(self.role, "error", {"detail": f"send: {e}"})
            return False
        self.stats["tx"] += 1
        self.emit(self.role, "tx", {"type": name, "octets": len(data)})
        return True

    def request(self, name: str, body: Any, expect: List[str]) -> Dict[str, Any]:
        with self.req_lock:                         # one outstanding request per client
            while not self.responses.empty():
                self.responses.get_nowait()         # drop stale replies
            t0 = time.time()
            if not self.send(name, body):
                return {"outcome": "COMM_FAILURE", "detail": f"{self.role} client not connected"}
            try:
                msg = self.responses.get(timeout=self.timeout_s)
            except queue.Empty:
                return {"outcome": "TIMEOUT", "detail": f"no response within {self.timeout_s:.1f}s"}
            rtt = round((time.time() - t0) * 1000, 1)
            if msg.name == "NACK":
                return {"outcome": "NACK", "detail": msg.json().get("reason", ""), "body": msg.json(), "rtt_ms": rtt}
            if msg.name not in expect:
                return {"outcome": "INVALID_RESPONSE", "detail": f"unexpected {msg.name}", "rtt_ms": rtt}
            return {"outcome": "OK", "type": msg.name, "body": msg.json(), "rtt_ms": rtt}

    # ------------------------------------------------------------- hooks
    def on_connected(self):
        pass

    def on_message(self, msg: Message) -> bool:
        """Return True if the message was consumed (not a request response)."""
        return False


class ControlClient(LinkClient):
    role = "control"

    def __init__(self, *a, control_params: Dict[str, Any], **k):
        super().__init__(*a, **k)
        self.defs = {n: d for n, d in control_params.items() if not n.startswith("_")}

    def check(self, params: Dict[str, Any]) -> List[str]:
        errs = []
        for n, v in params.items():
            d = self.defs.get(n)
            if d is None:
                errs.append(f"{n}: unknown parameter")
                continue
            try:
                if d["type"] == "enum":
                    if v not in d["values"]:
                        errs.append(f"{n}: must be one of {d['values']}")
                    continue
                x = float(v) if d["type"] == "float" else int(v)
                if not d.get("min", x) <= x <= d.get("max", x):
                    errs.append(f"{n}: {x} outside {d.get('min')}..{d.get('max')}")
            except (TypeError, ValueError):
                errs.append(f"{n}: not a {d['type']}")
        return errs

    def set_config(self, params: Dict[str, Any], skip_local_check: bool = False) -> Dict[str, Any]:
        if not params:
            return {"outcome": "LOCAL_REJECT", "detail": "no parameters given"}
        errs = [] if skip_local_check else self.check(params)
        if errs:
            return {"outcome": "LOCAL_REJECT", "detail": "; ".join(errs)}
        return self.request("CONTROL_SET", {"params": params}, ["ACK"])


class MonitoringClient(LinkClient):
    role = "monitoring"

    def query(self, names: List[str]) -> Dict[str, Any]:
        r = self.request("MONITOR_REQUEST", {"params": names}, ["MONITOR_RESPONSE"])
        if r["outcome"] == "OK" and not isinstance(r["body"].get("values"), dict):
            return {"outcome": "INVALID_RESPONSE", "detail": "response carries no 'values' table"}
        return r


class TcClient(LinkClient):
    role = "telecommand"
    MSG = {"segment": "TC_BD_SEGMENT", "frame": "TC_TRANSFER_FRAME", "cltu": "TC_CLTU"}

    def send_tc(self, level: str, data: bytes, skip_local_check: bool = False) -> Dict[str, Any]:
        if level not in self.MSG:
            return {"outcome": "LOCAL_REJECT", "detail": f"unknown level {level}"}
        ok, errs, info = validate(level, data)
        if not ok and not skip_local_check:
            return {"outcome": "LOCAL_REJECT", "detail": "; ".join(errs), "info": info}
        r = self.request(self.MSG[level], data, ["ACK"])
        r["info"] = info
        return r


class TmClient(LinkClient):
    role = "telemetry"

    def __init__(self, *a, processor: TmProcessor, **k):
        super().__init__(*a, **k)
        self.processor = processor
        self.streaming = False

    def start(self) -> Dict[str, Any]:
        r = self.request("TM_START", {}, ["ACK"])
        if r["outcome"] == "OK":
            self.streaming = True
        return r

    def stop(self) -> Dict[str, Any]:
        r = self.request("TM_STOP", {}, ["ACK"])
        if r["outcome"] == "OK":
            self.streaming = False
        return r

    def on_message(self, msg: Message) -> bool:
        if msg.name != "TM_FRAME":
            return False
        try:
            res = self.processor.process(msg.body)
        except Exception as e:                     # a bad frame must never kill the reader
            res = {"valid": False, "errors": [f"processing: {e}"]}
        res["stats"] = dict(self.processor.stats)
        self.emit(self.role, "tm", res)
        return True
