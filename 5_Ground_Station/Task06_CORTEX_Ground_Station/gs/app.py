"""
app.py — ground station application core: owns the configuration, the four
clients, the TM processor and an event log. The GUI layer (webui.py) and the
automated tests drive this object; nothing here knows about HTTP.
"""
import json
import os
import threading
import time
from collections import deque
from typing import Any, Dict, List

from .clients import ControlClient, MonitoringClient, TcClient, TmClient
from .framing import Framer
from .mission import AlarmManager, Commander, ParameterArchive
from .tc_processing import build_from_fields, parse_hex
from .tm_processing import ConfigError, TmProcessor

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


class GroundStation:
    def __init__(self, protocol_path: str = None, tm_config_path: str = None, commands_path: str = None):
        self.protocol_path = protocol_path or os.path.join(ROOT, "config", "protocol.json")
        self.tm_config_path = tm_config_path or os.path.join(ROOT, "config", "tm_config.json")
        with open(self.protocol_path, encoding="utf-8") as f:
            self.protocol = json.load(f)
        self.framer = Framer(self.protocol)
        self.processor = TmProcessor.from_file(self.tm_config_path)
        self.listeners: List = []
        self.log = deque(maxlen=400)
        self.latest_tm: Dict[str, Any] = {}
        self._lock = threading.Lock()
        host = self.protocol["server"]["host"]
        ports = self.protocol["ports"]
        kw = dict(timeout_s=float(self.protocol.get("response_timeout_s", 3.0)),
                  reconnect_s=float(self.protocol.get("reconnect_s", 3.0)))
        self.clients = {
            "control": ControlClient(self.framer, host, ports["control"], self._emit,
                                     control_params=self.protocol.get("control_parameters", {}), **kw),
            "monitoring": MonitoringClient(self.framer, host, ports["monitoring"], self._emit, **kw),
            "telecommand": TcClient(self.framer, host, ports["telecommand"], self._emit, **kw),
            "telemetry": TmClient(self.framer, host, ports["telemetry"], self._emit, processor=self.processor, **kw),
        }
        # mission-control services
        self.archive = ParameterArchive()
        self.alarms = AlarmManager(self._emit)
        self.commander = Commander(commands_path or os.path.join(ROOT, "config", "commands.json"),
                                   self.clients["telecommand"], self._emit, self.latest_value)
        self.first_frame_t = None

    # ------------------------------------------------------------ events
    def subscribe(self, fn):
        self.listeners.append(fn)

    def _emit(self, client: str, kind: str, data: Dict[str, Any]):
        ev = {"t": time.time(), "client": client, "kind": kind, "data": data}
        if kind == "tm":
            with self._lock:
                self.latest_tm = data
            if data.get("valid"):
                self.first_frame_t = self.first_frame_t or data["time"]
                self.archive.add(data)
                self.alarms.evaluate(data)
                self.commander.on_tm(data)
        else:
            self.log.append(ev)
        for fn in list(self.listeners):
            try:
                fn(ev)
            except Exception:
                pass

    def latest_value(self, name: str):
        with self._lock:
            for p in self.latest_tm.get("params", []):
                if p["name"] == name:
                    return p.get("eng")
        return None

    def note(self, client: str, kind: str, data: Dict[str, Any]):
        """Operator actions and outcomes go to the same log as link events."""
        self._emit(client, kind, data)

    # ------------------------------------------------------- connections
    def set_endpoint(self, host: str, ports: Dict[str, int]):
        for name, c in self.clients.items():
            c.configure(host, int(ports.get(name, c.port)))
        self.note("app", "config", {"detail": f"server {host}, ports {ports}"})

    def connect(self, which: str = "all"):
        for n, c in self.clients.items():
            if which in ("all", n):
                c.connect()

    def disconnect(self, which: str = "all"):
        for n, c in self.clients.items():
            if which in ("all", n):
                c.disconnect()

    def state(self) -> Dict[str, Any]:
        return {
            "clients": {n: {"state": c.state, "host": c.host, "port": c.port, "stats": c.stats}
                        for n, c in self.clients.items()},
            "tm_streaming": self.clients["telemetry"].streaming,
            "tm_layout": self.processor.describe(),
            "tm_config": os.path.relpath(self.processor.source, ROOT) if os.path.isabs(self.processor.source)
                         else self.processor.source,
            "tm_stats": self.processor.stats,
            "control_parameters": self.clients["control"].defs,
            "views": self.processor.views, "mission": self.processor.mission,
            "alarms": self.alarms.snapshot(), "commands": self.commander.dictionary(),
            "cmd_history": self.commander.snapshot(), "latest_tm": self.latest_tm,
            "log": list(self.log)[-120:],
        }

    # ------------------------------------------------------------ actions
    def _done(self, client: str, action: str, r: Dict[str, Any]) -> Dict[str, Any]:
        self.note(client, "result", {"action": action, **{k: v for k, v in r.items() if k != "info"}})
        return r

    def control(self, params: Dict[str, Any], force: bool = False):
        return self._done("control", "set config", self.clients["control"].set_config(params, force))

    def monitor(self, names: List[str]):
        return self._done("monitoring", "request " + ",".join(names), self.clients["monitoring"].query(names))

    def tc(self, level: str, hex_text: str, force: bool = False):
        try:
            data = parse_hex(hex_text)
        except ValueError as e:
            return self._done("telecommand", f"send {level}", {"outcome": "LOCAL_REJECT", "detail": str(e)})
        return self._done("telecommand", f"send {level} ({len(data)} B)",
                          self.clients["telecommand"].send_tc(level, data, force))

    @staticmethod
    def tc_build(fields: Dict[str, Any]) -> Dict[str, str]:
        return build_from_fields(fields)

    def tm_start(self):
        return self._done("telemetry", "start TM", self.clients["telemetry"].start())

    def tm_stop(self):
        return self._done("telemetry", "stop TM", self.clients["telemetry"].stop())

    def load_tm_config(self, path: str = None, inline: Dict[str, Any] = None) -> Dict[str, Any]:
        """Swap the telemetry definition at runtime. A bad file is rejected and the old one kept."""
        try:
            if inline is not None:
                proc = TmProcessor(inline, source="(uploaded)")
            else:
                p = path if os.path.isabs(path) else os.path.join(ROOT, path)
                proc = TmProcessor.from_file(p)
        except (ConfigError, OSError, KeyError, TypeError) as e:
            r = {"outcome": "LOCAL_REJECT", "detail": f"configuration rejected: {e}"}
            return self._done("telemetry", "load config", r)
        self.processor = proc
        self.clients["telemetry"].processor = proc
        self.archive.clear()
        r = {"outcome": "OK", "detail": f"{len(proc.params)} parameters from {proc.source}"}
        self._done("telemetry", "load config", r)
        self._emit("app", "layout", {"tm_layout": proc.describe(), "views": proc.views, "mission": proc.mission})
        return r
