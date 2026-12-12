"""
mission.py — mission-control services on top of the four CORTEX clients.

  ParameterArchive  recent engineering values per parameter (plots, export)
  AlarmManager      Yamcs-style limit alarms: WARN / CRIT, latched until an
                    operator acknowledges, then cleared once back in limits
  Commander         telecommand database -> PUS packet -> BD segment -> TC frame
                    -> CLTU, sent through the TC client; a command history with
                    stages QUEUED -> SENT -> ACK|NACK -> EXECUTED|FAILED|TIMEOUT,
                    where EXECUTED is verified from telemetry (not just the ACK)
"""
import itertools
import json
import threading
import time
from collections import deque
from typing import Any, Callable, Dict, List, Optional

from .tc_processing import build_cltu, build_frame, build_pus_tc, build_segment, hexs

SEV_RANK = {"OK": 0, "WARN": 1, "CRIT": 2}


class ParameterArchive:
    def __init__(self, depth: int = 3600):
        self.depth = depth
        self.data: Dict[str, deque] = {}
        self.lock = threading.Lock()

    def add(self, tm: Dict[str, Any]):
        if not tm.get("valid"):
            return
        t = tm["time"]
        with self.lock:
            for p in tm.get("params", []):
                if "eng" in p and isinstance(p["eng"], (int, float)):
                    self.data.setdefault(p["name"], deque(maxlen=self.depth)).append((round(t, 3), p["eng"]))

    def history(self, names: List[str], since: float = 0) -> Dict[str, List]:
        with self.lock:
            return {n: [v for v in self.data.get(n, ()) if v[0] >= since] for n in names}

    def clear(self):
        with self.lock:
            self.data.clear()


class AlarmManager:
    def __init__(self, emit: Callable):
        self.emit = emit
        self.alarms: Dict[str, Dict[str, Any]] = {}
        self.lock = threading.Lock()

    def evaluate(self, tm: Dict[str, Any]):
        if not tm.get("valid"):
            return
        now = tm["time"]
        changed = []
        with self.lock:
            for p in tm.get("params", []):
                sev = p.get("status", "OK")
                a = self.alarms.get(p["name"])
                if sev in ("WARN", "CRIT"):
                    if a is None or (not a["active"] and a["acked"]):
                        a = self.alarms[p["name"]] = {"param": p["name"], "severity": sev, "worst": sev, "first": now,
                                                      "count": 0, "acked": False, "active": True}
                        changed.append(a)
                    elif SEV_RANK[sev] > SEV_RANK[a["worst"]]:
                        a["worst"] = sev; a["acked"] = False; changed.append(a)
                    if not a["active"]:
                        a["active"] = True; changed.append(a)
                    a.update(severity=sev, value=p.get("text"), unit=p.get("unit", ""), last=now)
                    a["count"] += 1
                elif a is not None and a["active"]:
                    a["active"] = False                    # back in limits; stays until acknowledged
                    a["severity"], a["value"], a["last"] = "OK", p.get("text"), now
                    if a["acked"]:
                        del self.alarms[p["name"]]
                    changed.append(a)
        for a in changed:
            self.emit("alarms", "alarm", dict(a))

    def ack(self, name: Optional[str] = None, who: str = "operator") -> int:
        n = 0
        with self.lock:
            for k in list(self.alarms):
                if name in (None, k):
                    a = self.alarms[k]
                    a["acked"], a["acked_by"], a["acked_at"] = True, who, time.time()
                    n += 1
                    if not a["active"]:
                        del self.alarms[k]
        self.emit("alarms", "alarm", {"acked": name or "ALL", "count": n})
        return n

    def snapshot(self) -> List[Dict[str, Any]]:
        with self.lock:
            return sorted((dict(a) for a in self.alarms.values()),
                          key=lambda a: (-SEV_RANK[a["worst"]], a["acked"], -a["first"]))


class Commander:
    def __init__(self, db_path: str, tc_client, emit: Callable, latest: Callable[[str], Any]):
        db = json.load(open(db_path))
        self.defaults = db.get("defaults", {})
        self.db = {c["name"]: c for c in db["commands"]}
        self.tc, self.emit, self.latest = tc_client, emit, latest
        self.history: List[Dict[str, Any]] = []
        self.lock = threading.Lock()
        self._ids = itertools.count(1)
        self.pus_seq = 0
        self.fsn = 0

    def dictionary(self) -> List[Dict[str, Any]]:
        return list(self.db.values())

    # ------------------------------------------------------------ build
    def _args(self, cmd, values):
        out = bytearray()
        shown, numeric = {}, {}
        for a in cmd.get("args", []):
            v = values.get(a["name"], a.get("default"))
            if v == "now":
                v = int(time.time())
            if v is None or v == "":
                raise ValueError(f"argument '{a['name']}' missing")
            v = int(str(v), 0)
            if "enum" in a and str(v) not in a["enum"]:
                raise ValueError(f"{a['name']}={v} not one of {list(a['enum'])}")
            if not a.get("min", v) <= v <= a.get("max", v):
                raise ValueError(f"{a['name']}={v} outside {a.get('min')}..{a.get('max')}")
            size = {"u8": 1, "u16": 2, "u32": 4}[a["type"]]
            out += v.to_bytes(size, "big")
            shown[a["name"]] = a["enum"][str(v)] if "enum" in a else v
            numeric[a["name"]] = v
        return bytes(out), shown, numeric

    def build(self, name: str, values: Dict[str, Any]) -> Dict[str, Any]:
        cmd = self.db.get(name)
        if cmd is None:
            raise ValueError(f"unknown command {name}")
        app, shown, numeric = self._args(cmd, values)
        d = self.defaults
        pkt = build_pus_tc(d["apid"], self.pus_seq, cmd["service"], cmd["subtype"], app, d.get("source_id", 1))
        seg = build_segment(pkt, d.get("map_id", 0))
        frame = build_frame(seg, d["scid"], d.get("vcid", 0), self.fsn)
        cltu = build_cltu(frame, d.get("randomise", True))
        return {"cmd": cmd, "args": shown, "numeric": numeric, "packet": pkt, "segment": seg, "frame": frame, "cltu": cltu}

    # ------------------------------------------------------------- send
    def send(self, name: str, values: Dict[str, Any], level: str = None, confirm: bool = False) -> Dict[str, Any]:
        level = level or self.defaults.get("level", "cltu")
        try:
            b = self.build(name, values)
        except ValueError as e:
            return {"outcome": "LOCAL_REJECT", "detail": str(e)}
        if b["cmd"].get("critical") and not confirm:
            return {"outcome": "LOCAL_REJECT", "detail": f"{name} is CRITICAL — arm and confirm before execution"}
        entry = {"id": next(self._ids), "name": name, "args": b["args"], "level": level,
                 "service": b["cmd"]["service"], "subtype": b["cmd"]["subtype"],
                 "seq": self.pus_seq, "fsn": self.fsn, "hex": hexs(b[level]), "octets": len(b[level]),
                 "status": "QUEUED", "stages": [["QUEUED", time.time(), ""]], "critical": bool(b["cmd"].get("critical")),
                 "_raw": b["numeric"]}
        v = b["cmd"].get("verify")
        if v:
            base = self.latest(v["param"])
            entry["verify"] = {**v, "baseline": base, "expect": self._expect_text(v, b["args"])}
        with self.lock:
            self.history.insert(0, entry)
            del self.history[200:]
        self._stage(entry, "SENT", f"{level} {len(b[level])} B, PUS seq {self.pus_seq}, FSN {self.fsn}")
        self.pus_seq = (self.pus_seq + 1) & 0x3FFF
        self.fsn = (self.fsn + 1) & 0xFF
        r = self.tc.send_tc(level, b[level])
        if r["outcome"] == "OK":
            self._stage(entry, "ACK", f"server accepted ({r.get('rtt_ms')} ms)")
            if v:
                entry["verify"]["deadline"] = time.time() + v.get("timeout_s", 10)
                self._stage(entry, "VERIFYING", entry["verify"]["expect"])
            else:
                self._stage(entry, "EXECUTED", "no telemetry verifier defined")
        else:
            self._stage(entry, "NACK" if r["outcome"] == "NACK" else "FAILED", f"{r['outcome']}: {r.get('detail', '')}")
        return {**r, "entry": self._public(entry)}

    @staticmethod
    def _expect_text(v, values):
        if "equals_arg" in v:
            return f"{v['param']} = {values.get(v['equals_arg'])}"
        if "increment" in v:
            return f"{v['param']} +{v['increment']}"
        if "abs_below" in v:
            return f"|{v['param']}| < {v['abs_below']}"
        if "below" in v:
            return f"{v['param']} < {v['below']}"
        return ""

    def on_tm(self, tm: Dict[str, Any]):
        if not tm.get("valid"):
            return
        vals = {p["name"]: p.get("eng") for p in tm.get("params", [])}
        now = time.time()
        with self.lock:
            pending = [e for e in self.history if e["status"] == "VERIFYING"]
        for e in pending:
            v = e["verify"]
            x = vals.get(v["param"])
            ok = False
            if x is not None:
                if "equals_arg" in v:
                    ok = int(round(x)) == e["_raw"][v["equals_arg"]]
                elif "increment" in v and v.get("baseline") is not None:
                    ok = x >= v["baseline"] + v["increment"]
                elif "abs_below" in v:
                    ok = abs(x) < v["abs_below"]
                elif "below" in v:
                    ok = x < v["below"]
            if ok:
                self._stage(e, "EXECUTED", f"verified in telemetry: {v['param']} = {x:g}")
            elif now > v.get("deadline", now + 1):
                self._stage(e, "TIMEOUT", f"{v['expect']} not seen in {v.get('timeout_s', 10)} s")

    def _stage(self, e, stage, detail):
        e["status"] = stage
        e["stages"].append([stage, time.time(), detail])
        self.emit("telecommand", "cmd", self._public(e))

    @staticmethod
    def _public(e):
        return {k: v for k, v in e.items() if not k.startswith("_")}

    def snapshot(self):
        with self.lock:
            return [self._public(e) for e in self.history[:60]]

