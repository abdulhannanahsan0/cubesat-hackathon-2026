"""
tm_processing.py — TM frame validation, parameter extraction and engineering
conversion, configured at runtime from a JSON file (no hard-coded parameters).

Per parameter: position, length, dataType (UInt8/Int8/UInt16/Int16/UInt32/
Int32/Float32/Float64), endianness, optional bitOffset/bitLength, equation in
RAW, unit and display hints (format, min/max limits, enum labels, group).
"""
import json
import struct
import time
from typing import Any, Dict, List, Optional

from .equation import Equation, EquationError

_TYPES = {"UInt8": ("B", 1), "Int8": ("b", 1), "UInt16": ("H", 2), "Int16": ("h", 2),
          "UInt32": ("I", 4), "Int32": ("i", 4), "Float32": ("f", 4), "Float64": ("d", 8)}


def crc16_ccitt(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


class ConfigError(ValueError):
    pass


class Parameter:
    def __init__(self, d: Dict[str, Any], frame_len: Optional[int]):
        self.d = d
        self.name = d["name"]
        self.id = d.get("id")
        self.pos = int(d["position"])
        self.dtype = d["dataType"]
        if self.dtype not in _TYPES:
            raise ConfigError(f"{self.name}: unknown dataType '{self.dtype}'")
        code, size = _TYPES[self.dtype]
        self.len = int(d.get("length", size))
        if self.len != size:
            raise ConfigError(f"{self.name}: length {self.len} does not match {self.dtype} ({size})")
        self.endian = d.get("endianness", "big")
        if self.endian not in ("big", "little"):
            raise ConfigError(f"{self.name}: endianness must be big or little")
        self.fmt = (">" if self.endian == "big" else "<") + code
        self.bit_off = d.get("bitOffset")
        self.bit_len = d.get("bitLength")
        if frame_len is not None and self.pos + self.len > frame_len:
            raise ConfigError(f"{self.name}: bytes {self.pos}..{self.pos + self.len - 1} outside the {frame_len}-byte frame")
        try:
            self.eq = Equation(str(d.get("equation", "RAW")))
        except EquationError as e:
            raise ConfigError(f"{self.name}: {e}") from None
        self.unit = d.get("unit", "")
        self.display = d.get("display", {})

    def limit_status(self, eng) -> str:
        """Two-level limits (Yamcs-style WARN / CRIT); legacy min/max count as WARN."""
        lim = dict(self.display.get("limits", {}))
        if "warn" not in lim and ("min" in self.display or "max" in self.display):
            lim["warn"] = [self.display.get("min"), self.display.get("max")]
        for sev in ("crit", "warn"):
            lo, hi = (lim.get(sev) or [None, None])
            if (lo is not None and eng < lo) or (hi is not None and eng > hi):
                return sev.upper()
        return "OK"

    def extract(self, frame: bytes) -> Dict[str, Any]:
        out = {"name": self.name, "id": self.id, "unit": self.unit}
        if self.pos + self.len > len(frame):
            out.update(status="INVALID", error="outside received frame")
            return out
        raw = struct.unpack(self.fmt, frame[self.pos:self.pos + self.len])[0]
        if self.bit_off is not None:
            raw = (int(raw) >> int(self.bit_off)) & ((1 << int(self.bit_len or 1)) - 1)
        out["raw"] = raw
        try:
            eng = self.eq(raw)
        except (ArithmeticError, ValueError) as e:
            out.update(status="INVALID", error=f"conversion: {e}")
            return out
        out["eng"] = eng
        dsp = self.display
        if "enum" in dsp:
            key = str(int(eng))
            out["text"] = dsp["enum"].get(key, f"UNKNOWN({int(eng)})")
            out["status"] = dsp.get("alarm", {}).get(key, "OK") if key in dsp["enum"] else "WARN"
        else:
            try:
                out["text"] = dsp.get("format", "{:.4g}").format(eng)
            except (ValueError, TypeError):
                out["text"] = str(eng)
            out["status"] = self.limit_status(eng)
        return out


class TmProcessor:
    def __init__(self, cfg: Dict[str, Any], source: str = "(inline)"):
        self.source = source
        self.cfg = cfg
        f = cfg.get("frame", {})
        self.frame_len = f.get("length")
        self.sync = f.get("sync")
        self.crc = f.get("crc")
        self.counter = f.get("counter")
        params = cfg.get("parameters", [])
        n_decl = cfg.get("numberOfParameters")
        if n_decl is not None and int(n_decl) != len(params):
            raise ConfigError(f"numberOfParameters={n_decl} but {len(params)} parameters defined")
        names = [p.get("name") for p in params]
        if len(set(names)) != len(names):
            raise ConfigError("duplicate parameter names")
        self.params: List[Parameter] = [Parameter(p, self.frame_len) for p in params]
        self.views = cfg.get("views", {})
        self.mission = cfg.get("mission", {})
        known = {p.name for p in self.params}
        for role, names in self._view_refs():
            if names - known:
                raise ConfigError(f"views.{role} refers to unknown parameter(s): {', '.join(sorted(names - known))}")
        self.counter_param = Parameter({"name": "_counter", "equation": "RAW", **self.counter}, self.frame_len) \
            if self.counter else None
        self.stats = {"frames": 0, "valid": 0, "invalid": 0, "gaps": 0, "last_error": ""}
        self._last_count: Optional[int] = None

    def _view_refs(self):
        v = self.views
        for role in ("attitude", "orbit"):
            refs = set()
            for x in v.get(role, {}).values():
                refs |= set(x) if isinstance(x, list) else {x}
            yield role, refs
        yield "gauges", set(v.get("gauges", []))
        yield "plots", {n for pl in v.get("plots", []) for n in pl.get("params", [])}
        yield "mode", {v["mode"]} if v.get("mode") else set()

    @classmethod
    def from_file(cls, path: str) -> "TmProcessor":
        with open(path, encoding="utf-8") as fh:
            try:
                cfg = json.load(fh)
            except ValueError as e:
                raise ConfigError(f"{path}: invalid JSON ({e})") from None
        return cls(cfg, source=path)

    def describe(self) -> List[Dict[str, Any]]:
        """What the adaptive GUI needs to build one display element per parameter."""
        return [{"id": p.id, "name": p.name, "unit": p.unit, "group": p.display.get("group", ""),
                 "position": p.pos, "length": p.len, "dataType": p.dtype, "endianness": p.endian,
                 "equation": p.eq.text, "enum": p.display.get("enum"), "format": p.display.get("format"),
                 "limits": p.display.get("limits") or ({"warn": [p.display.get("min"), p.display.get("max")]}
                                                       if ("min" in p.display or "max" in p.display) else None)}
                for p in self.params]

    def process(self, frame: bytes) -> Dict[str, Any]:
        self.stats["frames"] += 1
        errors = []
        if self.frame_len is not None and len(frame) != self.frame_len:
            errors.append(f"length {len(frame)} != {self.frame_len}")
        if self.sync:
            want = bytes.fromhex(self.sync["value"])
            p = int(self.sync.get("position", 0))
            if frame[p:p + len(want)] != want:
                errors.append("sync marker mismatch")
        if self.crc and not errors:
            p = int(self.crc["position"])
            a, b = int(self.crc.get("from", 0)), int(self.crc.get("to", p))
            if p + 2 > len(frame) or crc16_ccitt(frame[a:b]) != struct.unpack(">H", frame[p:p + 2])[0]:
                errors.append("CRC error")
        result = {"time": time.time(), "valid": not errors, "errors": errors, "length": len(frame),
                  "hex": frame.hex().upper()}
        if errors:
            self.stats["invalid"] += 1
            self.stats["last_error"] = "; ".join(errors)
            return result            # never display values from a frame that failed validation
        self.stats["valid"] += 1
        if self.counter_param:
            c = int(self.counter_param.extract(frame).get("raw", 0))
            if self._last_count is not None:
                mod = 1 << (8 * self.counter_param.len)
                missed = (c - self._last_count - 1) % mod
                if missed:
                    self.stats["gaps"] += 1
                    result["missed_frames"] = missed
            self._last_count = c
            result["counter"] = c
        result["params"] = [p.extract(frame) for p in self.params]
        return result
