"""
hk_decoder.py — ground decoder for the Task 5 HK service (APID 0x120, PUS service 3).

Self-describing packets: every (3,25) report lists its parameter ids, so the
ground decodes correctly across regrouping without being told the new layout;
the parameter database only supplies names, types and engineering units.
"""
import json
import os
import struct
from typing import Any, Dict, List, Optional

HERE = os.path.dirname(os.path.abspath(__file__))
DB_PATH = os.path.join(HERE, "..", "db", "hk_param_db.json")
_FMT = {"u8": ">B", "i8": ">b", "u16": ">H", "i16": ">h", "u32": ">I", "i32": ">i"}
FLAG_NAMES = {0x01: "critical", 0x02: "replayed", 0x04: "one-shot", 0x08: "unavailable"}


def crc16(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


class HkDecoder:
    def __init__(self, db_path: str = DB_PATH):
        db = json.load(open(db_path))
        self.apid = db["apid"]
        self.params = {int(p["id"], 16): p for p in db["parameters"]}
        self.subsystems = {int(k): v for k, v in db["subsystems"].items()}

    def name(self, pid: int) -> str:
        p = self.params.get(pid)
        return p["name"] if p else f"0x{pid:04X}"

    def decode(self, pkt: bytes) -> Optional[Dict[str, Any]]:
        """Return a dict for a valid HK packet, None for anything else."""
        if len(pkt) < 19:
            return None
        apid = ((pkt[0] & 0x07) << 8) | pkt[1]
        if apid != self.apid:
            return None
        total = 6 + ((pkt[4] << 8) | pkt[5]) + 1
        crc_ok = total == len(pkt) and crc16(pkt[:-2]) == struct.unpack(">H", pkt[-2:])[0]
        seq = ((pkt[2] & 0x3F) << 8) | pkt[3]
        service, subtype = pkt[7], pkt[8]
        t = struct.unpack(">I", pkt[11:15])[0] + struct.unpack(">H", pkt[15:17])[0] / 1000.0
        ud = pkt[17:-2]
        out = {"seq": seq, "subtype": subtype, "time": t, "crc_ok": crc_ok}
        if service != 3:
            return None
        if subtype == 10:
            sid, en, rate, ver, spp, n = struct.unpack(">BBHHBB", ud[:8])
            ids = list(struct.unpack(f">{n}H", ud[8:8 + 2 * n]))
            out.update(kind="structure", sid=sid, enabled=bool(en), rate_mhz=rate, config_version=ver,
                       samples_per_packet=spp, params=[self.name(i) for i in ids])
            return out
        if subtype != 25:
            return None
        sid, ver, rate, flags, n, ns = struct.unpack(">BHHBBB", ud[:8])
        ids = list(struct.unpack(f">{n}H", ud[8:8 + 2 * n]))
        p = 8 + 2 * n
        samples: List[Dict[str, Any]] = []
        for _ in range(ns):
            age = struct.unpack(">H", ud[p:p + 2])[0]
            p += 2
            vals = {}
            for pid in ids:
                d = self.params.get(pid, {"type": "i16", "scale": 1, "name": f"0x{pid:04X}"})
                fmt = _FMT[d["type"]]
                size = struct.calcsize(fmt)
                raw = struct.unpack(fmt, ud[p:p + size])[0]
                p += size
                vals[d["name"]] = {"raw": raw, "eng": raw * d.get("scale", 1), "unit": d.get("unit", "")}
            samples.append({"t_acq": round(t - age / 1000.0, 3), "age_ms": age, "values": vals})
        out.update(kind="report", sid=sid, config_version=ver, rate_mhz=rate, flags=flags,
                   flag_names=[v for k, v in FLAG_NAMES.items() if flags & k],
                   params=[self.name(i) for i in ids], samples=samples)
        return out
