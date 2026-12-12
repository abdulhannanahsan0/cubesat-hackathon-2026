"""Turns a user request (from the GUI, CLI or a test-vector file) into a CLTU.

Request schema (every key optional except input_mode):
{
  "input_mode": "command" | "pus_fields" | "raw_packet" | "bd_control",
  "command": "PING", "args": {"echo_id": 7},          # input_mode=command
  "pus": {"apid": 16, "seq_count": 0, "service": 17, "subtype": 1,
          "source_id": 1, "ack_flags": 9, "app_data_hex": "", "with_pec": true},
  "raw_packet_hex": "18 10 C0 00 ...",                  # input_mode=raw_packet
  "bd_control": {"type": "unlock" | "set_vr", "vr": 0}, # input_mode=bd_control
  "frame": {"scid": 171, "vcid": 0, "fsn": 0, "bypass": true,
            "control_cmd": false, "segment_header": true, "map_id": 0,
            "seq_flags": 3, "with_fecf": true},
  "coding": {"randomize": true}
}
"""
import json
import os
import time

from .cltu import build_cltu, decode_cltu
from .frame import TcFrame, bc_set_vr, bc_unlock
from .pus import PusTc, encode_args

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_CONFIG = os.path.join(HERE, "..", "config", "spacecraft.json")


def load_config(path: str = DEFAULT_CONFIG) -> dict:
    with open(path) as f:
        return json.load(f)


def _int(v, default=0):
    if v is None or v == "":
        return default
    return int(str(v), 0) if isinstance(v, str) else int(v)


def _bool(v, default):
    if v is None:
        return default
    if isinstance(v, str):
        return v.lower() in ("1", "true", "yes", "on")
    return bool(v)


def build_packet(req: dict, cfg: dict) -> bytes | None:
    mode = req.get("input_mode", "command")
    defaults = cfg.get("defaults", {})
    p = dict(req.get("pus", {}))
    if mode == "raw_packet":
        return bytes.fromhex(req.get("raw_packet_hex", "").replace(" ", "").replace("\n", ""))
    if mode == "bd_control":
        return None
    if mode == "command":
        cmds = {c["name"]: c for c in cfg["commands"]}
        name = req.get("command")
        if name not in cmds:
            raise ValueError(f"unknown command '{name}'")
        c = cmds[name]
        p["service"], p["subtype"] = c["service"], c["subtype"]
        p["app_data_hex"] = encode_args(c.get("args", []), req.get("args", {})).hex()
        p.setdefault("apid", c.get("apid", defaults.get("apid", 0x010)))
    tc = PusTc(
        apid=_int(p.get("apid"), defaults.get("apid", 0x010)),
        seq_count=_int(p.get("seq_count"), 0),
        service=_int(p.get("service"), 17),
        subtype=_int(p.get("subtype"), 1),
        source_id=_int(p.get("source_id"), defaults.get("source_id", 1)),
        ack_flags=_int(p.get("ack_flags"), defaults.get("ack_flags", 9)),
        app_data=bytes.fromhex(str(p.get("app_data_hex", "")).replace(" ", "")),
        with_pec=_bool(p.get("with_pec"), True),
    )
    return tc.encode()


def generate_from_request(req: dict, cfg: dict | None = None) -> dict:
    cfg = cfg or load_config()
    d = cfg.get("defaults", {})
    f = req.get("frame", {})
    packet = build_packet(req, cfg)
    if req.get("input_mode") == "bd_control":
        bc = req.get("bd_control", {})
        data = bc_set_vr(_int(bc.get("vr"), 0)) if bc.get("type") == "set_vr" else bc_unlock()
        bypass, ctrl, seg = True, True, False
    else:
        data = packet
        bypass = _bool(f.get("bypass"), d.get("bypass", True))
        ctrl = False
        seg = _bool(f.get("segment_header"), d.get("segment_header", True))
    frame = TcFrame(
        scid=_int(f.get("scid"), d.get("scid", 0xAB)),
        vcid=_int(f.get("vcid"), d.get("vcid", 0)),
        fsn=_int(f.get("fsn"), 0),
        bypass=bypass, control_cmd=ctrl, data=data,
        segment_header=seg,
        seq_flags=_int(f.get("seq_flags"), 3),
        map_id=_int(f.get("map_id"), d.get("map_id", 0)),
        with_fecf=_bool(f.get("with_fecf"), d.get("with_fecf", True)),
    )
    randomize = _bool(req.get("coding", {}).get("randomize"), d.get("randomize", True))
    result = build_cltu(frame, randomize=randomize, packet=packet)
    result["verification"] = decode_cltu(
        result["cltu"], randomized=randomize, with_fecf=frame.with_fecf,
        segment_header=seg, with_pec=(packet is None) or _bool(req.get("pus", {}).get("with_pec"), True))
    result["request"] = req
    return result


def export_stages(result: dict, outdir: str, basename: str | None = None) -> list[str]:
    """Write <base>_<stage>.bin / .hex / .txt (binary) for every stage + a JSON report."""
    os.makedirs(outdir, exist_ok=True)
    base = basename or time.strftime("TC_%Y%m%d_%H%M%S")
    written = []
    for st in result["stages"]:
        stem = os.path.join(outdir, f"{base}_{st['name']}")
        with open(stem + ".bin", "wb") as fh:
            fh.write(st["raw"])
        with open(stem + ".hex", "w") as fh:
            fh.write(st["hex"] + "\n")
        with open(stem + "_binary.txt", "w") as fh:
            fh.write(st["bin"] + "\n")
        written += [stem + ".bin", stem + ".hex", stem + "_binary.txt"]
    rep = os.path.join(outdir, f"{base}_report.json")
    with open(rep, "w") as fh:
        json.dump(serialisable(result), fh, indent=2)
    written.append(rep)
    return written


def serialisable(result: dict) -> dict:
    return {
        "request": result.get("request"),
        "stages": [{k: v for k, v in s.items() if k != "raw"} for s in result["stages"]],
        "verification": result.get("verification"),
    }
