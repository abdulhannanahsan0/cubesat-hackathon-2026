#!/usr/bin/env python3
"""Command-line front end for the CLTU generator.

Examples
  python3 cltu_gen.py --list
  python3 cltu_gen.py --command PING --arg echo_id=7 --scid 171 --vcid 0 --fsn 5 --out output
  python3 cltu_gen.py --service 17 --subtype 1 --apid 0x10            # raw PUS fields
  python3 cltu_gen.py --raw-packet "18 10 C0 00 00 06 29 11 01 00 01 AB CD"
  python3 cltu_gen.py --bd unlock          |  --bd set_vr --vr 12
  python3 cltu_gen.py --request my_tc.json  # same schema as the GUI / test vectors
  python3 cltu_gen.py --decode output/TC_x_cltu.bin
"""
import argparse
import json
import sys

from cltu import decode_cltu, export_stages, generate_from_request
from cltu.pipeline import load_config


def main():
    ap = argparse.ArgumentParser(description="CCSDS TC CLTU generator")
    ap.add_argument("--config", help="spacecraft ICD JSON")
    ap.add_argument("--list", action="store_true", help="list dictionary commands")
    src = ap.add_mutually_exclusive_group()
    src.add_argument("--command")
    src.add_argument("--raw-packet")
    src.add_argument("--bd", choices=["unlock", "set_vr"])
    src.add_argument("--request", help="JSON request file")
    src.add_argument("--decode", help="verify an existing CLTU .bin/.hex file")
    src.add_argument("--service", type=lambda s: int(s, 0))
    ap.add_argument("--subtype", type=lambda s: int(s, 0), default=1)
    ap.add_argument("--app-data", default="", help="hex application data (with --service)")
    ap.add_argument("--arg", action="append", default=[], help="name=value (with --command)")
    ap.add_argument("--vr", type=int, default=0)
    ap.add_argument("--apid", type=lambda s: int(s, 0))
    ap.add_argument("--seq-count", type=int, default=0)
    ap.add_argument("--scid", type=lambda s: int(s, 0))
    ap.add_argument("--vcid", type=lambda s: int(s, 0))
    ap.add_argument("--fsn", type=int, default=0)
    ap.add_argument("--map-id", type=int)
    ap.add_argument("--type-ad", action="store_true", help="bypass=0 (sequence controlled)")
    ap.add_argument("--no-segment-header", action="store_true")
    ap.add_argument("--no-fecf", action="store_true")
    ap.add_argument("--no-pec", action="store_true")
    ap.add_argument("--no-randomize", action="store_true")
    ap.add_argument("--binary", action="store_true", help="also print binary")
    ap.add_argument("--out", help="export every stage (.bin/.hex) to this folder")
    ap.add_argument("--name", help="export basename")
    a = ap.parse_args()

    cfg = load_config(a.config) if a.config else load_config()
    if a.list:
        for c in cfg["commands"]:
            args = " ".join(f"{x['name']}:{x['type']}" for x in c.get("args", []))
            print(f"{c['name']:<20} S{c['service']:>3},{c['subtype']:<4} {args:<34} {c.get('desc', '')}")
        return 0

    if a.decode:
        raw = open(a.decode, "rb").read()
        if a.decode.endswith((".hex", ".txt")):
            raw = bytes.fromhex(raw.decode().replace(" ", "").replace("\n", ""))
        rep = decode_cltu(raw, randomized=not a.no_randomize, with_fecf=not a.no_fecf,
                          segment_header=not a.no_segment_header, with_pec=not a.no_pec)
        print(json.dumps(rep, indent=2))
        return 0 if rep["ok"] else 1

    if a.request:
        req = json.load(open(a.request))
    else:
        req = {"frame": {}, "pus": {}, "coding": {}}
        if a.command:
            req["input_mode"] = "command"
            req["command"] = a.command
            req["args"] = dict(kv.split("=", 1) for kv in a.arg)
        elif a.raw_packet:
            req["input_mode"] = "raw_packet"
            req["raw_packet_hex"] = a.raw_packet
        elif a.bd:
            req["input_mode"] = "bd_control"
            req["bd_control"] = {"type": a.bd, "vr": a.vr}
        elif a.service is not None:
            req["input_mode"] = "pus_fields"
            req["pus"].update(service=a.service, subtype=a.subtype, app_data_hex=a.app_data)
        else:
            ap.error("give --command, --service, --raw-packet, --bd, --request or --decode")
        if a.apid is not None:
            req["pus"]["apid"] = a.apid
        req["pus"]["seq_count"] = a.seq_count
        req["pus"]["with_pec"] = not a.no_pec
        f = req["frame"]
        for k in ("scid", "vcid", "map_id"):
            if getattr(a, k) is not None:
                f[k] = getattr(a, k)
        f["fsn"] = a.fsn
        f["bypass"] = not a.type_ad
        f["segment_header"] = not a.no_segment_header
        f["with_fecf"] = not a.no_fecf
        req["coding"]["randomize"] = not a.no_randomize

    try:
        res = generate_from_request(req, cfg)
    except ValueError as e:
        print(f"ERROR: {e}", file=sys.stderr)
        return 2

    for st in res["stages"]:
        print(f"\n== {st['name']}  ({st['length']} octets)")
        print("HEX:", st["hex"])
        if a.binary:
            print("BIN:", st["bin"])
        for k, v in st["notes"].items():
            if k != "sequence_used":
                print(f"   {k}: {v}")
    v = res["verification"]
    print(f"\nIndependent decode check: {'PASS' if v['ok'] else 'FAIL'}"
          f"  (codeblocks: {', '.join(v.get('codeblock_status', []))})")
    if a.out:
        files = export_stages(res, a.out, a.name)
        print(f"Exported {len(files)} files to {a.out}/  (CLTU: {[x for x in files if x.endswith('_cltu.bin')][0]})")
    return 0 if v["ok"] else 1


if __name__ == "__main__":
    sys.exit(main())
