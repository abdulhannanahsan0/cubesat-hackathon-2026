"""CLTU assembly and the full transparent generation / verification chain.

Sending end (CCSDS 231.0-B-4 §2.2, Figure 2-1):

  PUS TC packet -> TC Transfer Frame (+FECF) -> randomize -> BCH codeblocks
                -> CLTU = start sequence | codeblocks | tail sequence

Start sequence: EB 90 (16 bits, §5.2.2)
Tail sequence:  C5 C5 C5 C5 C5 C5 C5 79 (one codeblock, §5.2.3)
"""
from . import bch, randomizer
from .frame import TcFrame, parse_frame
from .pus import parse_pus_tc

START_SEQUENCE = bytes.fromhex("EB90")
TAIL_SEQUENCE = bytes.fromhex("C5C5C5C5C5C5C579")


def to_bin(b: bytes) -> str:
    return " ".join(f"{x:08b}" for x in b)


def to_hex(b: bytes) -> str:
    return " ".join(f"{x:02X}" for x in b)


def _stage(name: str, data: bytes, notes: dict | None = None) -> dict:
    return dict(name=name, length=len(data), hex=to_hex(data), bin=to_bin(data),
                raw=data, notes=notes or {})


def build_cltu(frame: TcFrame, randomize: bool = True, packet: bytes | None = None) -> dict:
    """Run the whole chain and return every intermediate product."""
    stages = []
    if packet is not None:
        stages.append(_stage("pus_packet", packet, {
            "primary_header": to_hex(packet[:6]),
            "secondary_header": to_hex(packet[6:11]),
            "app_data": to_hex(packet[11:-2]),
            "pec": to_hex(packet[-2:]),
        }))
    elif frame.control_cmd:
        stages.append(_stage("bd_control_command", frame.data))

    tf = frame.encode()
    has_seg = frame.segment_header and not frame.control_cmd
    stages.append(_stage("tc_transfer_frame", tf, {
        "primary_header": to_hex(tf[:5]),
        "segment_header": to_hex(tf[5:6]) if has_seg else "(none)",
        "frame_type": frame.frame_type(),
        "frame_length_field": len(tf) - 1,
    }))
    if frame.with_fecf:
        stages.append(_stage("fecf_crc", tf[-2:], {"covered_octets": len(tf) - 2}))

    rnd = randomizer.randomize(tf) if randomize else tf
    stages.append(_stage("randomized_frame", rnd, {
        "enabled": randomize,
        "sequence_used": to_hex(randomizer.sequence(len(tf))) if randomize else "",
    }))

    blocks, fill = bch.encode(rnd)
    coded = b"".join(blocks)
    stages.append(_stage("bch_codeblocks", coded, {
        "codeblocks": len(blocks), "fill_octets": fill,
        "blocks": [to_hex(b) for b in blocks],
    }))

    cltu = START_SEQUENCE + coded + TAIL_SEQUENCE
    stages.append(_stage("cltu", cltu, {
        "start_sequence": to_hex(START_SEQUENCE),
        "tail_sequence": to_hex(TAIL_SEQUENCE),
    }))
    return {"stages": stages, "cltu": cltu, "frame": tf}


def decode_cltu(cltu: bytes, randomized: bool = True, with_fecf: bool = True,
                segment_header: bool = True, with_pec: bool = True,
                correct: bool = True) -> dict:
    """Receiving-end chain, used to verify generated CLTUs independently."""
    report = {"ok": False, "steps": []}
    if cltu[:2] != START_SEQUENCE:
        report["error"] = f"start sequence {to_hex(cltu[:2])} != EB 90"
        return report
    body = cltu[2:]
    info = bytearray()
    statuses = []
    tail_found = False
    for i in range(0, len(body), 8):
        blk = body[i:i + 8]
        if blk == TAIL_SEQUENCE:
            tail_found = True
            break
        if len(blk) < 8:
            break
        data, st = bch.decode_block(blk, correct)
        statuses.append(st)
        if st == "error":
            report["error"] = f"uncorrectable codeblock #{i // 8}"
            report["codeblock_status"] = statuses
            return report
        info += data
    report["codeblock_status"] = statuses
    report["tail_found"] = tail_found
    frame = randomizer.derandomize(bytes(info)) if randomized else bytes(info)
    pf = parse_frame(frame, with_fecf, segment_header)
    report["frame"] = {k: (to_hex(v) if isinstance(v, bytes) else v) for k, v in pf.items()}
    ok = tail_found and pf.get("fecf_ok", True)
    if not pf["control_cmd"]:
        try:
            pk = parse_pus_tc(pf["data"], with_pec)
            report["packet"] = pk
            ok = ok and pk["length_ok"] and pk.get("pec_ok", True)
        except ValueError as e:
            report["packet_error"] = str(e)
            ok = False
    report["ok"] = bool(ok)
    return report
