"""
tc_processing.py — build and validate the three TC levels the TC client sends.

  BD command segment : segment header (seq flags | MAP ID) + PUS TC packet
  TC Transfer Frame  : CCSDS 232.0-B 5-byte header + segment + FECF (CRC-16)
  CLTU               : EB90 | randomised frame in BCH(63,56) codeblocks | tail

Operators may paste hex at any level (it is validated before sending) or have
it generated from fields. Self-contained: CRC-16-CCITT, TC randomiser
(h(x)=x^8+x^6+x^4+x^3+x^2+x+1) and BCH encoder/decoder (g(x)=x^7+x^6+x^2+1)
per CCSDS 231.0-B.
"""
from typing import Any, Dict, List, Tuple

START = bytes.fromhex("EB90")
TAIL = bytes.fromhex("C5C5C5C5C5C5C579")


def crc16(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def hexs(b: bytes) -> str:
    return " ".join(f"{x:02X}" for x in b)


def parse_hex(text: str) -> bytes:
    t = "".join(ch for ch in text if ch not in " \n\r\t:,")
    if t.lower().startswith("0x"):
        t = t[2:]
    try:
        return bytes.fromhex(t)
    except ValueError:
        raise ValueError("not valid hexadecimal") from None


# ------------------------------------------------------------- randomiser
def _rand_seq(n: int) -> bytes:
    r, out = [1] * 8, bytearray()
    for _ in range(n):
        b = 0
        for _ in range(8):
            o = r[7]
            fb = r[1] ^ r[3] ^ r[4] ^ r[5] ^ r[6] ^ r[7]
            b = (b << 1) | o
            r = [fb] + r[:7]
        out.append(b)
    return bytes(out)


def randomize(data: bytes) -> bytes:
    return bytes(a ^ b for a, b in zip(data, _rand_seq(len(data))))


# -------------------------------------------------------------------- BCH
def _bch_rem(info: bytes) -> int:
    reg = 0
    for byte in info:
        for i in range(7, -1, -1):
            fb = ((byte >> i) & 1) ^ ((reg >> 6) & 1)
            reg = (reg << 1) & 0x7F
            if fb:
                reg ^= 0x45
    return reg


def bch_encode(data: bytes) -> bytes:
    data = data + b"\x55" * ((-len(data)) % 7)
    return b"".join(data[i:i + 7] + bytes([((~_bch_rem(data[i:i + 7])) & 0x7F) << 1])
                    for i in range(0, len(data), 7))


def _bch_ok(block: bytes) -> bool:
    return (_bch_rem(block[:7]) ^ ((~block[7] >> 1) & 0x7F)) == 0


# ---------------------------------------------------------------- builders
def build_pus_tc(apid: int, seq: int, service: int, subtype: int, app_data: bytes, source_id: int = 1,
                 ack: int = 0x9) -> bytes:
    body = bytes([0x20 | (ack & 0xF), service, subtype, source_id >> 8, source_id & 0xFF]) + app_data
    dlen = len(body) + 2 - 1
    hdr = bytes([0x18 | (apid >> 8), apid & 0xFF, 0xC0 | (seq >> 8 & 0x3F), seq & 0xFF, dlen >> 8, dlen & 0xFF])
    pkt = hdr + body
    return pkt + crc16(pkt).to_bytes(2, "big")


def build_segment(packet: bytes, map_id: int = 0, seq_flags: int = 3) -> bytes:
    return bytes([(seq_flags << 6) | (map_id & 0x3F)]) + packet


def build_frame(data: bytes, scid: int, vcid: int, fsn: int, bypass: bool = True, ctrl: bool = False) -> bytes:
    flen = 5 + len(data) + 2 - 1
    if flen + 1 > 1024:
        raise ValueError("TC frame longer than 1024 octets")
    hdr = bytes([(int(bypass) << 5) | (int(ctrl) << 4) | (scid >> 8 & 0x3),
                 scid & 0xFF, (vcid & 0x3F) << 2 | (flen >> 8 & 0x3), flen & 0xFF, fsn & 0xFF])
    fr = hdr + data
    return fr + crc16(fr).to_bytes(2, "big")


def build_cltu(frame: bytes, randomise: bool = True) -> bytes:
    return START + bch_encode(randomize(frame) if randomise else frame) + TAIL


def build_from_fields(f: Dict[str, Any]) -> Dict[str, str]:
    """Generate every level from operator fields; returns hex per level."""
    pkt = build_pus_tc(int(f.get("apid", 0x010)), int(f.get("seq", 0)), int(f.get("service", 17)),
                       int(f.get("subtype", 1)), parse_hex(str(f.get("app_data", ""))))
    seg = build_segment(pkt, int(f.get("map_id", 0)))
    frame = build_frame(seg, int(f.get("scid", 171)), int(f.get("vcid", 0)), int(f.get("fsn", 0)))
    cltu = build_cltu(frame, bool(f.get("randomise", True)))
    return {"packet": hexs(pkt), "segment": hexs(seg), "frame": hexs(frame), "cltu": hexs(cltu)}


# -------------------------------------------------------------- validation
def _check_packet(pkt: bytes, errs: List[str]):
    if len(pkt) < 7:
        errs.append("PUS packet shorter than 7 octets"); return
    if pkt[0] >> 5 != 0:
        errs.append("packet version != 0")
    if not (pkt[0] >> 4) & 1:
        errs.append("packet type is TM, expected TC")
    total = 6 + ((pkt[4] << 8) | pkt[5]) + 1
    if total != len(pkt):
        errs.append(f"packet length field says {total} octets, got {len(pkt)}")
    elif crc16(pkt[:-2]) != int.from_bytes(pkt[-2:], "big"):
        errs.append("packet error control (CRC) mismatch")


def validate(level: str, data: bytes) -> Tuple[bool, List[str], Dict[str, Any]]:
    """Return (ok, errors, info) for a 'segment', 'frame' or 'cltu'."""
    errs: List[str] = []
    info: Dict[str, Any] = {"octets": len(data)}
    if level == "segment":
        if len(data) < 8:
            errs.append("segment shorter than header + packet")
        else:
            info.update(seq_flags=data[0] >> 6, map_id=data[0] & 0x3F)
            _check_packet(data[1:], errs)
    elif level == "frame":
        if len(data) < 8:
            errs.append("frame shorter than header + FECF")
        else:
            flen = (((data[2] & 3) << 8) | data[3]) + 1
            info.update(version=data[0] >> 6, bypass=(data[0] >> 5) & 1, ctrl=(data[0] >> 4) & 1,
                        scid=((data[0] & 3) << 8) | data[1], vcid=data[2] >> 2, fsn=data[4], length_field=flen)
            if data[0] >> 6:
                errs.append("transfer frame version != 00")
            if info["ctrl"] and not info["bypass"]:
                errs.append("control command flag set without bypass flag")
            if flen != len(data):
                errs.append(f"frame length field says {flen} octets, got {len(data)}")
            elif crc16(data[:-2]) != int.from_bytes(data[-2:], "big"):
                errs.append("FECF (CRC) mismatch")
    elif level == "cltu":
        if data[:2] != START:
            errs.append("missing start sequence EB 90")
        body = data[2:]
        if body[-8:] != TAIL:
            errs.append("missing tail sequence")
        else:
            body = body[:-8]
        if len(body) % 8:
            errs.append("code blocks are not a multiple of 8 octets")
        else:
            bad = [i for i in range(0, len(body), 8) if not _bch_ok(body[i:i + 8])]
            info["codeblocks"] = len(body) // 8
            if bad:
                errs.append(f"BCH parity error in codeblock(s) {[i // 8 for i in bad]}")
            elif body:
                frame = randomize(b"".join(body[i:i + 7] for i in range(0, len(body), 8)))
                flen = (((frame[2] & 3) << 8) | frame[3]) + 1
                ok, ferrs, finfo = validate("frame", frame[:flen])
                info["frame"] = finfo
                errs += [f"embedded frame: {e}" for e in ferrs]
    else:
        errs.append(f"unknown TC level '{level}'")
    return not errs, errs, info


def extract_packet(level: str, data: bytes) -> bytes:
    """Recover the PUS packet from a validated segment / frame / CLTU (server side)."""
    if level == "cltu":
        body = data[2:-8]
        frame = randomize(b"".join(body[i:i + 7] for i in range(0, len(body), 8)))
        flen = (((frame[2] & 3) << 8) | frame[3]) + 1
        data, level = frame[:flen], "frame"
    if level == "frame":
        data, level = data[5:-2], "segment"
    return data[1:]
