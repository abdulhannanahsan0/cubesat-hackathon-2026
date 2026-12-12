"""PUS-C telecommand packet (CCSDS 133.0-B-2 Space Packet + ECSS-E-ST-70-41C).

Layout produced (all fields big-endian):

  Primary header (6 octets)
    version(3)=000 | type(1)=1 | sec_hdr_flag(1) | APID(11)
    seq_flags(2)   | seq_count(14)
    packet_data_length(16) = octets in data field - 1
  TC secondary header (5 octets, PUS-C)
    pus_version(4)=2 | ack_flags(4) | service(8) | subtype(8) | source_id(16)
  Application data (variable)
  Packet error control (2 octets, CRC-16-CCITT, optional)

This is byte-for-byte the format the team's ground station (tc_builder.cpp)
and OBC (heltec_link_task.c) already exchange, so a CLTU generated here
carries a command the flight software executes.
"""
from dataclasses import dataclass, field

from .crc import crc16_ccitt

SEQ_FLAGS_UNSEGMENTED = 0b11
MAX_APID = 0x7FF


@dataclass
class PusTc:
    apid: int = 0x010
    seq_count: int = 0
    service: int = 8
    subtype: int = 1
    source_id: int = 1
    ack_flags: int = 0b1001          # acceptance + completion
    app_data: bytes = b""
    pus_version: int = 2
    seq_flags: int = SEQ_FLAGS_UNSEGMENTED
    with_pec: bool = True
    sec_hdr: bool = True

    def validate(self):
        errs = []
        if not 0 <= self.apid <= MAX_APID:
            errs.append(f"APID {self.apid:#x} outside 0..0x7FF")
        if self.apid == MAX_APID:
            errs.append("APID 0x7FF is reserved for idle packets")
        if not 0 <= self.seq_count <= 0x3FFF:
            errs.append("sequence count outside 0..16383")
        for name, v, hi in (("service", self.service, 255), ("subtype", self.subtype, 255),
                            ("source_id", self.source_id, 0xFFFF), ("ack_flags", self.ack_flags, 15),
                            ("seq_flags", self.seq_flags, 3)):
            if not 0 <= v <= hi:
                errs.append(f"{name} {v} outside 0..{hi}")
        if errs:
            raise ValueError("; ".join(errs))

    def encode(self) -> bytes:
        self.validate()
        sec = b""
        if self.sec_hdr:
            sec = bytes([(self.pus_version << 4) | self.ack_flags, self.service, self.subtype,
                         self.source_id >> 8, self.source_id & 0xFF])
        body = sec + bytes(self.app_data)
        data_field_len = len(body) + (2 if self.with_pec else 0)
        if data_field_len == 0:
            raise ValueError("space packet data field cannot be empty")
        hdr = bytes([
            (1 << 4) | (int(self.sec_hdr) << 3) | (self.apid >> 8),
            self.apid & 0xFF,
            (self.seq_flags << 6) | (self.seq_count >> 8),
            self.seq_count & 0xFF,
            (data_field_len - 1) >> 8,
            (data_field_len - 1) & 0xFF,
        ])
        pkt = hdr + body
        if self.with_pec:
            crc = crc16_ccitt(pkt)
            pkt += bytes([crc >> 8, crc & 0xFF])
        return pkt


def parse_pus_tc(pkt: bytes, with_pec: bool = True) -> dict:
    """Decode a TC space packet back into fields (used by the verifier)."""
    if len(pkt) < 7:
        raise ValueError("packet shorter than primary header + 1")
    version = pkt[0] >> 5
    ptype = (pkt[0] >> 4) & 1
    shf = (pkt[0] >> 3) & 1
    apid = ((pkt[0] & 0x07) << 8) | pkt[1]
    seq_flags = pkt[2] >> 6
    seq_count = ((pkt[2] & 0x3F) << 8) | pkt[3]
    dlen = (pkt[4] << 8) | pkt[5]
    total = 6 + dlen + 1
    out = dict(version=version, type=ptype, sec_hdr_flag=shf, apid=apid,
               seq_flags=seq_flags, seq_count=seq_count, packet_data_length=dlen,
               total_length=total, length_ok=(total == len(pkt)))
    body_end = total - (2 if with_pec else 0)
    p = 6
    if shf:
        out.update(pus_version=pkt[6] >> 4, ack_flags=pkt[6] & 0xF, service=pkt[7],
                   subtype=pkt[8], source_id=(pkt[9] << 8) | pkt[10])
        p = 11
    out["app_data"] = pkt[p:body_end].hex().upper()
    if with_pec:
        rx = (pkt[total - 2] << 8) | pkt[total - 1]
        calc = crc16_ccitt(pkt[:total - 2])
        out.update(pec=f"{rx:04X}", pec_calc=f"{calc:04X}", pec_ok=(rx == calc))
    return out


# ---------------------------------------------------------------- arguments
_ARG_SIZES = {"u8": 1, "i8": 1, "u16": 2, "i16": 2, "u32": 4, "i32": 4}


def encode_args(arg_defs: list, values: dict) -> bytes:
    """Serialise command arguments per the spacecraft ICD (big-endian)."""
    out = bytearray()
    for a in arg_defs:
        name, typ = a["name"], a["type"]
        raw = values.get(name, a.get("default"))
        if raw is None or raw == "":
            raise ValueError(f"argument '{name}' missing")
        if typ == "hex":
            b = bytes.fromhex(str(raw).replace(" ", ""))
            out += b
            continue
        if typ == "str":
            out += str(raw).encode("ascii")
            continue
        size = _ARG_SIZES[typ]
        v = int(str(raw), 0)
        lo, hi = a.get("min"), a.get("max")
        if lo is not None and v < lo or hi is not None and v > hi:
            raise ValueError(f"argument '{name}'={v} outside {lo}..{hi}")
        out += v.to_bytes(size, "big", signed=typ.startswith("i"))
    return bytes(out)
