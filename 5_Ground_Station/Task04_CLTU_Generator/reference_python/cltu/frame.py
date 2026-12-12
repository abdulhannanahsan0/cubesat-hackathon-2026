"""TC Transfer Frame (CCSDS 232.0-B-4, TC Space Data Link Protocol).

  Primary header (5 octets)
    TFVN(2)=00 | bypass(1) | control_cmd(1) | spare(2)=00 | SCID(10)
    VCID(6) | frame_length(10) = total frame octets - 1
    frame_sequence_number(8)
  Segment header (1 octet, optional, only on Type-D/B *data* frames
  carrying MAP service): seq_flags(2) | MAP_ID(6)
  Data field
  FECF (2 octets, CRC-16-CCITT over header + data, optional per mission)

Frame types (§4.1.2.3):
  bypass=0 ctrl=0  Type-AD  sequence-controlled data   (FARM checks FSN)
  bypass=1 ctrl=0  Type-BD  expedited data             (FSN ignored)
  bypass=1 ctrl=1  Type-BC  control command (Unlock / Set V(R))
  bypass=0 ctrl=1  invalid
Maximum frame length is 1024 octets.
"""
from dataclasses import dataclass

from .crc import crc16_ccitt

MAX_FRAME_LEN = 1024
HEADER_LEN = 5

# Control command data fields (§4.1.3.3)
def bc_unlock() -> bytes:
    return b"\x00"


def bc_set_vr(vr: int) -> bytes:
    if not 0 <= vr <= 255:
        raise ValueError("V(R) outside 0..255")
    return bytes([0x82, 0x00, vr])


@dataclass
class TcFrame:
    scid: int = 0x0AB
    vcid: int = 0
    fsn: int = 0
    bypass: bool = True
    control_cmd: bool = False
    data: bytes = b""
    segment_header: bool = True
    seq_flags: int = 0b11          # unsegmented
    map_id: int = 0
    with_fecf: bool = True

    def frame_type(self) -> str:
        return {(0, 0): "AD", (1, 0): "BD", (1, 1): "BC", (0, 1): "invalid"}[
            (int(self.bypass), int(self.control_cmd))]

    def validate(self):
        errs = []
        if not 0 <= self.scid <= 0x3FF:
            errs.append("SCID outside 0..1023")
        if not 0 <= self.vcid <= 0x3F:
            errs.append("VCID outside 0..63")
        if not 0 <= self.fsn <= 0xFF:
            errs.append("frame sequence number outside 0..255")
        if self.control_cmd and not self.bypass:
            errs.append("control command flag requires bypass flag (Type-BC)")
        if self.control_cmd and self.segment_header:
            errs.append("control command frames carry no segment header")
        if not 0 <= self.map_id <= 0x3F:
            errs.append("MAP ID outside 0..63")
        if not 0 <= self.seq_flags <= 3:
            errs.append("segment sequence flags outside 0..3")
        if not self.data:
            errs.append("frame data field is empty")
        if self.total_length() > MAX_FRAME_LEN:
            errs.append(f"frame length {self.total_length()} exceeds {MAX_FRAME_LEN} octets")
        if errs:
            raise ValueError("; ".join(errs))

    def total_length(self) -> int:
        return HEADER_LEN + int(self.segment_header and not self.control_cmd) + len(self.data) \
            + (2 if self.with_fecf else 0)

    def encode(self) -> bytes:
        self.validate()
        flen = self.total_length() - 1
        hdr = bytes([
            (int(self.bypass) << 5) | (int(self.control_cmd) << 4) | (self.scid >> 8),
            self.scid & 0xFF,
            (self.vcid << 2) | (flen >> 8),
            flen & 0xFF,
            self.fsn,
        ])
        seg = bytes([(self.seq_flags << 6) | self.map_id]) \
            if self.segment_header and not self.control_cmd else b""
        frame = hdr + seg + bytes(self.data)
        if self.with_fecf:
            crc = crc16_ccitt(frame)
            frame += bytes([crc >> 8, crc & 0xFF])
        return frame


def parse_frame(frame: bytes, with_fecf: bool = True, segment_header: bool = True) -> dict:
    if len(frame) < HEADER_LEN + 1:
        raise ValueError("frame shorter than header")
    out = dict(
        tfvn=frame[0] >> 6,
        bypass=(frame[0] >> 5) & 1,
        control_cmd=(frame[0] >> 4) & 1,
        spare=(frame[0] >> 2) & 3,
        scid=((frame[0] & 3) << 8) | frame[1],
        vcid=frame[2] >> 2,
        frame_length=(((frame[2] & 3) << 8) | frame[3]) + 1,
        fsn=frame[4],
    )
    out["frame_type"] = {(0, 0): "AD", (1, 0): "BD", (1, 1): "BC", (0, 1): "invalid"}[
        (out["bypass"], out["control_cmd"])]
    n = out["frame_length"]
    if n > len(frame):
        raise ValueError(f"header says {n} octets, only {len(frame)} available")
    frame = frame[:n]
    p = HEADER_LEN
    if segment_header and not out["control_cmd"]:
        out["seq_flags"] = frame[p] >> 6
        out["map_id"] = frame[p] & 0x3F
        p += 1
    end = n - (2 if with_fecf else 0)
    out["data"] = frame[p:end]
    if with_fecf:
        rx = (frame[n - 2] << 8) | frame[n - 1]
        calc = crc16_ccitt(frame[:n - 2])
        out.update(fecf=f"{rx:04X}", fecf_calc=f"{calc:04X}", fecf_ok=(rx == calc))
    return out
