"""
framing.py — CORTEX message framing, driven entirely by config/protocol.json.

    [preamble][length][type][body ...][postamble]

`length_counts` says what the length field measures: "total" (whole message),
"body" (body only) or "after_length" (type + body + postamble). Field sizes,
byte order and the sync words are all configuration.
"""
import json
from dataclasses import dataclass
from typing import Any, Dict, Optional, Tuple


@dataclass
class Message:
    type_code: int
    name: str
    body: bytes

    def json(self) -> Dict[str, Any]:
        try:
            return json.loads(self.body.decode("utf-8")) if self.body else {}
        except (UnicodeDecodeError, ValueError):
            return {}


class FramingError(ValueError):
    pass


class Framer:
    def __init__(self, protocol: Dict[str, Any]):
        f = protocol["framing"]
        self.order = f.get("byte_order", "big")
        self.pre = bytes.fromhex(f["preamble"])
        self.post = bytes.fromhex(f.get("postamble", ""))
        self.lsize = int(f["length_field_size"])
        self.tsize = int(f["type_field_size"])
        self.counts = f.get("length_counts", "total")
        self.max_bytes = int(f.get("max_message_bytes", 65536))
        self.codes = {name: int(v, 0) for name, v in protocol["messages"].items() if not name.startswith("_")}
        self.names = {v: k for k, v in self.codes.items()}
        self.encodings = protocol.get("body_encoding", {})
        self.overhead = len(self.pre) + self.lsize + self.tsize + len(self.post)

    # ------------------------------------------------------------ encode
    def encode(self, name: str, body: Any = b"") -> bytes:
        if name not in self.codes:
            raise FramingError(f"message '{name}' not defined in protocol.json")
        if not isinstance(body, (bytes, bytearray)):
            body = json.dumps(body, separators=(",", ":")).encode("utf-8")
        total = self.overhead + len(body)
        length = {"total": total, "body": len(body),
                  "after_length": self.tsize + len(body) + len(self.post)}[self.counts]
        return (self.pre + length.to_bytes(self.lsize, self.order)
                + self.codes[name].to_bytes(self.tsize, self.order) + bytes(body) + self.post)

    # ------------------------------------------------------------ decode
    def _total_from_length(self, length: int) -> int:
        if self.counts == "total":
            return length
        if self.counts == "body":
            return self.overhead + length
        return len(self.pre) + self.lsize + length

    def extract(self, buf: bytearray) -> Tuple[Optional[Message], int, Optional[str]]:
        """Find one message at the start of buf.

        Returns (message, bytes_consumed, error). message None + consumed 0 =
        need more data. An error string means bytes were discarded (resync)."""
        i = buf.find(self.pre)
        if i < 0:
            keep = len(self.pre) - 1
            drop = max(0, len(buf) - keep)
            return None, drop, ("discarded %d bytes without preamble" % drop) if drop else None
        if i > 0:
            return None, i, "discarded %d bytes before preamble" % i
        hdr = len(self.pre) + self.lsize + self.tsize
        if len(buf) < hdr:
            return None, 0, None
        length = int.from_bytes(buf[len(self.pre):len(self.pre) + self.lsize], self.order)
        total = self._total_from_length(length)
        if total < self.overhead or total > self.max_bytes:
            return None, len(self.pre), "invalid length field %d" % length
        if len(buf) < total:
            return None, 0, None
        if self.post and bytes(buf[total - len(self.post):total]) != self.post:
            return None, len(self.pre), "postamble mismatch"
        code = int.from_bytes(buf[len(self.pre) + self.lsize:hdr], self.order)
        body = bytes(buf[hdr:total - len(self.post)])
        return Message(code, self.names.get(code, "0x%08X" % code), body), total, None
