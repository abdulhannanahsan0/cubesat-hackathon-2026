"""Modified BCH(63,56) codeblocks (CCSDS 231.0-B-4 §3).

Each codeblock is 8 octets: 56 information bits, then 7 parity bits, then a
single filler bit = 0. Generator polynomial g(x) = x^7 + x^6 + x^2 + 1.
The parity bits are the remainder of info(x)·x^7 / g(x), *complemented*
(so an all-zero info field gives parity 1111111 -> last octet 0xFE).

If the data does not fill the last codeblock, fill octets 0x55 (alternating
0/1 starting with 0, §3.3.3) are appended.

The decoder supports the two modes in §3.4: single-error correction (SEC)
and pure error detection (TED).
"""

INFO_OCTETS = 7
FILL_OCTET = 0x55
_G_LOW = 0x45          # g(x) without the x^7 term: x^6 + x^2 + 1


def _remainder(info7: bytes) -> int:
    reg = 0
    for byte in info7:
        for i in range(7, -1, -1):
            bit = (byte >> i) & 1
            fb = bit ^ ((reg >> 6) & 1)
            reg = (reg << 1) & 0x7F
            if fb:
                reg ^= _G_LOW
    return reg


def parity_octet(info7: bytes) -> int:
    """Complemented parity + filler bit, as transmitted."""
    return ((~_remainder(info7)) & 0x7F) << 1


def encode(data: bytes) -> tuple[list[bytes], int]:
    """Return (codeblocks, n_fill_octets)."""
    fill = (-len(data)) % INFO_OCTETS
    data = bytes(data) + bytes([FILL_OCTET] * fill)
    blocks = []
    for i in range(0, len(data), INFO_OCTETS):
        info = data[i:i + INFO_OCTETS]
        blocks.append(info + bytes([parity_octet(info)]))
    return blocks, fill


# --------------------------------------------------------------- decoding
def _syndrome(block: bytes) -> int:
    return _remainder(block[:7]) ^ ((~block[7] >> 1) & 0x7F)


def _build_syndrome_table() -> dict:
    """Syndrome of every single-bit error over the 63 code bits."""
    zero = bytes(7) + bytes([parity_octet(bytes(7))])
    table = {}
    for bit in range(63):
        b = bytearray(zero)
        b[bit // 8] ^= 0x80 >> (bit % 8)
        table[_syndrome(bytes(b))] = bit
    return table


_SYN_TABLE = _build_syndrome_table()


def decode_block(block: bytes, correct: bool = True) -> tuple[bytes, str]:
    """Return (info7, status) where status is 'ok', 'corrected@<bit>' or 'error'."""
    if len(block) != 8:
        raise ValueError("codeblock must be 8 octets")
    s = _syndrome(block)
    if s == 0:
        return block[:7], "ok"
    if correct and s in _SYN_TABLE:
        bit = _SYN_TABLE[s]
        b = bytearray(block)
        b[bit // 8] ^= 0x80 >> (bit % 8)
        return bytes(b[:7]), f"corrected@{bit}"
    return block[:7], "error"
