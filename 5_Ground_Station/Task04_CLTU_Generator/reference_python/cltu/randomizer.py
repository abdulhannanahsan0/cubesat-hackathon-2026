"""TC pseudo-randomizer (CCSDS 231.0-B-4 §6).

Polynomial h(x) = x^8 + x^6 + x^4 + x^3 + x^2 + x + 1, register preset to
all ones at the start of every Transfer Frame. The sequence is XOR-ed onto
the frame bits *before* BCH encoding; fill octets added by the encoder are
not randomized. The sequence repeats every 255 bits and starts
FF 39 9E 5A 68 E9 06 F5 6C 89 2F A1 31 5E 08 C0 (spec Annex/figure), which
tests/test_cltu.py checks.

Randomization is its own inverse, so derandomize == randomize.
"""


def sequence(n_octets: int) -> bytes:
    # cells r[0]..r[7]; output is r[7]; new bit enters r[0]
    r = [1] * 8
    out = bytearray()
    for _ in range(n_octets):
        b = 0
        for _ in range(8):
            o = r[7]
            fb = r[1] ^ r[3] ^ r[4] ^ r[5] ^ r[6] ^ r[7]
            b = (b << 1) | o
            r = [fb] + r[:7]
        out.append(b)
    return bytes(out)


def randomize(data: bytes) -> bytes:
    seq = sequence(len(data))
    return bytes(a ^ b for a, b in zip(data, seq))


derandomize = randomize
