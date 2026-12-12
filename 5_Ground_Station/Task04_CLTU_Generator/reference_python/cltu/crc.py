"""CRC-16-CCITT as used by CCSDS.

Same polynomial is used for two different fields:
  * TC Transfer Frame FECF      (CCSDS 232.0-B-4 §4.1.4.2)
  * PUS Packet Error Control    (ECSS-E-ST-70-41C §7.4.3.1)

Generator x^16 + x^12 + x^5 + 1 (0x1021), preset 0xFFFF, no reflection,
no final XOR. Check value for ASCII "123456789" is 0x29B1.
"""


def crc16_ccitt(data: bytes, init: int = 0xFFFF) -> int:
    crc = init
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) if crc & 0x8000 else (crc << 1)
            crc &= 0xFFFF
    return crc
