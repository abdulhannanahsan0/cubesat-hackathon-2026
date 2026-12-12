#include "randomizer.h"

/* CCSDS TC pseudo-randomizer (CCSDS 231.0-B-4, section 6): h(x) = x^8 + x^6 + x^4 + x^3 + x^2 + x + 1,
   all cells preset to 1 at the start of each frame. Sequence starts FF 39 9E 5A 68 E9 06 F5.
   (Integration fix: this previously generated the TM randomizer of CCSDS 131.0,
   h(x) = x^8 + x^7 + x^5 + x^3 + 1 -> FF 48 0E C0 ..., which is the wrong sequence for a CLTU.)
   Bit k of reg is cell k; the output is cell 7 and the feedback enters cell 0. */
Bytes randomizerSequence(size_t length) {
    Bytes sequence(length, 0);
    uint8_t reg = 0xFF;
    for (size_t i = 0; i < length; ++i) {
        uint8_t value = 0;
        for (int bit = 0; bit < 8; ++bit) {
            uint8_t out = (reg >> 7) & 1;
            uint8_t feedback = ((reg >> 1) ^ (reg >> 3) ^ (reg >> 4) ^ (reg >> 5) ^ (reg >> 6) ^ (reg >> 7)) & 1;
            reg = static_cast<uint8_t>((reg << 1) | feedback);
            value = static_cast<uint8_t>((value << 1) | out);
        }
        sequence[i] = value;
    }
    return sequence;
}

Bytes randomize(const Bytes& data) {
    Bytes sequence = randomizerSequence(data.size());
    Bytes out(data.size());
    for (size_t i = 0; i < data.size(); ++i) {
        out[i] = data[i] ^ sequence[i];
    }
    return out;
}
