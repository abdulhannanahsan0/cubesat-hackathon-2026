#pragma once
#include <string>

#include "bytes.h"

inline const Bytes kCltuStartSequence{0xEB, 0x90};
inline const Bytes kCltuTailSequence{0xC5, 0xC5, 0xC5, 0xC5, 0xC5, 0xC5, 0xC5, 0x79};

struct CltuOptions {
    bool randomize = true;
    bool fillBeforeRandomization = false;
};

struct CltuStages {
    Bytes randomized;
    Bytes coded;
    Bytes cltu;
};

struct CltuDecodeResult {
    bool ok = false;
    int correctedBlocks = 0;
    Bytes data;
    std::string error;
};

CltuStages buildCltu(const Bytes& frame, const CltuOptions& options);
CltuDecodeResult decodeCltu(const Bytes& cltu, const CltuOptions& options);
