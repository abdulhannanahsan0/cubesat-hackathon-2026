#pragma once
#include <optional>

#include "cltu.h"
#include "pus.h"
#include "tc_frame.h"

struct ChainInput {
    PusTcConfig pus;
    Bytes applicationData;
    TcFrameConfig frame;
    CltuOptions cltu;
    std::optional<Bytes> rawPacket;
    std::optional<Bytes> rawFrame;
};

struct ChainOutput {
    Bytes pusPacket;
    Bytes tcFrame;
    Bytes randomizedFrame;
    Bytes codedData;
    Bytes cltu;
};

ChainOutput runChain(const ChainInput& input);
