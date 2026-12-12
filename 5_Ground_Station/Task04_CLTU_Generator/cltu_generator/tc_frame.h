#pragma once
#include "bytes.h"

constexpr size_t kTcPrimaryHeaderSize = 5;
constexpr size_t kTcMaxFrameLength = 1024;

struct TcFrameConfig {
    uint8_t versionNumber = 0;
    bool bypass = false;
    bool controlCommand = false;
    uint16_t spacecraftId = 0x123;
    uint8_t virtualChannelId = 1;
    uint8_t sequenceNumber = 0;
    bool useSegmentHeader = true;
    uint8_t segmentSequenceFlags = 3;
    uint8_t mapId = 0;
    bool useFecf = true;
};

Bytes buildTcFrame(const TcFrameConfig& config, const Bytes& data);
bool checkFecf(const Bytes& frame);
Bytes trimToFrame(const Bytes& decodedData);
