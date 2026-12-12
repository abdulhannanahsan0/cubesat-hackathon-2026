#pragma once
#include "bytes.h"

struct PusTcConfig {
    uint16_t apid = 0x10;
    uint16_t sequenceCount = 0;
    uint8_t sequenceFlags = 3;
    uint8_t pusVersion = 2;
    uint8_t acknowledgementFlags = 0;
    uint8_t serviceType = 17;
    uint8_t messageSubtype = 1;
    uint16_t sourceId = 0;
    int sourceIdBytes = 2;
    bool includePacketErrorControl = true;
};

Bytes buildPusTcPacket(const PusTcConfig& config, const Bytes& applicationData);
