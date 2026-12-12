#pragma once
#include <string>
#include <vector>

#include "bytes.h"

struct Description {
    std::vector<std::string> lines;
    std::vector<std::string> warnings;
};

Description describePusPacket(const Bytes& packet, int sourceIdBytes, bool hasPacketErrorControl);
Description describeTcFrame(const Bytes& frame, bool hasSegmentHeader, bool hasFecf);
Description describeCltu(const Bytes& cltu);
std::string formatDescription(const Description& description);
std::string formatStage(const std::string& title, const Bytes& data, bool showBinary);
