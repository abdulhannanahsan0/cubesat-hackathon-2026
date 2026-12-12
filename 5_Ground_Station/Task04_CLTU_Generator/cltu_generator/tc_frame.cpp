#include "tc_frame.h"

#include <stdexcept>

#include "crc16.h"
#include "validate.h"

Bytes buildTcFrame(const TcFrameConfig& config, const Bytes& data) {
    requireAtMost(config.versionNumber, 3, "frame version number");
    requireAtMost(config.spacecraftId, 0x3FF, "spacecraft ID");
    requireAtMost(config.virtualChannelId, 0x3F, "virtual channel ID");
    requireAtMost(config.segmentSequenceFlags, 3, "segment sequence flags");
    requireAtMost(config.mapId, 0x3F, "MAP ID");

    size_t total = kTcPrimaryHeaderSize + (config.useSegmentHeader ? 1 : 0) + data.size() +
                   (config.useFecf ? 2 : 0);
    if (total > kTcMaxFrameLength) {
        throw std::invalid_argument("TC transfer frame would exceed " +
                                    std::to_string(kTcMaxFrameLength) + " bytes");
    }
    uint16_t lengthField = static_cast<uint16_t>(total - 1);

    Bytes frame;
    frame.reserve(total);

    frame.push_back(static_cast<uint8_t>((config.versionNumber << 6) | (config.bypass ? 0x20 : 0) |
                                         (config.controlCommand ? 0x10 : 0) |
                                         (config.spacecraftId >> 8)));
    frame.push_back(static_cast<uint8_t>(config.spacecraftId & 0xFF));
    frame.push_back(static_cast<uint8_t>((config.virtualChannelId << 2) | (lengthField >> 8)));
    frame.push_back(static_cast<uint8_t>(lengthField & 0xFF));
    frame.push_back(config.sequenceNumber);

    if (config.useSegmentHeader) {
        frame.push_back(static_cast<uint8_t>((config.segmentSequenceFlags << 6) | config.mapId));
    }
    frame.insert(frame.end(), data.begin(), data.end());

    if (config.useFecf) {
        uint16_t crc = crc16(frame);
        frame.push_back(static_cast<uint8_t>(crc >> 8));
        frame.push_back(static_cast<uint8_t>(crc & 0xFF));
    }
    return frame;
}

bool checkFecf(const Bytes& frame) {
    if (frame.size() < kTcPrimaryHeaderSize + 2) return false;
    return crc16(frame) == 0;
}

Bytes trimToFrame(const Bytes& decodedData) {
    if (decodedData.size() < kTcPrimaryHeaderSize) {
        throw std::invalid_argument("decoded data is shorter than a TC frame header");
    }
    size_t length = (((decodedData[2] & 0x03) << 8) | decodedData[3]) + 1;
    if (length > decodedData.size()) {
        throw std::invalid_argument("frame length field exceeds the decoded data");
    }
    return Bytes(decodedData.begin(), decodedData.begin() + static_cast<std::ptrdiff_t>(length));
}
