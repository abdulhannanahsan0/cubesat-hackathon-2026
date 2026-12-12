#include "pus.h"

#include <stdexcept>

#include "crc16.h"
#include "validate.h"

namespace {

constexpr size_t kSecondaryHeaderFixedSize = 3;
constexpr size_t kPacketErrorControlSize = 2;
constexpr size_t kMaxDataFieldSize = 65536;

}

Bytes buildPusTcPacket(const PusTcConfig& config, const Bytes& applicationData) {
    requireAtMost(config.apid, 0x7FF, "APID");
    requireAtMost(config.sequenceCount, 0x3FFF, "packet sequence count");
    requireAtMost(config.sequenceFlags, 3, "sequence flags");
    requireAtMost(config.pusVersion, 15, "PUS version");
    requireAtMost(config.acknowledgementFlags, 15, "acknowledgement flags");
    if (config.sourceIdBytes < 0 || config.sourceIdBytes > 2) {
        throw std::invalid_argument("source ID size must be 0, 1 or 2 bytes");
    }
    if (config.sourceIdBytes == 1) requireAtMost(config.sourceId, 0xFF, "source ID");

    size_t dataFieldSize = kSecondaryHeaderFixedSize + config.sourceIdBytes + applicationData.size() +
                           (config.includePacketErrorControl ? kPacketErrorControlSize : 0);
    if (dataFieldSize > kMaxDataFieldSize) {
        throw std::invalid_argument("PUS packet data field is too large");
    }
    uint16_t lengthField = static_cast<uint16_t>(dataFieldSize - 1);

    Bytes packet;
    packet.reserve(6 + dataFieldSize);

    packet.push_back(static_cast<uint8_t>(0x18 | (config.apid >> 8)));
    packet.push_back(static_cast<uint8_t>(config.apid & 0xFF));
    packet.push_back(static_cast<uint8_t>((config.sequenceFlags << 6) | (config.sequenceCount >> 8)));
    packet.push_back(static_cast<uint8_t>(config.sequenceCount & 0xFF));
    packet.push_back(static_cast<uint8_t>(lengthField >> 8));
    packet.push_back(static_cast<uint8_t>(lengthField & 0xFF));

    packet.push_back(static_cast<uint8_t>((config.pusVersion << 4) | config.acknowledgementFlags));
    packet.push_back(config.serviceType);
    packet.push_back(config.messageSubtype);
    if (config.sourceIdBytes == 2) packet.push_back(static_cast<uint8_t>(config.sourceId >> 8));
    if (config.sourceIdBytes >= 1) packet.push_back(static_cast<uint8_t>(config.sourceId & 0xFF));

    packet.insert(packet.end(), applicationData.begin(), applicationData.end());

    if (config.includePacketErrorControl) {
        uint16_t crc = crc16(packet);
        packet.push_back(static_cast<uint8_t>(crc >> 8));
        packet.push_back(static_cast<uint8_t>(crc & 0xFF));
    }
    return packet;
}
