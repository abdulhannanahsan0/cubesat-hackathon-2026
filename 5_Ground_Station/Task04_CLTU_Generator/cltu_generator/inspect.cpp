#include "inspect.h"

#include <iomanip>
#include <sstream>

#include "cltu.h"
#include "crc16.h"

namespace {

std::string row(const std::string& label, const std::string& value) {
    std::string out = "  " + label;
    if (out.size() < 30) out.append(30 - out.size(), ' ');
    return out + ": " + value;
}

std::string hexNumber(unsigned value, int width = 0) {
    std::ostringstream stream;
    stream << "0x" << std::hex << std::uppercase << std::setw(width) << std::setfill('0') << value;
    return stream.str();
}

std::string number(unsigned value) {
    return std::to_string(value) + " (" + hexNumber(value) + ")";
}

Bytes slice(const Bytes& data, size_t from, size_t to) {
    return Bytes(data.begin() + static_cast<std::ptrdiff_t>(from), data.begin() + static_cast<std::ptrdiff_t>(to));
}

}

Description describePusPacket(const Bytes& p, int sourceIdBytes, bool hasPacketErrorControl) {
    Description d;
    size_t pecSize = hasPacketErrorControl ? 2 : 0;
    if (p.size() < 6 + pecSize) {
        d.warnings.push_back("packet is too short for a primary header and error control field");
        return d;
    }

    unsigned version = p[0] >> 5;
    unsigned type = (p[0] >> 4) & 1;
    unsigned secondaryFlag = (p[0] >> 3) & 1;
    unsigned apid = ((p[0] & 7) << 8) | p[1];
    unsigned sequenceFlags = p[2] >> 6;
    unsigned sequenceCount = ((p[2] & 0x3F) << 8) | p[3];
    unsigned dataLength = (p[4] << 8) | p[5];

    d.lines.push_back("Primary header (6 bytes): " + bytes::toHex(slice(p, 0, 6)));
    d.lines.push_back(row("Packet version", std::to_string(version)));
    d.lines.push_back(row("Packet type", std::to_string(type) + (type ? " (telecommand)" : " (telemetry)")));
    d.lines.push_back(row("Secondary header flag", std::to_string(secondaryFlag)));
    d.lines.push_back(row("APID", number(apid)));
    d.lines.push_back(row("Sequence flags", std::to_string(sequenceFlags)));
    d.lines.push_back(row("Sequence count", number(sequenceCount)));
    d.lines.push_back(row("Packet data length", std::to_string(dataLength) + " (data field = " + std::to_string(dataLength + 1) + " bytes)"));
    if (p.size() != static_cast<size_t>(dataLength) + 7) {
        d.warnings.push_back("length field implies " + std::to_string(dataLength + 7) + " bytes but the packet has " + std::to_string(p.size()));
    }

    size_t end = p.size() - pecSize;
    size_t pos = 6;
    if (secondaryFlag) {
        size_t headerSize = 3 + static_cast<size_t>(sourceIdBytes);
        if (pos + headerSize > end) {
            d.warnings.push_back("secondary header does not fit in the packet");
            pos = end;
        } else {
            d.lines.push_back("Secondary header (" + std::to_string(headerSize) + " bytes): " + bytes::toHex(slice(p, pos, pos + headerSize)));
            d.lines.push_back(row("PUS version", std::to_string(p[pos] >> 4)));
            d.lines.push_back(row("Acknowledgement flags", std::to_string(p[pos] & 0x0F)));
            d.lines.push_back(row("Service type", number(p[pos + 1])));
            d.lines.push_back(row("Message subtype", number(p[pos + 2])));
            unsigned sourceId = 0;
            for (int i = 0; i < sourceIdBytes; ++i) sourceId = (sourceId << 8) | p[pos + 3 + static_cast<size_t>(i)];
            if (sourceIdBytes > 0) d.lines.push_back(row("Source ID", number(sourceId)));
            pos += headerSize;
        }
    }
    d.lines.push_back(row("Application data", std::to_string(end - pos) + " bytes: " + bytes::toHex(slice(p, pos, end))));

    if (hasPacketErrorControl) {
        unsigned value = (p[end] << 8) | p[end + 1];
        bool valid = crc16(p) == 0;
        d.lines.push_back(row("Packet error control (CRC)", hexNumber(value, 4) + (valid ? " (valid)" : " (INVALID)")));
        if (!valid) d.warnings.push_back("packet error control does not match the packet contents");
    }
    return d;
}

Description describeTcFrame(const Bytes& f, bool hasSegmentHeader, bool hasFecf) {
    Description d;
    size_t fecfSize = hasFecf ? 2 : 0;
    size_t segmentSize = hasSegmentHeader ? 1 : 0;
    if (f.size() < 5 + segmentSize + fecfSize) {
        d.warnings.push_back("frame is too short for its header, segment header and FECF");
        return d;
    }

    unsigned version = f[0] >> 6;
    unsigned bypass = (f[0] >> 5) & 1;
    unsigned control = (f[0] >> 4) & 1;
    unsigned reserved = (f[0] >> 2) & 3;
    unsigned scid = ((f[0] & 3) << 8) | f[1];
    unsigned vcid = f[2] >> 2;
    unsigned length = ((f[2] & 3) << 8) | f[3];

    d.lines.push_back("Primary header (5 bytes): " + bytes::toHex(slice(f, 0, 5)));
    d.lines.push_back(row("Version number", std::to_string(version)));
    d.lines.push_back(row("Bypass flag", std::to_string(bypass) + (bypass ? " (Type-B, BD frame)" : " (Type-A, AD frame)")));
    d.lines.push_back(row("Control command flag", std::to_string(control) + (control ? " (Type-C, control command)" : " (Type-D, data)")));
    d.lines.push_back(row("Reserved spare", std::to_string(reserved)));
    d.lines.push_back(row("Spacecraft ID (SCID)", number(scid)));
    d.lines.push_back(row("Virtual channel ID (VCID)", number(vcid)));
    d.lines.push_back(row("Frame length field", std::to_string(length) + " (frame = " + std::to_string(length + 1) + " bytes)"));
    d.lines.push_back(row("Frame sequence number", number(f[4])));
    if (f.size() != static_cast<size_t>(length) + 1) {
        d.warnings.push_back("length field implies " + std::to_string(length + 1) + " bytes but the frame has " + std::to_string(f.size()));
    }

    size_t end = f.size() - fecfSize;
    size_t pos = 5;
    if (hasSegmentHeader) {
        d.lines.push_back("Segment header (1 byte): " + bytes::toHex(slice(f, pos, pos + 1)));
        d.lines.push_back(row("Sequence flags", std::to_string(f[pos] >> 6)));
        d.lines.push_back(row("MAP ID", number(f[pos] & 0x3F)));
        pos += 1;
    }
    d.lines.push_back(row("Data field", std::to_string(end - pos) + " bytes: " + bytes::toHex(slice(f, pos, end))));

    if (hasFecf) {
        unsigned value = (f[end] << 8) | f[end + 1];
        bool valid = crc16(f) == 0;
        d.lines.push_back(row("Frame error control (FECF)", hexNumber(value, 4) + (valid ? " (valid)" : " (INVALID)")));
        if (!valid) d.warnings.push_back("FECF does not match the frame contents");
    }
    return d;
}

Description describeCltu(const Bytes& c) {
    Description d;
    if (c.size() < 18) {
        d.warnings.push_back("CLTU is too short");
        return d;
    }
    d.lines.push_back(row("Start sequence", bytes::toHex(slice(c, 0, 2))));
    if (slice(c, 0, 2) != kCltuStartSequence) d.warnings.push_back("start sequence is not EB 90");

    size_t codedSize = c.size() - 10;
    if (codedSize % 8 != 0) d.warnings.push_back("coded region is not a whole number of 8-byte codeblocks");
    size_t blocks = codedSize / 8;
    for (size_t i = 0; i < blocks; ++i) {
        size_t start = 2 + i * 8;
        d.lines.push_back(row("Codeblock " + std::to_string(i + 1), bytes::toHex(slice(c, start, start + 7)) + " | parity " +
                                                                        bytes::toHex({c[start + 7]})));
        if (c[start + 7] & 1) d.warnings.push_back("filler bit of codeblock " + std::to_string(i + 1) + " is not 0");
    }
    d.lines.push_back(row("Tail sequence", bytes::toHex(slice(c, c.size() - 8, c.size()))));
    if (slice(c, c.size() - 8, c.size()) != kCltuTailSequence) d.warnings.push_back("tail sequence is not C5 C5 C5 C5 C5 C5 C5 79");
    return d;
}

std::string formatDescription(const Description& description) {
    std::string out;
    for (const std::string& line : description.lines) out += line + "\n";
    for (const std::string& warning : description.warnings) out += "  WARNING: " + warning + "\n";
    return out;
}

std::string formatStage(const std::string& title, const Bytes& data, bool showBinary) {
    std::string out = "== " + title + " (" + std::to_string(data.size()) + " bytes)\n";
    out += "HEX: " + bytes::toHex(data) + "\n";
    if (showBinary) out += "BIN: " + bytes::toBinary(data) + "\n";
    return out;
}
