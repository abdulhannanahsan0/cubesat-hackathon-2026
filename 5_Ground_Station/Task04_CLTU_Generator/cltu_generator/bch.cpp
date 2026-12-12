#include "bch.h"

#include <array>
#include <stdexcept>

namespace bch {

namespace {

constexpr uint8_t kGeneratorTail = 0x45;
constexpr int kCodewordBits = 63;
constexpr int kDataBits = 56;

uint8_t remainderOf(const uint8_t* block) {
    uint8_t reg = 0;
    for (size_t i = 0; i < kInfoBytes; ++i) {
        for (int bit = 7; bit >= 0; --bit) {
            uint8_t in = (block[i] >> bit) & 1;
            uint8_t feedback = ((reg >> 6) & 1) ^ in;
            reg = static_cast<uint8_t>((reg << 1) & 0x7F);
            if (feedback) reg ^= kGeneratorTail;
        }
    }
    return reg;
}

void flipBit(uint8_t* block, int position) {
    if (position < kDataBits) {
        block[position / 8] ^= static_cast<uint8_t>(1 << (7 - position % 8));
    } else {
        block[7] ^= static_cast<uint8_t>(1 << (7 - (position - kDataBits)));
    }
}

const std::array<int, 128>& singleErrorTable() {
    static const std::array<int, 128> table = [] {
        std::array<int, 128> t;
        t.fill(-1);
        for (int position = 0; position < kCodewordBits; ++position) {
            uint8_t block[kBlockBytes] = {0, 0, 0, 0, 0, 0, 0, 0xFE};
            flipBit(block, position);
            t[syndrome(block)] = position;
        }
        return t;
    }();
    return table;
}

}

uint8_t parityByte(const uint8_t* block) {
    return static_cast<uint8_t>((remainderOf(block) ^ 0x7F) << 1);
}

uint8_t syndrome(const uint8_t* codeblock) {
    uint8_t received = static_cast<uint8_t>((codeblock[7] >> 1) ^ 0x7F);
    return remainderOf(codeblock) ^ received;
}

Bytes padToBlock(Bytes data) {
    while (data.size() % kInfoBytes != 0) data.push_back(kFillByte);
    return data;
}

Bytes encode(const Bytes& data) {
    if (data.empty()) throw std::invalid_argument("cannot BCH-encode empty data");
    Bytes padded = padToBlock(data);
    Bytes out;
    out.reserve(padded.size() / kInfoBytes * kBlockBytes);
    for (size_t i = 0; i < padded.size(); i += kInfoBytes) {
        out.insert(out.end(), padded.begin() + static_cast<std::ptrdiff_t>(i),
                   padded.begin() + static_cast<std::ptrdiff_t>(i + kInfoBytes));
        out.push_back(parityByte(&padded[i]));
    }
    return out;
}

DecodeResult decode(const Bytes& coded) {
    DecodeResult result;
    if (coded.empty() || coded.size() % kBlockBytes != 0) {
        result.error = "coded data is not a whole number of 8-byte codeblocks";
        return result;
    }

    const auto& table = singleErrorTable();
    for (size_t offset = 0; offset < coded.size(); offset += kBlockBytes) {
        uint8_t block[kBlockBytes];
        for (size_t i = 0; i < kBlockBytes; ++i) block[i] = coded[offset + i];

        uint8_t s = syndrome(block);
        if (s != 0) {
            int position = table[s];
            if (position < 0) {
                result.error = "uncorrectable error in codeblock " + std::to_string(offset / kBlockBytes + 1);
                return result;
            }
            flipBit(block, position);
            ++result.correctedBlocks;
        }
        result.data.insert(result.data.end(), block, block + kInfoBytes);
    }
    result.ok = true;
    return result;
}

}
