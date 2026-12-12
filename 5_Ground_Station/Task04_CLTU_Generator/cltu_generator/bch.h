#pragma once
#include <string>

#include "bytes.h"

namespace bch {

constexpr size_t kInfoBytes = 7;
constexpr size_t kBlockBytes = 8;
constexpr uint8_t kFillByte = 0x55;

struct DecodeResult {
    bool ok = false;
    int correctedBlocks = 0;
    Bytes data;
    std::string error;
};

uint8_t parityByte(const uint8_t* block);
uint8_t syndrome(const uint8_t* codeblock);
Bytes padToBlock(Bytes data);
Bytes encode(const Bytes& data);
DecodeResult decode(const Bytes& coded);

}
