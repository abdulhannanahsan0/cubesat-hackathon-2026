#pragma once
#include <cstddef>
#include <cstdint>

#include "bytes.h"

uint16_t crc16(const uint8_t* data, size_t size);
uint16_t crc16(const Bytes& data);
