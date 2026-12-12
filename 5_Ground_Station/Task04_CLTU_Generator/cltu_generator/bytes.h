#pragma once
#include <cstdint>
#include <string>
#include <vector>

using Bytes = std::vector<uint8_t>;

namespace bytes {

std::string toHex(const Bytes& data, bool spaced = true);
std::string toBinary(const Bytes& data, bool spaced = true);
Bytes fromHex(const std::string& text);

}
