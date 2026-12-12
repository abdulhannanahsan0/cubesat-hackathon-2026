#include "bytes.h"

#include <cctype>
#include <stdexcept>

namespace bytes {

std::string toHex(const Bytes& data, bool spaced) {
    static const char digits[] = "0123456789ABCDEF";
    std::string out;
    out.reserve(data.size() * 3);
    for (size_t i = 0; i < data.size(); ++i) {
        if (spaced && i > 0) out += ' ';
        out += digits[data[i] >> 4];
        out += digits[data[i] & 0x0F];
    }
    return out;
}

std::string toBinary(const Bytes& data, bool spaced) {
    std::string out;
    out.reserve(data.size() * 9);
    for (size_t i = 0; i < data.size(); ++i) {
        if (spaced && i > 0) out += ' ';
        for (int bit = 7; bit >= 0; --bit) {
            out += ((data[i] >> bit) & 1) ? '1' : '0';
        }
    }
    return out;
}

Bytes fromHex(const std::string& text) {
    std::string digits;
    for (char c : text) {
        if (std::isspace(static_cast<unsigned char>(c)) || c == ',') continue;
        digits += c;
    }
    if (digits.size() >= 2 && digits[0] == '0' && (digits[1] == 'x' || digits[1] == 'X')) {
        digits.erase(0, 2);
    }
    if (digits.size() % 2 != 0) {
        throw std::invalid_argument("hex input must contain an even number of digits");
    }

    Bytes out;
    out.reserve(digits.size() / 2);
    for (size_t i = 0; i < digits.size(); i += 2) {
        if (!std::isxdigit(static_cast<unsigned char>(digits[i])) ||
            !std::isxdigit(static_cast<unsigned char>(digits[i + 1]))) {
            throw std::invalid_argument("hex input contains a non-hex character");
        }
        out.push_back(static_cast<uint8_t>(std::stoi(digits.substr(i, 2), nullptr, 16)));
    }
    return out;
}

}
