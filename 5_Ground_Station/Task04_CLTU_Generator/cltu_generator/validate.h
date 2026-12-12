#pragma once
#include <stdexcept>
#include <string>

inline void requireAtMost(unsigned value, unsigned limit, const char* field) {
    if (value > limit) {
        throw std::invalid_argument(std::string(field) + " is out of range (maximum " +
                                    std::to_string(limit) + ")");
    }
}
