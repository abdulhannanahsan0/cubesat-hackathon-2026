#pragma once
#include <string>

#include "chain.h"
#include "settings.h"

std::string buildReport(const Settings& settings, const ChainOutput& output);
std::string buildDecodeReport(const Settings& settings, const Bytes& cltu);
bool reportChecksPassed(const Settings& settings, const ChainOutput& output);
