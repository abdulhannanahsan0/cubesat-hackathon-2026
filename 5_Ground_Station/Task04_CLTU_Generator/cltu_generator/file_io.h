#pragma once
#include <string>

#include "bytes.h"

bool writeBinaryFile(const std::string& path, const Bytes& data);
bool writeHexFile(const std::string& path, const Bytes& data);
bool writeTextFile(const std::string& path, const std::string& text);
bool readBinaryFile(const std::string& path, Bytes& out);
bool readTextFile(const std::string& path, std::string& out);
Bytes loadBytes(const std::string& hexOrPath);
