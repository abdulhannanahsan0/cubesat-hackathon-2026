#include "file_io.h"

#include <algorithm>
#include <cctype>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <stdexcept>

bool writeBinaryFile(const std::string& path, const Bytes& data) {
    std::ofstream file(path, std::ios::binary);
    if (!file) return false;
    file.write(reinterpret_cast<const char*>(data.data()), static_cast<std::streamsize>(data.size()));
    return static_cast<bool>(file);
}

bool writeHexFile(const std::string& path, const Bytes& data) {
    std::ofstream file(path);
    if (!file) return false;
    constexpr size_t bytesPerLine = 16;
    for (size_t i = 0; i < data.size(); i += bytesPerLine) {
        size_t end = std::min(i + bytesPerLine, data.size());
        Bytes line(data.begin() + static_cast<std::ptrdiff_t>(i), data.begin() + static_cast<std::ptrdiff_t>(end));
        file << bytes::toHex(line) << '\n';
    }
    return static_cast<bool>(file);
}

bool writeTextFile(const std::string& path, const std::string& text) {
    std::ofstream file(path);
    if (!file) return false;
    file << text;
    return static_cast<bool>(file);
}

bool readBinaryFile(const std::string& path, Bytes& out) {
    std::ifstream file(path, std::ios::binary);
    if (!file) return false;
    out.assign(std::istreambuf_iterator<char>(file), std::istreambuf_iterator<char>());
    return true;
}

bool readTextFile(const std::string& path, std::string& out) {
    std::ifstream file(path);
    if (!file) return false;
    out.assign(std::istreambuf_iterator<char>(file), std::istreambuf_iterator<char>());
    return true;
}

Bytes loadBytes(const std::string& hexOrPath) {
    namespace fs = std::filesystem;
    std::error_code error;
    if (fs::is_regular_file(hexOrPath, error)) {
        std::string extension = fs::path(hexOrPath).extension().string();
        std::transform(extension.begin(), extension.end(), extension.begin(),
                       [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
        if (extension == ".hex" || extension == ".txt") {
            std::string text;
            if (!readTextFile(hexOrPath, text)) throw std::runtime_error("cannot read " + hexOrPath);
            return bytes::fromHex(text);
        }
        Bytes data;
        if (!readBinaryFile(hexOrPath, data)) throw std::runtime_error("cannot read " + hexOrPath);
        return data;
    }
    return bytes::fromHex(hexOrPath);
}
