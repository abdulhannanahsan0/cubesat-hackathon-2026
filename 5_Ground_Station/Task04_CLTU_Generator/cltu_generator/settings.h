#pragma once
#include <functional>
#include <istream>
#include <map>
#include <string>
#include <vector>

#include "chain.h"

struct Settings {
    ChainInput chain;
    std::string outputPrefix = "cltu";
    bool showBinary = true;
    std::map<std::string, Bytes> expected;
};

struct Option {
    std::string key;
    std::string description;
    bool isBool;
    std::function<void(Settings&, const std::string&)> set;
    std::function<std::string(const Settings&)> get;
};

const std::vector<Option>& settingOptions();
const Option* findOption(const std::string& key);
void applySetting(Settings& settings, const std::string& key, const std::string& value);
std::string getSetting(const Settings& settings, const std::string& key);
bool applyConfigLine(Settings& settings, const std::string& line);
void loadConfigStream(Settings& settings, std::istream& in);
std::vector<std::string> parseOptions(Settings& settings, const std::vector<std::string>& args);
std::string trimText(const std::string& text);
