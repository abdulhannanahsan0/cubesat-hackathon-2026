#include "settings.h"

#include <algorithm>
#include <cctype>
#include <sstream>
#include <stdexcept>

#include "file_io.h"

std::string trimText(const std::string& text) {
    size_t start = 0;
    size_t end = text.size();
    while (start < end && std::isspace(static_cast<unsigned char>(text[start]))) ++start;
    while (end > start && std::isspace(static_cast<unsigned char>(text[end - 1]))) --end;
    return text.substr(start, end - start);
}

namespace {

std::string lowerText(std::string text) {
    std::transform(text.begin(), text.end(), text.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    return text;
}

unsigned long long parseNumber(const std::string& key, const std::string& text, unsigned max) {
    std::string t = trimText(text);
    if (t.empty() || t[0] == '-' || t[0] == '+') {
        throw std::invalid_argument(key + " needs a non-negative whole number");
    }
    int base = 10;
    size_t start = 0;
    if (t.size() > 2 && t[0] == '0' && (t[1] == 'x' || t[1] == 'X')) {
        base = 16;
        start = 2;
    }
    size_t used = 0;
    unsigned long long value = 0;
    try {
        value = std::stoull(t.substr(start), &used, base);
    } catch (...) {
        throw std::invalid_argument(key + ": '" + t + "' is not a valid number");
    }
    if (used != t.size() - start) throw std::invalid_argument(key + ": '" + t + "' is not a valid number");
    if (value > max) throw std::invalid_argument(key + " must be between 0 and " + std::to_string(max));
    return value;
}

bool parseBool(const std::string& key, const std::string& text) {
    std::string t = lowerText(trimText(text));
    if (t == "1" || t == "true" || t == "yes" || t == "on") return true;
    if (t == "0" || t == "false" || t == "no" || t == "off") return false;
    throw std::invalid_argument(key + " must be true or false");
}

template <typename T, typename Ref>
Option numeric(const std::string& key, const std::string& description, Ref ref, unsigned max) {
    return Option{key, description, false,
                  [key, ref, max](Settings& s, const std::string& v) {
                      ref(s) = static_cast<T>(parseNumber(key, v, max));
                  },
                  [ref](const Settings& s) {
                      return std::to_string(static_cast<unsigned>(ref(const_cast<Settings&>(s))));
                  }};
}

template <typename Ref>
Option boolean(const std::string& key, const std::string& description, Ref ref) {
    return Option{key, description, true,
                  [key, ref](Settings& s, const std::string& v) { ref(s) = parseBool(key, v); },
                  [ref](const Settings& s) { return std::string(ref(const_cast<Settings&>(s)) ? "true" : "false"); }};
}

template <typename Ref>
Option hexBytes(const std::string& key, const std::string& description, Ref ref) {
    return Option{key, description, false,
                  [ref](Settings& s, const std::string& v) { ref(s) = bytes::fromHex(v); },
                  [ref](const Settings& s) { return bytes::toHex(ref(const_cast<Settings&>(s))); }};
}

template <typename Ref>
Option optionalHex(const std::string& key, const std::string& description, Ref ref) {
    return Option{key, description, false,
                  [ref](Settings& s, const std::string& v) {
                      if (trimText(v).empty()) {
                          ref(s).reset();
                      } else {
                          ref(s) = bytes::fromHex(v);
                      }
                  },
                  [ref](const Settings& s) {
                      const auto& value = ref(const_cast<Settings&>(s));
                      return value ? bytes::toHex(*value) : std::string();
                  }};
}

Option expectation(const std::string& key, const std::string& stage, const std::string& description) {
    return Option{key, description, false,
                  [stage](Settings& s, const std::string& v) {
                      if (trimText(v).empty()) {
                          s.expected.erase(stage);
                      } else {
                          s.expected[stage] = bytes::fromHex(v);
                      }
                  },
                  [stage](const Settings& s) {
                      auto found = s.expected.find(stage);
                      return found == s.expected.end() ? std::string() : bytes::toHex(found->second);
                  }};
}

Option text(const std::string& key, const std::string& description, std::string Settings::*member) {
    return Option{key, description, false, [member](Settings& s, const std::string& v) { s.*member = trimText(v); },
                  [member](const Settings& s) { return s.*member; }};
}

}

const std::vector<Option>& settingOptions() {
    static const std::vector<Option> options = {
        numeric<uint16_t>("apid", "PUS packet APID (11 bit)", [](Settings& s) -> uint16_t& { return s.chain.pus.apid; }, 0x7FF),
        numeric<uint16_t>("pseq", "PUS packet sequence count (14 bit)", [](Settings& s) -> uint16_t& { return s.chain.pus.sequenceCount; }, 0x3FFF),
        numeric<uint8_t>("pseqflags", "PUS packet sequence flags (2 bit, 3 = unsegmented)", [](Settings& s) -> uint8_t& { return s.chain.pus.sequenceFlags; }, 3),
        numeric<uint8_t>("svc", "PUS service type", [](Settings& s) -> uint8_t& { return s.chain.pus.serviceType; }, 255),
        numeric<uint8_t>("sub", "PUS message subtype", [](Settings& s) -> uint8_t& { return s.chain.pus.messageSubtype; }, 255),
        numeric<uint8_t>("ack", "PUS acknowledgement flags (4 bit)", [](Settings& s) -> uint8_t& { return s.chain.pus.acknowledgementFlags; }, 15),
        numeric<uint16_t>("sid", "PUS source ID", [](Settings& s) -> uint16_t& { return s.chain.pus.sourceId; }, 0xFFFF),
        numeric<int>("sidlen", "PUS source ID size in bytes (0, 1 or 2)", [](Settings& s) -> int& { return s.chain.pus.sourceIdBytes; }, 2),
        numeric<uint8_t>("pusver", "PUS version number (4 bit)", [](Settings& s) -> uint8_t& { return s.chain.pus.pusVersion; }, 15),
        boolean("pec", "Packet error control (CRC) in PUS packet", [](Settings& s) -> bool& { return s.chain.pus.includePacketErrorControl; }),
        hexBytes("data", "PUS application data (hex bytes)", [](Settings& s) -> Bytes& { return s.chain.applicationData; }),
        optionalHex("packet", "Raw PUS packet (hex) - used instead of the fields above", [](Settings& s) -> std::optional<Bytes>& { return s.chain.rawPacket; }),

        numeric<uint8_t>("tfver", "TC frame version number (2 bit)", [](Settings& s) -> uint8_t& { return s.chain.frame.versionNumber; }, 3),
        numeric<uint16_t>("scid", "Spacecraft ID (10 bit)", [](Settings& s) -> uint16_t& { return s.chain.frame.spacecraftId; }, 0x3FF),
        numeric<uint8_t>("vcid", "Virtual channel ID (6 bit)", [](Settings& s) -> uint8_t& { return s.chain.frame.virtualChannelId; }, 0x3F),
        numeric<uint8_t>("fseq", "Transfer frame sequence number", [](Settings& s) -> uint8_t& { return s.chain.frame.sequenceNumber; }, 255),
        boolean("bypass", "Bypass flag (true = Type-B / BD frame)", [](Settings& s) -> bool& { return s.chain.frame.bypass; }),
        boolean("control", "Control command flag (true = Type-C)", [](Settings& s) -> bool& { return s.chain.frame.controlCommand; }),
        boolean("segment", "Include segment header", [](Settings& s) -> bool& { return s.chain.frame.useSegmentHeader; }),
        numeric<uint8_t>("segflags", "Segment sequence flags (2 bit, 3 = unsegmented)", [](Settings& s) -> uint8_t& { return s.chain.frame.segmentSequenceFlags; }, 3),
        numeric<uint8_t>("map", "MAP ID (6 bit)", [](Settings& s) -> uint8_t& { return s.chain.frame.mapId; }, 0x3F),
        boolean("fecf", "Frame error control field (CRC-16)", [](Settings& s) -> bool& { return s.chain.frame.useFecf; }),
        optionalHex("frame", "Raw TC transfer frame (hex) - skips PUS and frame building", [](Settings& s) -> std::optional<Bytes>& { return s.chain.rawFrame; }),

        boolean("randomize", "Apply CCSDS randomization", [](Settings& s) -> bool& { return s.chain.cltu.randomize; }),
        boolean("fillfirst", "Add fill bytes before randomization", [](Settings& s) -> bool& { return s.chain.cltu.fillBeforeRandomization; }),

        text("out", "Output file prefix", &Settings::outputPrefix),
        Option{"binary", "Show binary view in console output", true,
               [](Settings& s, const std::string& v) { s.showBinary = parseBool("binary", v); },
               [](const Settings& s) { return std::string(s.showBinary ? "true" : "false"); }},

        expectation("expect_packet", "packet", "Expected PUS packet (hex), for verification"),
        expectation("expect_frame", "frame", "Expected TC frame (hex), for verification"),
        expectation("expect_randomized", "randomized", "Expected randomized data (hex), for verification"),
        expectation("expect_coded", "coded", "Expected channel-coded data (hex), for verification"),
        expectation("expect_cltu", "cltu", "Expected CLTU (hex), for verification"),
    };
    return options;
}

const Option* findOption(const std::string& key) {
    for (const Option& option : settingOptions()) {
        if (option.key == key) return &option;
    }
    return nullptr;
}

void applySetting(Settings& settings, const std::string& key, const std::string& value) {
    const Option* option = findOption(key);
    if (!option) throw std::invalid_argument("unknown setting '" + key + "'");
    option->set(settings, value);
}

std::string getSetting(const Settings& settings, const std::string& key) {
    const Option* option = findOption(key);
    if (!option) throw std::invalid_argument("unknown setting '" + key + "'");
    return option->get(settings);
}

bool applyConfigLine(Settings& settings, const std::string& line) {
    std::string content = line.substr(0, line.find('#'));
    content = trimText(content);
    if (content.empty()) return false;
    size_t equals = content.find('=');
    if (equals == std::string::npos) throw std::invalid_argument("expected 'key = value' but found '" + content + "'");
    applySetting(settings, lowerText(trimText(content.substr(0, equals))), trimText(content.substr(equals + 1)));
    return true;
}

void loadConfigStream(Settings& settings, std::istream& in) {
    std::string line;
    int number = 0;
    while (std::getline(in, line)) {
        ++number;
        try {
            applyConfigLine(settings, line);
        } catch (const std::exception& error) {
            throw std::invalid_argument("config line " + std::to_string(number) + ": " + error.what());
        }
    }
}

std::vector<std::string> parseOptions(Settings& settings, const std::vector<std::string>& args) {
    std::vector<std::string> positional;
    for (size_t i = 0; i < args.size(); ++i) {
        const std::string& arg = args[i];
        if (arg.rfind("--", 0) != 0) {
            positional.push_back(arg);
            continue;
        }
        std::string name = arg.substr(2);
        std::string value;
        bool hasValue = false;
        size_t equals = name.find('=');
        if (equals != std::string::npos) {
            value = name.substr(equals + 1);
            name = name.substr(0, equals);
            hasValue = true;
        }

        if (name == "config") {
            if (!hasValue) {
                if (i + 1 >= args.size()) throw std::invalid_argument("--config needs a file name");
                value = args[++i];
            }
            std::string content;
            if (!readTextFile(value, content)) throw std::invalid_argument("cannot read config file " + value);
            std::istringstream stream(content);
            loadConfigStream(settings, stream);
            continue;
        }

        const Option* option = findOption(name);
        if (!hasValue && !option && name.rfind("no-", 0) == 0) {
            const Option* negated = findOption(name.substr(3));
            if (negated && negated->isBool) {
                negated->set(settings, "false");
                continue;
            }
        }
        if (!option) throw std::invalid_argument("unknown option --" + name);
        if (!hasValue) {
            if (option->isBool) {
                value = "true";
            } else {
                if (i + 1 >= args.size()) throw std::invalid_argument("--" + name + " needs a value");
                value = args[++i];
            }
        }
        option->set(settings, value);
    }
    return positional;
}
