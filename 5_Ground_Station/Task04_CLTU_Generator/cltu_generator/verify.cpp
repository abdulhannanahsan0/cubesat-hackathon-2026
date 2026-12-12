#include "verify.h"

#include "settings.h"

namespace {

const Bytes* stageBytes(const ChainOutput& output, const std::string& stage) {
    if (stage == "packet") return &output.pusPacket;
    if (stage == "frame") return &output.tcFrame;
    if (stage == "randomized") return &output.randomizedFrame;
    if (stage == "coded") return &output.codedData;
    if (stage == "cltu") return &output.cltu;
    return nullptr;
}

std::string compareBytes(const Bytes& actual, const Bytes& expected) {
    size_t common = std::min(actual.size(), expected.size());
    for (size_t i = 0; i < common; ++i) {
        if (actual[i] != expected[i]) {
            return "first difference at byte " + std::to_string(i) + ": got " + bytes::toHex({actual[i]}) +
                   ", expected " + bytes::toHex({expected[i]});
        }
    }
    if (actual.size() != expected.size()) {
        return "length " + std::to_string(actual.size()) + " bytes, expected " + std::to_string(expected.size());
    }
    return "";
}

}

std::vector<Check> checkExpectations(const std::map<std::string, Bytes>& expected, const ChainOutput& output) {
    std::vector<Check> checks;
    for (const auto& entry : expected) {
        const Bytes* actual = stageBytes(output, entry.first);
        if (!actual) {
            checks.push_back({entry.first, false, "unknown stage"});
            continue;
        }
        std::string difference = compareBytes(*actual, entry.second);
        checks.push_back({entry.first, difference.empty(), difference});
    }
    return checks;
}

int runVectorStream(std::istream& in, std::ostream& log) {
    struct Pending {
        bool open = false;
        std::string name;
        Settings settings;
        std::string error;
    };

    Pending current;
    int total = 0;
    int failed = 0;

    auto finish = [&]() {
        if (!current.open) return;
        ++total;
        bool ok = false;
        std::string detail = current.error;
        if (detail.empty() && current.settings.expected.empty()) detail = "no expect_* values given";
        if (detail.empty()) {
            try {
                ChainOutput output = runChain(current.settings.chain);
                ok = true;
                for (const Check& check : checkExpectations(current.settings.expected, output)) {
                    if (!check.passed) {
                        ok = false;
                        detail += check.stage + ": " + check.detail + "; ";
                    }
                }
            } catch (const std::exception& error) {
                detail = error.what();
            }
        }
        log << (ok ? "PASS  " : "FAIL  ") << current.name << "\n";
        if (!ok) {
            log << "      " << detail << "\n";
            ++failed;
        }
        current = Pending{};
    };

    std::string line;
    int lineNumber = 0;
    while (std::getline(in, line)) {
        ++lineNumber;
        std::string trimmed = trimText(line);
        if (trimmed.empty() || trimmed[0] == '#') continue;
        if (trimmed.front() == '[' && trimmed.back() == ']') {
            finish();
            current.open = true;
            current.name = trimText(trimmed.substr(1, trimmed.size() - 2));
            continue;
        }
        if (!current.open) {
            current.open = true;
            current.name = "vector at line " + std::to_string(lineNumber);
        }
        if (!current.error.empty()) continue;
        try {
            applyConfigLine(current.settings, line);
        } catch (const std::exception& error) {
            current.error = "line " + std::to_string(lineNumber) + ": " + error.what();
        }
    }
    finish();

    if (total == 0) {
        log << "No vectors found in the file.\n";
        return 1;
    }
    log << "\n" << (total - failed) << " of " << total << " vectors passed\n";
    return failed;
}
