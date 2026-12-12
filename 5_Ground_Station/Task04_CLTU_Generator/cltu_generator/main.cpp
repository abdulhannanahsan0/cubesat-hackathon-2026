#include <algorithm>
#include <filesystem>
#include <iostream>
#include <stdexcept>

#include "file_io.h"
#include "report.h"
#include "settings.h"
#include "verify.h"

namespace {

struct InputClosed {};

const char* kUsage =
    "CCSDS TC CLTU generator\n"
    "\n"
    "Usage:\n"
    "  cltu_cli                          interactive mode (menu and prompts)\n"
    "  cltu_cli generate [options]       build a CLTU and write .bin, .hex and report files\n"
    "  cltu_cli decode <hex|file> [opts] decode a CLTU (BCH check, de-randomize, show fields)\n"
    "  cltu_cli verify <vector file>     compare generated output with reference vectors\n"
    "  cltu_cli options                  list every setting\n"
    "\n"
    "Options are written as --key value, --key=value, --flag or --no-flag.\n"
    "Settings can also be loaded with --config <file> (lines of 'key = value').\n"
    "Examples:\n"
    "  cltu_cli generate --apid 0x10 --svc 17 --sub 1 --scid 0x123 --vcid 1 --data \"01 02\"\n"
    "  cltu_cli generate --packet \"18 10 C0 00 00 06 20 11 01 00 00 88 37\" --no-randomize\n"
    "  cltu_cli generate --frame \"<transfer frame hex>\" --expect_cltu \"<reference CLTU hex>\"\n"
    "  cltu_cli decode cltu.hex --segment --fecf\n";

std::string prompt(const std::string& text) {
    std::cout << text << std::flush;
    std::string line;
    if (!std::getline(std::cin, line)) throw InputClosed{};
    return line;
}

void askKeys(Settings& settings, const std::vector<std::string>& keys) {
    for (const std::string& key : keys) {
        const Option* option = findOption(key);
        while (true) {
            std::string answer = prompt("  " + option->description + " [" + option->get(settings) + "]: ");
            if (trimText(answer).empty()) break;
            try {
                option->set(settings, answer);
                break;
            } catch (const std::exception& error) {
                std::cout << "  ! " << error.what() << "\n";
            }
        }
    }
}

void askRequired(Settings& settings, const std::string& key) {
    const Option* option = findOption(key);
    while (option->get(settings).empty()) {
        std::string answer = prompt("  " + option->description + ": ");
        try {
            option->set(settings, answer);
        } catch (const std::exception& error) {
            std::cout << "  ! " << error.what() << "\n";
        }
    }
}

void printWhereWritten(const Settings& settings, const std::vector<std::string>& suffixes) {
    std::cout << "\nFiles written to " << std::filesystem::current_path().string() << ":\n";
    for (const std::string& suffix : suffixes) std::cout << "  " << settings.outputPrefix << suffix << "\n";
}

int generate(const Settings& settings) {
    ChainOutput output = runChain(settings.chain);
    std::string report = buildReport(settings, output);
    std::cout << report;

    bool ok = writeBinaryFile(settings.outputPrefix + ".bin", output.cltu);
    ok = writeHexFile(settings.outputPrefix + ".hex", output.cltu) && ok;
    ok = writeTextFile(settings.outputPrefix + "_report.txt", report) && ok;
    if (!ok) std::cerr << "Error: could not write one or more output files\n";
    printWhereWritten(settings, {".bin", ".hex", "_report.txt"});
    return ok && reportChecksPassed(settings, output) ? 0 : 1;
}

int decode(const Settings& settings, const std::string& source) {
    Bytes cltu = loadBytes(source);
    std::string report = buildDecodeReport(settings, cltu);
    std::cout << report;
    bool ok = writeTextFile(settings.outputPrefix + "_decode_report.txt", report);
    printWhereWritten(settings, {"_decode_report.txt"});
    return ok && report.find("Decode FAILED") == std::string::npos ? 0 : 1;
}

int verifyFile(const std::string& path) {
    std::string content;
    if (!readTextFile(path, content)) {
        std::cerr << "Error: cannot read " << path << "\n";
        return 1;
    }
    std::istringstream stream(content);
    return runVectorStream(stream, std::cout) == 0 ? 0 : 1;
}

void listOptions() {
    for (const Option& option : settingOptions()) {
        std::cout << "  " << option.key;
        std::cout << std::string(option.key.size() < 18 ? 18 - option.key.size() : 1, ' ') << option.description << "\n";
    }
}

int interactiveGenerate() {
    Settings settings;
    std::cout << "\nInput type:\n  1) Build a PUS packet from fields\n  2) Paste a raw PUS packet\n  3) Paste a raw TC transfer frame\n";
    std::string choice = trimText(prompt("Choose 1-3 [1]: "));

    if (choice == "3") {
        askRequired(settings, "frame");
        askKeys(settings, {"segment", "fecf"});
    } else {
        if (choice == "2") {
            askRequired(settings, "packet");
            askKeys(settings, {"sidlen", "pec"});
        } else {
            std::cout << "\nPUS command packet:\n";
            askKeys(settings, {"apid", "pseq", "svc", "sub", "ack", "sid", "data"});
        }
        std::cout << "\nTC transfer frame:\n";
        askKeys(settings, {"scid", "vcid", "fseq", "bypass", "control", "segment", "segflags", "map", "fecf"});
    }
    std::cout << "\nChannel coding:\n";
    askKeys(settings, {"randomize", "fillfirst"});
    std::cout << "\nOutput:\n";
    askKeys(settings, {"out"});
    std::cout << "\n";
    return generate(settings);
}

int interactiveDecode() {
    Settings settings;
    std::string source = trimText(prompt("CLTU as hex text, or a .bin/.hex file path: "));
    std::cout << "\nDecoding settings:\n";
    askKeys(settings, {"randomize", "segment", "fecf", "sidlen", "pec", "out"});
    std::cout << "\n";
    return decode(settings, source);
}

int interactive() {
    std::cout << "CCSDS TC CLTU GENERATOR - OBDH Task 4\n";
    try {
        while (true) {
            std::cout << "\nMenu:\n  1) Generate a CLTU\n  2) Decode a CLTU\n  3) Verify against a vector file\n  4) Show all settings\n  5) Quit\n";
            std::string choice = trimText(prompt("Choose 1-5: "));
            try {
                if (choice == "1") {
                    interactiveGenerate();
                } else if (choice == "2") {
                    interactiveDecode();
                } else if (choice == "3") {
                    verifyFile(trimText(prompt("Vector file path: ")));
                } else if (choice == "4") {
                    listOptions();
                } else if (choice == "5") {
                    return 0;
                }
            } catch (const InputClosed&) {
                throw;
            } catch (const std::exception& error) {
                std::cout << "Error: " << error.what() << "\n";
            }
        }
    } catch (const InputClosed&) {
        return 0;
    }
}

}

int main(int argc, char** argv) {
    std::vector<std::string> args(argv + 1, argv + argc);
    try {
        if (args.empty()) return interactive();

        if (std::find(args.begin(), args.end(), "--help") != args.end() || args[0] == "help" || args[0] == "-h") {
            std::cout << kUsage;
            return 0;
        }

        std::string command = args[0];
        args.erase(args.begin());
        Settings settings;

        if (command == "generate") {
            parseOptions(settings, args);
            return generate(settings);
        }
        if (command == "decode") {
            std::vector<std::string> positional = parseOptions(settings, args);
            if (positional.empty()) throw std::invalid_argument("decode needs a CLTU as hex text or a file path");
            return decode(settings, positional[0]);
        }
        if (command == "verify") {
            std::vector<std::string> positional = parseOptions(settings, args);
            if (positional.empty()) throw std::invalid_argument("verify needs a vector file path");
            return verifyFile(positional[0]);
        }
        if (command == "options") {
            listOptions();
            return 0;
        }
        std::cerr << "Unknown command '" << command << "'\n\n" << kUsage;
        return 1;
    } catch (const std::exception& error) {
        std::cerr << "Error: " << error.what() << "\n";
        return 1;
    }
}
