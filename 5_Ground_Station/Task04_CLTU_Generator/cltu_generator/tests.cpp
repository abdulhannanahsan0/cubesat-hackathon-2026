#include <cstdio>
#include <string>

#include "bch.h"
#include "bytes.h"
#include "chain.h"
#include "crc16.h"
#include "inspect.h"
#include "randomizer.h"
#include "report.h"
#include "settings.h"
#include "verify.h"
#include <sstream>

namespace {

int failures = 0;

void check(bool condition, const std::string& name) {
    std::printf("%s  %s\n", condition ? "PASS" : "FAIL", name.c_str());
    if (!condition) ++failures;
}

void testCrc() {
    Bytes text{'1', '2', '3', '4', '5', '6', '7', '8', '9'};
    check(crc16(text) == 0x29B1, "CRC-16 of \"123456789\" is 0x29B1");
}

void testParity() {
    struct Case {
        Bytes block;
        uint8_t expected;
    };
    const Case cases[] = {
        {{0, 0, 0, 0, 0, 0, 0x01}, 0x74},
        {{0, 0, 0, 0, 0, 0, 0x02}, 0x60},
        {{0x1A, 0x2B, 0x3C, 0x4D, 0x5E, 0x6F, 0x70}, 0xA0},
        {{0x81, 0x92, 0xA3, 0x55, 0x55, 0x55, 0x55}, 0x6A},
    };
    for (const Case& c : cases) {
        check(bch::parityByte(c.block.data()) == c.expected,
              "BCH parity of " + bytes::toHex(c.block) + " is " + bytes::toHex({c.expected}));
    }
}

void testRandomizer() {
    Bytes expected{0xFF, 0x39, 0x9E, 0x5A, 0x68, 0xE9, 0x06, 0xF5};   /* CCSDS 231.0-B-4 TC randomizer */
    check(randomizerSequence(8) == expected, "TC randomizer sequence starts FF 39 9E 5A 68 E9 06 F5");
    Bytes data{1, 2, 3, 4, 5, 6, 7, 8, 9, 10};
    check(randomize(randomize(data)) == data, "randomizing twice restores the data");
}

void testFrameHeader() {
    TcFrameConfig config;
    config.bypass = true;
    config.spacecraftId = 0x123;
    config.virtualChannelId = 5;
    config.sequenceNumber = 7;
    config.useSegmentHeader = false;
    config.useFecf = false;
    Bytes frame = buildTcFrame(config, {0xAA, 0xBB, 0xCC});
    Bytes expected{0x21, 0x23, 0x14, 0x07, 0x07, 0xAA, 0xBB, 0xCC};
    check(frame == expected, "TC frame header packing: " + bytes::toHex(frame));
}

void testFecf() {
    TcFrameConfig config;
    Bytes frame = buildTcFrame(config, {1, 2, 3, 4});
    check(checkFecf(frame), "FECF is valid on a generated frame");
    frame[6] ^= 0x01;
    check(!checkFecf(frame), "FECF detects a corrupted frame");
}

void testPusPacket() {
    PusTcConfig config;
    Bytes packet = buildPusTcPacket(config, {});
    Bytes header{0x18, 0x10, 0xC0, 0x00, 0x00, 0x06, 0x20, 0x11, 0x01, 0x00, 0x00};
    check(Bytes(packet.begin(), packet.begin() + 11) == header, "PUS packet headers: " + bytes::toHex(packet));
    check(crc16(packet) == 0, "PUS packet error control is valid");
}

void testKnownCltu() {
    Bytes frame{0x1A, 0x2B, 0x3C, 0x4D, 0x5E, 0x6F, 0x70, 0x81, 0x92, 0xA3};
    CltuOptions options;
    options.randomize = false;
    Bytes cltu = buildCltu(frame, options).cltu;
    Bytes expected = bytes::fromHex("EB901A2B3C4D5E6F70A08192A3555555556AC5C5C5C5C5C5C579");
    check(cltu == expected, "worked-example CLTU without randomization");
}

void testRoundTrips() {
    bool allPass = true;
    for (bool randomizeOn : {false, true}) {
        for (bool fillBefore : {false, true}) {
            for (size_t length = 0; length <= 40; ++length) {
                ChainInput input;
                input.applicationData = Bytes(length, 0);
                for (size_t i = 0; i < length; ++i) input.applicationData[i] = static_cast<uint8_t>(i * 7 + 3);
                input.cltu.randomize = randomizeOn;
                input.cltu.fillBeforeRandomization = fillBefore;

                ChainOutput output = runChain(input);
                CltuDecodeResult decoded = decodeCltu(output.cltu, input.cltu);
                if (!decoded.ok || trimToFrame(decoded.data) != output.tcFrame || decoded.correctedBlocks != 0) {
                    allPass = false;
                }
            }
        }
    }
    check(allPass, "round trip for 0 to 40 data bytes, all option combinations");
}

void testSingleBitErrors() {
    ChainInput input;
    input.applicationData = {0x10, 0x20, 0x30, 0x40, 0x50, 0x60, 0x70, 0x80, 0x90};
    ChainOutput output = runChain(input);

    size_t codedStart = kCltuStartSequence.size();
    size_t codedEnd = output.cltu.size() - kCltuTailSequence.size();

    int tested = 0;
    bool allCorrected = true;
    for (size_t index = codedStart; index < codedEnd; ++index) {
        for (int bit = 0; bit < 8; ++bit) {
            Bytes damaged = output.cltu;
            damaged[index] ^= static_cast<uint8_t>(1 << bit);
            CltuDecodeResult decoded = decodeCltu(damaged, input.cltu);
            ++tested;
            if (!decoded.ok || trimToFrame(decoded.data) != output.tcFrame) allCorrected = false;
        }
    }
    check(allCorrected, "every single-bit error is corrected (" + std::to_string(tested) + " cases)");
}


void testSettings() {
    Settings s;
    applySetting(s, "apid", "0x2A");
    applySetting(s, "scid", "291");
    applySetting(s, "bypass", "true");
    applySetting(s, "data", "DE AD BE EF");
    check(s.chain.pus.apid == 0x2A && s.chain.frame.spacecraftId == 291 && s.chain.frame.bypass &&
              s.chain.applicationData == Bytes({0xDE, 0xAD, 0xBE, 0xEF}),
          "settings parse hex, decimal, boolean and byte values");

    bool rejected = false;
    try {
        applySetting(s, "scid", "2000");
    } catch (const std::exception&) {
        rejected = true;
    }
    check(rejected, "settings reject an out-of-range SCID");

    rejected = false;
    try {
        applySetting(s, "nonsense", "1");
    } catch (const std::exception&) {
        rejected = true;
    }
    check(rejected, "settings reject an unknown key");

    Settings args;
    std::vector<std::string> positional =
        parseOptions(args, {"--vcid", "9", "--no-fecf", "--randomize", "--svc=8", "file.hex"});
    check(args.chain.frame.virtualChannelId == 9 && !args.chain.frame.useFecf && args.chain.cltu.randomize &&
              args.chain.pus.serviceType == 8 && positional == std::vector<std::string>{"file.hex"},
          "command-line options: value, --no-flag, --flag, --key=value, positional");
}

void testRawInputs() {
    Settings s;
    applySetting(s, "frame", "1A 2B 3C 4D 5E 6F 70 81 92 A3");
    applySetting(s, "randomize", "false");
    ChainOutput output = runChain(s.chain);
    check(bytes::toHex(output.cltu) == "EB 90 1A 2B 3C 4D 5E 6F 70 A0 81 92 A3 55 55 55 55 6A C5 C5 C5 C5 C5 C5 C5 79",
          "raw frame input produces the worked-example CLTU");

    Settings packet;
    applySetting(packet, "packet", "AA BB CC");
    applySetting(packet, "segment", "false");
    applySetting(packet, "fecf", "false");
    ChainOutput fromPacket = runChain(packet.chain);
    check(fromPacket.pusPacket == Bytes({0xAA, 0xBB, 0xCC}) && fromPacket.tcFrame.size() == 8,
          "raw PUS packet input is wrapped into a TC frame");
}

void testDescriptions() {
    ChainInput input;
    input.applicationData = {1, 2, 3};
    ChainOutput output = runChain(input);
    Description packet = describePusPacket(output.pusPacket, 2, true);
    Description frame = describeTcFrame(output.tcFrame, true, true);
    Description cltu = describeCltu(output.cltu);
    check(packet.warnings.empty() && frame.warnings.empty() && cltu.warnings.empty(),
          "field descriptions of a generated chain have no warnings");

    Bytes damaged = output.tcFrame;
    damaged.back() ^= 0xFF;
    check(!describeTcFrame(damaged, true, true).warnings.empty(), "description flags an invalid FECF");
}

void testVectorFile() {
    std::istringstream good(
        "[ok]\nframe = 00 00 00 00 00 00 00\nrandomize = true\nexpect_randomized = FF 39 9E 5A 68 E9 06\n"
        "[bad]\nframe = 00 00 00 00 00 00 00\nrandomize = true\nexpect_randomized = FF 39 9E 5A 68 E9 07\n");
    std::ostringstream log;
    check(runVectorStream(good, log) == 1, "vector runner passes a correct vector and fails a wrong one");

    Settings s;
    applySetting(s, "data", "01 02 03");
    ChainOutput output = runChain(s.chain);
    applySetting(s, "expect_cltu", bytes::toHex(output.cltu));
    check(reportChecksPassed(s, output), "report checks pass when the expected CLTU matches");
    std::string report = buildReport(s, output);
    check(report.find("STAGE 5 - FINAL CLTU") != std::string::npos && report.find("Reference check cltu: PASS") != std::string::npos,
          "report lists all stages and the reference check");

    Settings decodeSettings;
    std::string decoded = buildDecodeReport(decodeSettings, output.cltu);
    check(decoded.find("0 codeblock(s) corrected") != std::string::npos, "decode report decodes a generated CLTU");
}

void testBadCltu() {
    ChainInput input;
    ChainOutput output = runChain(input);
    Bytes noStart = output.cltu;
    noStart[0] = 0x00;
    check(!decodeCltu(noStart, input.cltu).ok, "decoder rejects a missing start sequence");
    Bytes noTail = output.cltu;
    noTail.back() = 0x00;
    check(!decodeCltu(noTail, input.cltu).ok, "decoder rejects a missing tail sequence");
}

}

int main() {
    testCrc();
    testParity();
    testRandomizer();
    testFrameHeader();
    testFecf();
    testPusPacket();
    testKnownCltu();
    testRoundTrips();
    testSingleBitErrors();
    testBadCltu();
    testSettings();
    testRawInputs();
    testDescriptions();
    testVectorFile();
    std::printf("\n%s (%d failure%s)\n", failures == 0 ? "ALL TESTS PASSED" : "SOME TESTS FAILED", failures,
                failures == 1 ? "" : "s");
    return failures;
}
