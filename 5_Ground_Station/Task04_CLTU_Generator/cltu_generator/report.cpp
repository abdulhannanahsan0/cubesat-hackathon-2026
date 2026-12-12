#include "report.h"

#include <algorithm>
#include <sstream>

#include "inspect.h"
#include "verify.h"

namespace {

std::string banner(const std::string& title) {
    std::string line(64, '=');
    return line + "\n" + title + "\n" + line + "\n";
}

bool isDisplayedParameter(const std::string& key) {
    return key != "packet" && key != "frame" && key.rfind("expect_", 0) != 0;
}

Bytes slice(const Bytes& data, size_t from, size_t to) {
    return Bytes(data.begin() + static_cast<std::ptrdiff_t>(from), data.begin() + static_cast<std::ptrdiff_t>(to));
}

}

bool reportChecksPassed(const Settings& settings, const ChainOutput& output) {
    CltuDecodeResult back = decodeCltu(output.cltu, settings.chain.cltu);
    bool roundTrip = back.ok && back.data.size() >= output.tcFrame.size() &&
                     std::equal(output.tcFrame.begin(), output.tcFrame.end(), back.data.begin());
    if (!roundTrip) return false;
    for (const Check& check : checkExpectations(settings.expected, output)) {
        if (!check.passed) return false;
    }
    return true;
}

std::string buildReport(const Settings& s, const ChainOutput& out) {
    const ChainInput& in = s.chain;
    std::ostringstream r;

    r << banner("CCSDS TC CLTU GENERATOR - PROCESSING REPORT");
    std::string source = in.rawFrame ? "raw TC transfer frame" : in.rawPacket ? "raw PUS packet" : "PUS packet built from fields";
    r << "Input source: " << source << "\n\nParameters:\n";
    for (const Option& option : settingOptions()) {
        if (isDisplayedParameter(option.key)) r << "  " << option.key << " = " << option.get(s) << "\n";
    }

    r << "\n" << banner("STAGE 1 - PUS COMMAND PACKET");
    if (in.rawFrame) {
        r << "(not used: the input was a raw TC transfer frame)\n";
    } else {
        r << formatStage("PUS command packet", out.pusPacket, s.showBinary);
        r << formatDescription(describePusPacket(out.pusPacket, in.pus.sourceIdBytes, in.pus.includePacketErrorControl));
    }

    r << "\n" << banner("STAGE 2 - TC TRANSFER FRAME (WITH FRAME ERROR CONTROL FIELD)");
    r << formatStage("TC transfer frame", out.tcFrame, s.showBinary);
    r << formatDescription(describeTcFrame(out.tcFrame, in.frame.useSegmentHeader, in.frame.useFecf));

    r << "\n" << banner(std::string("STAGE 3 - RANDOMIZED DATA") + (in.cltu.randomize ? "" : " (randomization disabled)"));
    r << formatStage("Randomized data", out.randomizedFrame, s.showBinary);

    r << "\n" << banner("STAGE 4 - CHANNEL-CODED DATA (BCH 63,56 CODEBLOCKS)");
    r << formatStage("Channel-coded data", out.codedData, s.showBinary);

    r << "\n" << banner("STAGE 5 - FINAL CLTU");
    r << formatStage("Final CLTU", out.cltu, s.showBinary);
    r << formatDescription(describeCltu(out.cltu));

    r << "\n" << banner("CHECKS");
    CltuDecodeResult back = decodeCltu(out.cltu, in.cltu);
    bool roundTrip = back.ok && back.data.size() >= out.tcFrame.size() &&
                     std::equal(out.tcFrame.begin(), out.tcFrame.end(), back.data.begin());
    r << "Round trip (decode CLTU, de-randomize, compare frame): " << (roundTrip ? "PASS" : "FAIL") << "\n";
    if (!back.ok) r << "  decode error: " << back.error << "\n";

    std::vector<Check> checks = checkExpectations(s.expected, out);
    for (const Check& check : checks) {
        r << "Reference check " << check.stage << ": " << (check.passed ? "PASS" : "FAIL");
        if (!check.passed) r << " (" << check.detail << ")";
        r << "\n";
    }
    if (checks.empty()) r << "Reference check: no expected values given (use expect_cltu or a vector file)\n";

    r << "\nSizes: ";
    if (!in.rawFrame) r << "packet " << out.pusPacket.size() << " B, ";
    r << "frame " << out.tcFrame.size() << " B, coded " << out.codedData.size() << " B, CLTU " << out.cltu.size() << " B\n";
    return r.str();
}

std::string buildDecodeReport(const Settings& s, const Bytes& cltu) {
    const ChainInput& in = s.chain;
    std::ostringstream r;

    r << banner("CCSDS TC CLTU DECODER - REPORT");
    r << formatStage("Received CLTU", cltu, s.showBinary);
    r << formatDescription(describeCltu(cltu));

    CltuDecodeResult decoded = decodeCltu(cltu, in.cltu);
    r << "\n" << banner("DECODE");
    if (!decoded.ok) {
        r << "Decode FAILED: " << decoded.error << "\n";
        return r.str();
    }
    r << "BCH decode: OK, " << decoded.correctedBlocks << " codeblock(s) corrected\n";
    r << formatStage(in.cltu.randomize ? "De-randomized data (includes any fill)" : "Decoded data (includes any fill)",
                     decoded.data, s.showBinary);

    Bytes frame = decoded.data;
    if (frame.size() >= 5) {
        size_t length = (((frame[2] & 3) << 8) | frame[3]) + 1;
        if (length <= frame.size()) frame.resize(length);
    }
    r << "\n" << banner("TC TRANSFER FRAME");
    r << formatStage("TC transfer frame", frame, s.showBinary);
    r << formatDescription(describeTcFrame(frame, in.frame.useSegmentHeader, in.frame.useFecf));

    size_t start = 5 + (in.frame.useSegmentHeader ? 1 : 0);
    size_t fecf = in.frame.useFecf ? 2 : 0;
    if (frame.size() > start + fecf) {
        Bytes packet = slice(frame, start, frame.size() - fecf);
        r << "\n" << banner("PUS COMMAND PACKET");
        r << formatStage("PUS command packet", packet, s.showBinary);
        r << formatDescription(describePusPacket(packet, in.pus.sourceIdBytes, in.pus.includePacketErrorControl));
    }
    return r.str();
}
