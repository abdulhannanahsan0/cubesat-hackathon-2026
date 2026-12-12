#include "cltu.h"

#include <algorithm>
#include <stdexcept>

#include "bch.h"
#include "randomizer.h"

CltuStages buildCltu(const Bytes& frame, const CltuOptions& options) {
    if (frame.empty()) throw std::invalid_argument("cannot build a CLTU from an empty frame");

    Bytes working = frame;
    if (options.randomize && options.fillBeforeRandomization) {
        working = bch::padToBlock(working);
    }

    CltuStages stages;
    stages.randomized = options.randomize ? randomize(working) : working;
    stages.coded = bch::encode(stages.randomized);

    stages.cltu = kCltuStartSequence;
    stages.cltu.insert(stages.cltu.end(), stages.coded.begin(), stages.coded.end());
    stages.cltu.insert(stages.cltu.end(), kCltuTailSequence.begin(), kCltuTailSequence.end());
    return stages;
}

CltuDecodeResult decodeCltu(const Bytes& cltu, const CltuOptions& options) {
    CltuDecodeResult result;
    const size_t minimumSize = kCltuStartSequence.size() + bch::kBlockBytes + kCltuTailSequence.size();

    if (cltu.size() < minimumSize) {
        result.error = "CLTU is too short";
        return result;
    }
    if (!std::equal(kCltuStartSequence.begin(), kCltuStartSequence.end(), cltu.begin())) {
        result.error = "start sequence EB90 not found";
        return result;
    }
    if (!std::equal(kCltuTailSequence.begin(), kCltuTailSequence.end(),
                    cltu.end() - static_cast<std::ptrdiff_t>(kCltuTailSequence.size()))) {
        result.error = "tail sequence not found";
        return result;
    }

    Bytes coded(cltu.begin() + static_cast<std::ptrdiff_t>(kCltuStartSequence.size()),
                cltu.end() - static_cast<std::ptrdiff_t>(kCltuTailSequence.size()));
    bch::DecodeResult decoded = bch::decode(coded);
    if (!decoded.ok) {
        result.error = decoded.error;
        return result;
    }

    result.correctedBlocks = decoded.correctedBlocks;
    result.data = options.randomize ? randomize(decoded.data) : decoded.data;
    result.ok = true;
    return result;
}
