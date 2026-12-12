#include "chain.h"

ChainOutput runChain(const ChainInput& input) {
    ChainOutput output;
    if (input.rawFrame) {
        output.tcFrame = *input.rawFrame;
    } else {
        output.pusPacket = input.rawPacket ? *input.rawPacket : buildPusTcPacket(input.pus, input.applicationData);
        output.tcFrame = buildTcFrame(input.frame, output.pusPacket);
    }

    CltuStages stages = buildCltu(output.tcFrame, input.cltu);
    output.randomizedFrame = stages.randomized;
    output.codedData = stages.coded;
    output.cltu = stages.cltu;
    return output;
}
