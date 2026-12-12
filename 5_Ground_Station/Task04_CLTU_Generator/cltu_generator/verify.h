#pragma once
#include <istream>
#include <map>
#include <ostream>
#include <string>
#include <vector>

#include "chain.h"

struct Check {
    std::string stage;
    bool passed;
    std::string detail;
};

std::vector<Check> checkExpectations(const std::map<std::string, Bytes>& expected, const ChainOutput& output);
int runVectorStream(std::istream& in, std::ostream& log);
