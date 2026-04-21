#pragma once
#include "../core/SystemState.h"
#include <fstream>

class Logger {
public:
    Logger(const std::string& filename);
    void log(const SystemState& state, float time);

private:
    std::ofstream file;
};