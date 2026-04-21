#include "Logger.h"

Logger::Logger(const std::string& filename) {
    file.open(filename);
}

void Logger::log(const SystemState& state, float time) {
    file << time << ","
         << state.position.x << "," << state.position.y << "," << state.position.z << ","
         << state.altitudeMeasured << ","
         << state.velocity.x << "," << state.velocity.y << "," << state.velocity.z << ","
         << state.orientation.roll << "," << state.orientation.pitch << "," << state.orientation.yaw
         << "," << state.angularVel.x << "," << state.angularVel.y << "," << state.angularVel.z
         << "," << state.motorOutput << "," << state.commandedTorqueBody.x << ","
         << state.commandedTorqueBody.y << "," << state.commandedTorqueBody.z << "\n";
}