#include "FlightController.h"

#include "../simulation/VehicleConstants.h"
#include <algorithm>
#include <cmath>

FlightController::FlightController()
    : altitudePID(0.35f, 0.0f, 0.06f) {}

void FlightController::update(SystemState& state, float dt) {
    attitude.update(state, dt);

    float output = altitudePID.compute(
        state.targetAltitude,
        state.altitudeMeasured,
        dt
    );
    // Keep corrections a small band around trim so baro noise does not rail throttle (realistic wander)
    output = std::clamp(output, -0.12f, 0.12f);

    // More collective when tilted so vertical component still supports weight (6-DOF coupling)
    const float cosTilt =
        std::max(std::cos(state.orientation.roll) * std::cos(state.orientation.pitch), 0.12f);
    const float trim = Vehicle::hoverThrottle01() / cosTilt;

    state.commandedThrottle = std::clamp(trim + output, 0.0f, 1.0f);
}
