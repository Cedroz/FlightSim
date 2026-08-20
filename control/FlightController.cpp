#include "FlightController.h"

#include "../simulation/VehicleConstants.h"
#include <algorithm>
#include <cmath>

namespace {

// Full normalized demand corresponds to this much body torque on the sim plant.
// On the real airframe the same demand becomes a surface deflection instead --
// only this constant is airframe-specific, not the control law.
constexpr float kTorquePerDemand = 0.85f;  // N*m

}  // namespace

FlightController::FlightController()
    : altitudePID(0.35f, 0.0f, 0.06f) {}

void FlightController::applyOutput(SystemState& state, const flight::CoreOutput& out, float dt) {
    state.attitudeEstimate = out.attitude;
    state.surfaceDemand = out.demand;
    state.servoCommand = out.servo;
    state.flightStatus = out.status;

    state.commandedTorqueBody = {out.demand.roll * kTorquePerDemand,
                                 out.demand.pitch * kTorquePerDemand, 0.0f};

    float output = altitudePID.compute(state.targetAltitude, state.altitudeMeasured, dt);
    // Keep corrections a small band around trim so baro noise does not rail throttle (realistic wander)
    output = std::clamp(output, -0.12f, 0.12f);

    // More collective when tilted so vertical component still supports weight (6-DOF coupling).
    // Uses the ESTIMATE, not truth -- the real vehicle has no other option.
    const float cosTilt =
        std::max(std::cos(out.attitude.roll) * std::cos(out.attitude.pitch), 0.12f);
    const float trim = Vehicle::hoverThrottle01() / cosTilt;

    state.commandedThrottle = std::clamp(trim + output, 0.0f, 1.0f);
}

void FlightController::update(SystemState& state, const flight::ImuSample& sample, float dt) {
    state.imuMeasured = sample;
    applyOutput(state, core.step(sample, flight::AttitudeSetpoint{}, dt), dt);
}

void FlightController::updateMissingSample(SystemState& state, float dt) {
    applyOutput(state, core.stepWithoutSample(dt), dt);
}
