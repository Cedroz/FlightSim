#include "Motor.h"
#include "../simulation/VehicleConstants.h"
#include <algorithm>

Motor::Motor()
    : outputSmoothed_(Vehicle::hoverThrottle01()) {}

void Motor::apply(SystemState& state, float commandedThrottle, float dt) {
    const float tau = 0.11f;  // ~110 ms toward command
    const float alpha = std::clamp(dt / tau, 0.0f, 1.0f);
    const float target = std::clamp(commandedThrottle, 0.0f, 1.0f);
    outputSmoothed_ += alpha * (target - outputSmoothed_);
    state.motorOutput = outputSmoothed_;
}
