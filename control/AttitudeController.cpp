#include "AttitudeController.h"

#include "../simulation/VehicleConstants.h"
#include <algorithm>
#include <cmath>

namespace {

float wrapPi(float a) {
    const float twoPi = 6.28318530718f;
    while (a > 3.14159265f) {
        a -= twoPi;
    }
    while (a < -3.14159265f) {
        a += twoPi;
    }
    return a;
}

}  // namespace

void AttitudeController::update(SystemState& state, float /*dt*/) {
    const float roll = state.orientation.roll;
    const float pitch = state.orientation.pitch;
    const float yaw = state.orientation.yaw;

    const float p = state.angularVel.x;
    const float q = state.angularVel.y;
    const float r = state.angularVel.z;

    const float eRoll = targetRoll - roll;
    const float ePitch = targetPitch - pitch;
    const float eYaw = wrapPi(targetYaw - yaw);

    // Desired angular acceleration (small-angle axis mapping: roll~x, pitch~y, yaw~z)
    const float aRoll = kpRoll * eRoll - kdRoll * p;
    const float aPitch = kpPitch * ePitch - kdPitch * q;
    const float aYaw = kpYaw * eYaw - kdYaw * r;

    float tx = Vehicle::kIx * aRoll;
    float ty = Vehicle::kIy * aPitch;
    float tz = Vehicle::kIz * aYaw;

    tx = std::clamp(tx, -tauMax, tauMax);
    ty = std::clamp(ty, -tauMax, tauMax);
    tz = std::clamp(tz, -tauMax, tauMax);

    state.commandedTorqueBody = {tx, ty, tz};
}
