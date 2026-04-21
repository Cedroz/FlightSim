#pragma once

#include "../core/SystemState.h"

// PD attitude: body torque = I * (Kp * angle_err - Kd * rate), holds level by default.
class AttitudeController {
public:
    void update(SystemState& state, float dt);

    float targetRoll = 0.0f;
    float targetPitch = 0.0f;
    float targetYaw = 0.0f;

private:
    // Angle-rate PD gains (per axis), torque clamp (N*m)
    float kpRoll = 14.0f;
    float kdRoll = 2.8f;
    float kpPitch = 14.0f;
    float kdPitch = 2.8f;
    float kpYaw = 6.0f;
    float kdYaw = 1.2f;
    float tauMax = 0.85f;
};
