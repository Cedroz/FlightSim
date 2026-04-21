#include "PID.h"
#include <algorithm>

PID::PID(float kp, float ki, float kd)
    : kp(kp), ki(ki), kd(kd),
      integral(0.0f),
      prevError(0.0f)
{}

float PID::compute(float setpoint, float measured, float dt) {
    if (dt <= 1e-6f) return 0.0f;

    float error = setpoint - measured;

    float derivative = 0.0f;
    if (hasPrevError) {
        derivative = (error - prevError) / dt;
    }
    hasPrevError = true;

    integral += error * dt;

    integral = std::clamp(integral, -10.0f, 10.0f);
    float output =
        kp * error +
        ki * integral +
        kd * derivative;

    output = std::clamp(output, -1.0f, 1.0f);

    prevError = error;

    return output;
}