#pragma once

class PID {
public:
    PID(float kp, float ki, float kd);

    float compute(float setpoint, float measured, float dt);

private:
    float kp, ki, kd;
    float integral;
    float prevError;
    bool hasPrevError = false;
};