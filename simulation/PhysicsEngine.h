#pragma once
#include "../core/SystemState.h"

class PhysicsEngine {
public:
    void update(SystemState& state, float dt);

private:
    // Low-pass vertical gust (m/s^2) added to linear acceleration
    float gustZ_ = 0.0f;
};