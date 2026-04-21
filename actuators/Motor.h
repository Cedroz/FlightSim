#pragma once
#include "core/SystemState.h"

class Motor {
public:
    Motor();
    // First-order lag toward commanded throttle (ESC / prop inertia)
    void apply(SystemState& state, float commandedThrottle, float dt);

private:
    float outputSmoothed_;
};
