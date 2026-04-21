#pragma once
#include "../core/SystemState.h"

class Sensor {
public:
    virtual void update(SystemState& state) = 0;
};