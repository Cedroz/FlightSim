#pragma once
#include "../core/SystemState.h"
#include "AttitudeController.h"
#include "PID.h"

class FlightController {
public:
    FlightController();
    void update(SystemState& state, float dt);

    AttitudeController attitude;

private:
    PID altitudePID;
};
