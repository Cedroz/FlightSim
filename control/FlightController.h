#pragma once

// Simulator-side adapter around the portable flight core.
//
// This class is the ONLY place the sim's SystemState meets flight::. It unpacks
// a sensor sample in, hands back a servo command, and converts the normalized
// surface demand into a body torque the quad plant can integrate. On real
// hardware the equivalent adapter is ~20 lines of HAL calls and this file is not
// compiled at all.

#include "../core/SystemState.h"
#include "../flight/flight_core.h"
#include "PID.h"

class FlightController {
public:
    FlightController();

    // `sample` is the measured IMU frame for this tick.
    void update(SystemState& state, const flight::ImuSample& sample, float dt);
    // No sample arrived this tick (dropped HIL frame, sensor timeout).
    void updateMissingSample(SystemState& state, float dt);

    flight::FlightCore core;

private:
    void applyOutput(SystemState& state, const flight::CoreOutput& out, float dt);

    PID altitudePID;
};
