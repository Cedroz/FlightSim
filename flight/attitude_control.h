#pragma once

// PD stabilisation on roll and pitch. Output is a normalized surface demand,
// not a torque and not a pulse width -- that keeps one control law shared by the
// simulated quad plant and the real elevon airframe.

#include "flight_types.h"

namespace flight {

struct ControlGains {
    float kpRoll = 1.9f;
    float kdRoll = 0.28f;
    float kpPitch = 1.9f;
    float kdPitch = 0.28f;
    // Demand saturates here; keeping it at 1 means the mixer never has to guess.
    float maxDemand = 1.0f;
};

class AttitudeControl {
public:
    explicit AttitudeControl(const ControlGains& gains = ControlGains{});

    // rates: body angular velocity (rad/s), p about x and q about y.
    SurfaceDemand update(const Attitude& estimate, const Vec3& rates,
                         const AttitudeSetpoint& setpoint) const;

    ControlGains gains;
};

}  // namespace flight
