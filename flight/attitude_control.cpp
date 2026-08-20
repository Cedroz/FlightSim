#include "attitude_control.h"

#include <algorithm>

namespace flight {

AttitudeControl::AttitudeControl(const ControlGains& g) : gains(g) {}

SurfaceDemand AttitudeControl::update(const Attitude& estimate, const Vec3& rates,
                                      const AttitudeSetpoint& setpoint) const {
    // D term is measured body rate, not the derivative of the error. The gyro
    // gives rate directly, so differentiating the (noisier, filtered) angle only
    // adds lag and noise -- and it avoids a derivative kick on setpoint steps.
    const float eRoll = setpoint.roll - estimate.roll;
    const float ePitch = setpoint.pitch - estimate.pitch;

    SurfaceDemand out;
    out.roll = gains.kpRoll * eRoll - gains.kdRoll * rates.x;
    out.pitch = gains.kpPitch * ePitch - gains.kdPitch * rates.y;

    out.roll = std::clamp(out.roll, -gains.maxDemand, gains.maxDemand);
    out.pitch = std::clamp(out.pitch, -gains.maxDemand, gains.maxDemand);
    return out;
}

}  // namespace flight
