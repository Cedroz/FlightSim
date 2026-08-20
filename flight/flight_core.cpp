#include "flight_core.h"

#include <cmath>

namespace flight {
namespace {

bool finite(const Vec3& v) {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

}  // namespace

FlightCore::FlightCore(const CoreConfig& cfg)
    : cfg_(cfg), estimator_(cfg.estimator), control_(cfg.control), mixer_(cfg.mixer) {}

CoreOutput FlightCore::failsafe(FlightStatus status) {
    CoreOutput out;
    out.status = status;
    out.attitude = estimator_.attitude();
    out.demand = SurfaceDemand{};
    out.servo = mixer_.neutral();
    return out;
}

CoreOutput FlightCore::step(const ImuSample& sample, const AttitudeSetpoint& setpoint, float dt) {
    if (!finite(sample.gyro) || !finite(sample.accel) || !std::isfinite(dt) || dt <= 0.0f) {
        // A bad frame is not a fresh frame: let the staleness counter keep running
        // so a sensor emitting steady garbage still trips the failsafe.
        ++stale_;
        return failsafe(FlightStatus::ImuFault);
    }

    stale_ = 0;
    estimator_.update(sample, dt);
    lastRates_ = sample.gyro - estimator_.gyroBias();

    if (!estimator_.converged()) {
        // Surfaces stay neutral while the filter settles. Slamming them from a
        // not-yet-valid estimate is a bad first second on a real airframe.
        return failsafe(FlightStatus::Initializing);
    }

    CoreOutput out;
    out.attitude = estimator_.attitude();
    out.demand = control_.update(out.attitude, lastRates_, setpoint);
    out.servo = mixer_.mix(out.demand);
    out.status = FlightStatus::Ok;
    return out;
}

CoreOutput FlightCore::stepWithoutSample(float dt) {
    (void)dt;
    ++stale_;
    if (stale_ >= cfg_.staleLimit) {
        return failsafe(FlightStatus::ImuStale);
    }
    // Inside the grace window, hold the previous command rather than twitching
    // the surfaces on a single dropped frame.
    CoreOutput out;
    out.attitude = estimator_.attitude();
    out.demand = control_.update(out.attitude, lastRates_, AttitudeSetpoint{});
    out.servo = mixer_.mix(out.demand);
    out.status = estimator_.converged() ? FlightStatus::Ok : FlightStatus::Initializing;
    return out;
}

}  // namespace flight
