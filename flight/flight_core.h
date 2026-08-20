#pragma once

// The whole flight stack behind one call. Nothing below this header knows where
// an ImuSample came from -- I2C on the MCU, a serial frame from the HIL rig, or
// a synthetic model in the desktop sim all look identical from here. That is the
// property the whole build plan rests on.

#include "attitude_control.h"
#include "attitude_estimator.h"
#include "elevon_mixer.h"
#include "flight_types.h"

namespace flight {

struct CoreConfig {
    EstimatorConfig estimator;
    ControlGains control;
    MixerConfig mixer;
    // Consecutive steps without a fresh sample before the failsafe fires. At
    // 500 Hz this is 40 ms of silence.
    int staleLimit = 20;
};

struct CoreOutput {
    ServoCommand servo;
    SurfaceDemand demand;
    Attitude attitude;
    FlightStatus status = FlightStatus::Initializing;
};

class FlightCore {
public:
    explicit FlightCore(const CoreConfig& cfg = CoreConfig{});

    // One control step with a fresh sample.
    CoreOutput step(const ImuSample& sample, const AttitudeSetpoint& setpoint, float dt);
    // One control step when no sample arrived. Ages the staleness counter and
    // fails safe once it expires -- do NOT paper over it by reusing the last
    // sample, which is exactly how a frozen sensor becomes an invisible fault.
    CoreOutput stepWithoutSample(float dt);

    const AttitudeEstimator& estimator() const { return estimator_; }
    AttitudeControl& control() { return control_; }
    ElevonMixer& mixer() { return mixer_; }

private:
    CoreOutput failsafe(FlightStatus status);

    CoreConfig cfg_;
    AttitudeEstimator estimator_;
    AttitudeControl control_;
    ElevonMixer mixer_;
    Vec3 lastRates_{};
    int stale_ = 0;
};

}  // namespace flight
