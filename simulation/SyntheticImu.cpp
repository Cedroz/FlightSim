#include "SyntheticImu.h"


#include <limits>

#if !defined(FLIGHTSIM_PLATFORM_MCU)
#include <random>

namespace {

thread_local std::mt19937 gImuGen{1337u};  // fixed seed: reproducible runs
// MPU6050-class noise, 1-sigma per sample at 100 Hz.
std::normal_distribution<float> gGyroNoise{0.0f, 0.0035f};   // rad/s
std::normal_distribution<float> gAccelNoise{0.0f, 0.045f};   // m/s^2
std::normal_distribution<float> gBiasWalk{0.0f, 1.0f};

float noise(std::normal_distribution<float>& d) { return d(gImuGen); }

}  // namespace
#endif

SyntheticImu::SyntheticImu() {
    // A real gyro powers up with a few tenths of a deg/s of offset. Baking one in
    // means the estimator's bias term is exercised rather than decorative.
    bias_ = Vec3{0.004f, -0.006f, 0.003f};
}

flight::ImuSample SyntheticImu::sample(const SystemState& state, float dt) {
    if (nan_) {
        const float bad = std::numeric_limits<float>::quiet_NaN();
        return flight::ImuSample{Vec3{bad, bad, bad}, Vec3{bad, bad, bad}};
    }
    if (frozen_ && haveLast_) {
        return last_;
    }

#if !defined(FLIGHTSIM_PLATFORM_MCU)
    // Slow bias random walk -- this is what the estimator's integral term chases.
    const float walk = 0.00004f;
    bias_ = bias_ + Vec3{noise(gBiasWalk), noise(gBiasWalk), noise(gBiasWalk)} * (walk * dt);
#else
    (void)dt;
#endif

    flight::ImuSample s;

    s.gyro = Vec3{state.angularVel.x, state.angularVel.y, state.angularVel.z} + bias_ + gyroOffset_;

    // Accelerometers measure specific force, not acceleration: f = a - g. A
    // static level body therefore reads +1 g on its up axis, not zero.
    // specificForceEarth is already (a_total - g), i.e. specific force.
    const Vec3 specificForceEarth = state.specificForceEarth;
    s.accel = rotateEarthToBody(state.quaternion, specificForceEarth) * accelScale_;

#if !defined(FLIGHTSIM_PLATFORM_MCU)
    s.gyro = s.gyro + Vec3{noise(gGyroNoise), noise(gGyroNoise), noise(gGyroNoise)};
    s.accel = s.accel + Vec3{noise(gAccelNoise), noise(gAccelNoise), noise(gAccelNoise)};
#endif

    last_ = s;
    haveLast_ = true;
    return s;
}
