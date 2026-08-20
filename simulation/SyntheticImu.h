#pragma once

// Sim-side sensor model: turns truth state into the noisy, biased body-frame
// gyro + accel a real MPU6050 would hand you. This lives in simulation/ on
// purpose -- the flight core must never link it.
//
// It also carries the Phase 4 fault-injection hooks, so a HIL run can freeze a
// sensor or emit NaN without touching flight code.

#include "../core/SystemState.h"
#include "../flight/flight_types.h"

class SyntheticImu {
public:
    SyntheticImu();

    // Sample the truth state. `dt` advances the bias random walk.
    flight::ImuSample sample(const SystemState& state, float dt);

    // --- Fault injection (Phase 4) ---
    // Repeat the last sample forever: the classic "sensor stopped updating but
    // still ACKs" failure, which no range check catches.
    void injectFreeze(bool on) { frozen_ = on; }
    // Emit non-finite values.
    void injectNaN(bool on) { nan_ = on; }
    // Multiply the accel vector, e.g. to fake a saturated or dead axis.
    void injectAccelScale(float s) { accelScale_ = s; }
    // Constant added to the gyro (rad/s) beyond the modelled bias.
    void injectGyroOffset(const Vec3& o) { gyroOffset_ = o; }

    const Vec3& trueGyroBias() const { return bias_; }

private:
    Vec3 bias_{};
    flight::ImuSample last_{};
    bool haveLast_ = false;
    bool frozen_ = false;
    bool nan_ = false;
    float accelScale_ = 1.0f;
    Vec3 gyroOffset_{};
};
