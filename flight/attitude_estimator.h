#pragma once

// Complementary (Mahony-style) attitude filter: gyro integration for the fast,
// smooth signal; the accelerometer's gravity vector as a slow absolute reference
// so roll and pitch do not drift.
//
// Yaw is gyro-only and WILL drift without a magnetometer. That is a property of
// the sensor set, not of this filter -- see isYawTrusted().

#include "flight_types.h"

namespace flight {

struct EstimatorConfig {
    // Proportional correction toward measured gravity (1/s). Higher = trusts the
    // accelerometer more: less drift, more vibration bleed-through.
    float kp = 1.6f;
    // Integral term, learns constant gyro bias (1/s^2). Set 0 to disable.
    float ki = 0.06f;
    // Accept the accel as a gravity reference only while |a| is within this
    // fraction of 1 g. Under linear acceleration the vector is not gravity and
    // correcting toward it would tilt the estimate into the turn.
    float accelTrustBand = 0.10f;
    // Clamp on the learned per-axis bias (rad/s), so a long fault cannot poison
    // the estimator permanently.
    float maxGyroBias = 0.15f;
    float gravity = 9.80665f;
};

class AttitudeEstimator {
public:
    explicit AttitudeEstimator(const EstimatorConfig& cfg = EstimatorConfig{});

    // Seed roll/pitch directly from a static accelerometer reading. Called
    // automatically on the first sample; call it explicitly for a bench "hold
    // still during power-up" alignment.
    void resetFromAccel(const Vec3& accel);

    // Fold in one IMU sample. dt in seconds. Safe to call with garbage: the
    // caller-visible contract is that a rejected sample leaves the estimate
    // untouched rather than corrupting it.
    void update(const ImuSample& sample, float dt);

    const Attitude& attitude() const { return attitude_; }
    const Quat& quaternion() const { return q_; }
    // Learned gyro bias (rad/s). Useful as a health metric on real hardware.
    const Vec3& gyroBias() const { return bias_; }

    bool initialized() const { return initialized_; }
    // True once the accel has corrected long enough for roll/pitch to be trusted.
    bool converged() const { return convergedTicks_ >= kConvergeTicks_; }
    // Constant false with a 6-DOF IMU. Kept so callers are written against the
    // right contract now, and adding a magnetometer is a one-line change here.
    bool isYawTrusted() const { return false; }
    // Whether the last sample's accel was inside the trust band.
    bool accelTrusted() const { return accelTrusted_; }

private:
    EstimatorConfig cfg_;
    Quat q_{};
    Vec3 bias_{};
    Attitude attitude_{};
    bool initialized_ = false;
    bool accelTrusted_ = false;
    int convergedTicks_ = 0;
    static constexpr int kConvergeTicks_ = 50;
};

}  // namespace flight
