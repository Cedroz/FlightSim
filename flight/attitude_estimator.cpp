#include "attitude_estimator.h"

#include <algorithm>
#include <cmath>

namespace flight {
namespace {

bool finite(const Vec3& v) {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

// Roll / pitch from a static gravity reading, body +z up. Derivation: a level
// static body reads (0, 0, +g); rolling by phi about body x takes it to
// (0, g*sin(phi), g*cos(phi)), pitching by theta about body y takes it to
// (-g*sin(theta), 0, g*cos(theta)).
void tiltFromAccel(const Vec3& a, float& roll, float& pitch) {
    roll = std::atan2(a.y, a.z);
    pitch = std::atan2(-a.x, std::sqrt(a.y * a.y + a.z * a.z));
}

Quat quatFromRollPitch(float roll, float pitch) {
    const float cr = std::cos(0.5f * roll), sr = std::sin(0.5f * roll);
    const float cp = std::cos(0.5f * pitch), sp = std::sin(0.5f * pitch);
    // ZYX with yaw = 0.
    return quatNormalize(Quat{cr * cp, sr * cp, cr * sp, -sr * sp});
}

}  // namespace

AttitudeEstimator::AttitudeEstimator(const EstimatorConfig& cfg) : cfg_(cfg) {}

void AttitudeEstimator::resetFromAccel(const Vec3& accel) {
    float roll = 0.0f, pitch = 0.0f;
    if (finite(accel) && length(accel) > 1e-3f) {
        tiltFromAccel(accel, roll, pitch);
    }
    q_ = quatFromRollPitch(roll, pitch);
    bias_ = Vec3::zero();
    convergedTicks_ = 0;
    initialized_ = true;
    quatToEulerZYX(q_, attitude_.roll, attitude_.pitch, attitude_.yaw);
}

void AttitudeEstimator::update(const ImuSample& sample, float dt) {
    // Reject rather than propagate: one NaN through the quaternion poisons every
    // subsequent estimate, and there is no recovery path from that.
    if (!std::isfinite(dt) || dt <= 0.0f || !finite(sample.gyro) || !finite(sample.accel)) {
        return;
    }

    if (!initialized_) {
        resetFromAccel(sample.accel);
        return;
    }

    // --- Accelerometer correction -------------------------------------------
    // Compare where gravity actually is (measured) against where the current
    // estimate says it should be. The cross product of those two unit vectors is
    // a small-angle rotation error we can feed back as a rate correction.
    Vec3 correction = Vec3::zero();
    const float aMag = length(sample.accel);
    const float lo = cfg_.gravity * (1.0f - cfg_.accelTrustBand);
    const float hi = cfg_.gravity * (1.0f + cfg_.accelTrustBand);
    accelTrusted_ = (aMag > lo && aMag < hi);

    if (accelTrusted_) {
        const Vec3 measuredUp = sample.accel * (1.0f / aMag);
        const Vec3 estimatedUp = rotateEarthToBody(q_, Vec3{0.0f, 0.0f, 1.0f});
        // cross(measured, estimated) -- this sign drives the estimate toward the
        // measurement; the opposite sign is a runaway.
        correction = cross(measuredUp, estimatedUp);

        // Integrate the same error into a gyro bias estimate. A constant gyro
        // offset shows up as a persistent correction, which is exactly what an
        // integrator is for.
        bias_ = bias_ - correction * (cfg_.ki * dt);
        bias_.x = std::clamp(bias_.x, -cfg_.maxGyroBias, cfg_.maxGyroBias);
        bias_.y = std::clamp(bias_.y, -cfg_.maxGyroBias, cfg_.maxGyroBias);
        bias_.z = std::clamp(bias_.z, -cfg_.maxGyroBias, cfg_.maxGyroBias);

        convergedTicks_ = std::min(convergedTicks_ + 1, kConvergeTicks_);
    }

    // --- Rate used for propagation ------------------------------------------
    const Vec3 omega = (sample.gyro - bias_) + correction * cfg_.kp;

    // --- Quaternion integration ---------------------------------------------
    const Quat qd = quatDerivative(q_, omega);
    q_.w += qd.w * dt;
    q_.x += qd.x * dt;
    q_.y += qd.y * dt;
    q_.z += qd.z * dt;
    q_ = quatNormalize(q_);

    quatToEulerZYX(q_, attitude_.roll, attitude_.pitch, attitude_.yaw);
}

}  // namespace flight
