#include "HandheldPlant.h"

#include "VehicleConstants.h"

#include <cmath>

namespace {

constexpr float kTwoPi = 6.28318530718f;

Quat quatFromRollPitch(float roll, float pitch) {
    const float cr = std::cos(0.5f * roll), sr = std::sin(0.5f * roll);
    const float cp = std::cos(0.5f * pitch), sp = std::sin(0.5f * pitch);
    return quatNormalize(Quat{cr * cp, sr * cp, cr * sp, -sr * sp});
}

}  // namespace

HandheldPlant::HandheldPlant() = default;

HandheldPlant::HandheldPlant(const Profile& profile) : profile_(profile) {}

void HandheldPlant::update(SystemState& state, float t, float dt) {
    const float roll = profile_.rollAmpRad * std::sin(kTwoPi * profile_.rollFreqHz * t);
    const float pitch = profile_.pitchAmpRad * std::sin(kTwoPi * profile_.pitchFreqHz * t);

    const Quat q = quatFromRollPitch(roll, pitch);

    // Body rates from the quaternion rather than from Euler-rate algebra: with
    // q_dot = 0.5 * q * omega, omega = 2 * conj(q) * q_dot. One derivation
    // instead of three trig identities, and it cannot silently disagree with the
    // integrator the rest of the sim uses.
    Vec3 omega = Vec3::zero();
    if (havePrev_ && dt > 1e-8f) {
        const Quat qd{(q.w - prevQ_.w) / dt, (q.x - prevQ_.x) / dt, (q.y - prevQ_.y) / dt,
                      (q.z - prevQ_.z) / dt};
        const Quat w = quatMul(quatConj(q), qd);
        omega = Vec3{2.0f * w.x, 2.0f * w.y, 2.0f * w.z};
    }
    prevQ_ = q;
    havePrev_ = true;

    state.quaternion = q;
    state.angularVel = {omega.x, omega.y, omega.z};
    quatToEulerZYX(q, state.orientation.roll, state.orientation.pitch, state.orientation.yaw);

    // Held still in space: no translation, so the only specific force is the
    // support reaction, which is exactly minus gravity. This is what makes the
    // gravity vector observable here and not in free flight.
    state.position = {0.0f, 0.0f, 1.0f};
    state.velocity = Vec3::zero();
    state.specificForceEarth = Vec3{0.0f, 0.0f, Vehicle::kGravity};
    state.altitude = state.position.z;
    state.verticalVelocity = 0.0f;
}
