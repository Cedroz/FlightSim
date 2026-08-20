#include "PhysicsEngine.h"
#include "VehicleConstants.h"
#include "port/Platform.h"

#include <algorithm>
#include <cstdio>

#if !defined(FLIGHTSIM_PLATFORM_MCU)
#include <random>

namespace {

thread_local std::mt19937 gGustGen{std::random_device{}()};
std::normal_distribution<float> gGustWhite{0.0f, 0.07f};

}  // namespace
#endif

namespace {

inline Vec3 thrustBodyFromMotor(float motor01) {
    const float T = motor01 * Vehicle::kThrustPerUnitThrottle;
    return {0.0f, 0.0f, T};
}

}  // namespace

void PhysicsEngine::update(SystemState& state, float dt) {
    if (dt <= 1e-8f) {
        return;
    }

    Quat q = quatNormalize(state.quaternion);
    Vec3 omega{state.angularVel.x, state.angularVel.y, state.angularVel.z};

    const Vec3 F_body = thrustBodyFromMotor(state.motorOutput);
    const Vec3 F_earth = rotateBodyToEarth(q, F_body);

    const Vec3 g_earth{0.0f, 0.0f, -Vehicle::kGravity};
    Vec3 a_earth = g_earth + F_earth * (1.0f / Vehicle::kMass);
    // Without this, any horizontal velocity from thrust tilt never decays (no aerodynamics on vz here)
    a_earth.x -= Vehicle::kLinDragHorizontal * state.velocity.x;
    a_earth.y -= Vehicle::kLinDragHorizontal * state.velocity.y;

#if !defined(FLIGHTSIM_PLATFORM_MCU)
    // Light turbulence / gust (vertical), ~OU — breaks “frozen at 100 m” feel
    gustZ_ = 0.97f * gustZ_ + 0.03f * gGustWhite(gGustGen);
    gustZ_ = std::clamp(gustZ_, -0.15f, 0.15f);
    a_earth.z += gustZ_;  // gustZ_: filtered vertical accel perturbation (m/s^2)
#else
    gustZ_ = 0.0f;
#endif

    // Publish the non-gravitational part for the accelerometer model.
    state.specificForceEarth = a_earth - g_earth;

    state.velocity = state.velocity + a_earth * dt;
    state.position = state.position + state.velocity * dt;

    // Rotational dynamics: I*ω_dot + ω×(Iω) = τ_cmd + τ_damp
    const Vec3 Iomega{
        Vehicle::kIx * omega.x,
        Vehicle::kIy * omega.y,
        Vehicle::kIz * omega.z,
    };
    const Vec3 wxIomega = cross(omega, Iomega);
    const Vec3 tau_damp = omega * (-Vehicle::kAngDamp);
    const Vec3 tau = state.commandedTorqueBody + tau_damp;
    const Vec3 rhs = tau - wxIomega;

    Vec3 omega_dot{
        rhs.x / Vehicle::kIx,
        rhs.y / Vehicle::kIy,
        rhs.z / Vehicle::kIz,
    };

    omega = omega + omega_dot * dt;
    state.angularVel.x = omega.x;
    state.angularVel.y = omega.y;
    state.angularVel.z = omega.z;

    Quat qdot = quatDerivative(q, omega);
    q.w += qdot.w * dt;
    q.x += qdot.x * dt;
    q.y += qdot.y * dt;
    q.z += qdot.z * dt;
    state.quaternion = quatNormalize(q);

    if (state.position.z <= 0.0f) {
        state.position.z = 0.0f;
        state.velocity.z = 0.0f;
        state.velocity.x = 0.0f;
        state.velocity.y = 0.0f;
        char buf[96];
        std::snprintf(buf, sizeof(buf), "Altitude: 0, Crashed");
        port::debug_line(buf);
    }

    quatToEulerZYX(state.quaternion, state.orientation.roll, state.orientation.pitch,
                 state.orientation.yaw);

    state.altitude = state.position.z;
    state.verticalVelocity = state.velocity.z;
}
