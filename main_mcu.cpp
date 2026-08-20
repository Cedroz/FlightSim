// Alternate entrypoint for MCU / bare-metal style builds: no file logger, no OS
// scheduler. Keeps the same control + plant call order as the host sim.

#include "port/Platform.h"

#include "actuators/Motor.h"
#include "control/FlightController.h"
#include "flight/math3d.h"
#include "core/SystemState.h"
#include "sensors/Barometer.h"
#include "simulation/SyntheticImu.h"
#include "simulation/PhysicsEngine.h"
#include "simulation/VehicleConstants.h"

#include <cmath>

namespace {

void init_state(SystemState& state) {
    state.position = {0.0f, 0.0f, 100.0f};
    state.velocity = Vec3::zero();
    const float initRollDeg = 4.0f;
    const float initRollRad = initRollDeg * 3.14159265f / 180.0f;
    state.quaternion.w = std::cos(0.5f * initRollRad);
    state.quaternion.x = std::sin(0.5f * initRollRad);
    state.quaternion.y = 0.0f;
    state.quaternion.z = 0.0f;
    state.quaternion = quatNormalize(state.quaternion);
    quatToEulerZYX(state.quaternion, state.orientation.roll, state.orientation.pitch,
                   state.orientation.yaw);
    state.angularVel = {0.0f, 0.0f, 0.0f};
    state.altitude = state.position.z;
    state.verticalVelocity = 0.0f;
    state.altitudeMeasured = state.altitude;
    state.motorOutput = Vehicle::hoverThrottle01();
    state.commandedThrottle = Vehicle::hoverThrottle01();
    state.commandedTorqueBody = Vec3::zero();
    state.targetAltitude = 100.0f;
}

}  // namespace

int main() {
    SystemState state{};
    init_state(state);

    Barometer baro;
    SyntheticImu imuModel;
    FlightController controller;
    Motor motor;
    PhysicsEngine physics;

    const float dt = 0.01f;

#if defined(FLIGHTSIM_MCU_FINITE_RUN) && (FLIGHTSIM_MCU_FINITE_RUN > 0)
    for (int i = 0; i < FLIGHTSIM_MCU_FINITE_RUN; ++i) {
#else
    for (;;) {
#endif
        baro.update(state);
        const flight::ImuSample imuSample = imuModel.sample(state, dt);
        state.targetAltitude = 100.0f;
        controller.update(state, imuSample, dt);
        motor.apply(state, state.commandedThrottle, dt);
        physics.update(state, dt);
        (void)port::uptime_ms();
    }

    return 0;
}
