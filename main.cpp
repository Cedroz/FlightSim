#include "core/SystemState.h"
#include "flight/math3d.h"
#include "core/Metrics.h"
#include "core/Scheduler.h"

#include <climits>
#include <cstdio>
#include <cstdlib>
#include <cmath>
#include <cstring>

#include "sensors/Barometer.h"
#include "simulation/SyntheticImu.h"
#include "control/FlightController.h"
#include "actuators/Motor.h"
#include "simulation/PhysicsEngine.h"
#include "simulation/HandheldPlant.h"
#include "telemetry/Logger.h"
#include "simulation/VehicleConstants.h"

namespace {

bool parse_bench_args(int argc, char** argv, int& out_steps) {
    bool bench = false;
    out_steps = 6000;

    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--bench") == 0) {
            bench = true;
            if (i + 1 < argc) {
                char* end = nullptr;
                const long v = std::strtol(argv[i + 1], &end, 10);
                if (end != argv[i + 1] && *end == '\0' && v >= 1) {
                    out_steps = static_cast<int>(v < 100 ? 100 : v);
                    ++i;
                }
            }
        } else if (std::strncmp(argv[i], "--bench=", 8) == 0) {
            bench = true;
            char* end = nullptr;
            const long v = std::strtol(argv[i] + 8, &end, 10);
            if (end != argv[i] + 8 && *end == '\0' && v >= 1) {
                out_steps = static_cast<int>(v < 100 ? 100 : v);
            }
        }
    }

    // Also accept: ./flightsim 6000 --bench
    if (!bench && argc >= 3 && std::strcmp(argv[2], "--bench") == 0) {
        char* end = nullptr;
        const long v = std::strtol(argv[1], &end, 10);
        if (end != argv[1] && *end == '\0' && v >= 1) {
            bench = true;
            out_steps = static_cast<int>(v < 100 ? 100 : v);
        }
    }

    return bench;
}

}  // namespace

int main(int argc, char** argv) {
    // --handheld: prescribed tilt, board supported. The regime the desk demo
    // and Phase 4 HIL actually run in, and the only one where accel-based
    // roll/pitch is observable -- see estimator note in README.
    bool handheld_mode = false;
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--handheld") == 0) handheld_mode = true;
    }
    int bench_steps = 6000;
    const bool bench = parse_bench_args(argc, argv, bench_steps);

    SystemState state{};

    Barometer baro;
    SyntheticImu imuModel;
    FlightController controller;
    Motor motor;
    PhysicsEngine physics;
    HandheldPlant handheld;
    Logger logger("log.csv");

    Scheduler scheduler(100.0f);   // 100 Hz loop

    // Initial conditions (6-DOF: ENU position, identity attitude)
    state.position = {0.0f, 0.0f, 100.0f};
    state.velocity = Vec3::zero();
    // Slight initial bank (deg) so attitude torque visibly works; set to 0 for perfect level
    const float initRollDeg = 4.0f;
    const float initRollRad = initRollDeg * 3.14159265f / 180.0f;
    state.quaternion.w = std::cos(0.5f * initRollRad);
    state.quaternion.x = std::sin(0.5f * initRollRad);
    state.quaternion.y = 0.0f;
    state.quaternion.z = 0.0f;
    state.quaternion = quatNormalize(state.quaternion);
    quatToEulerZYX(state.quaternion, state.orientation.roll, state.orientation.pitch, state.orientation.yaw);
    state.angularVel = {0.0f, 0.0f, 0.0f};
    state.altitude = state.position.z;
    state.verticalVelocity = 0.0f;
    state.altitudeMeasured = state.altitude;
    state.motorOutput = Vehicle::hoverThrottle01();
    state.commandedThrottle = Vehicle::hoverThrottle01();
    state.commandedTorqueBody = Vec3::zero();
    state.targetAltitude = handheld_mode ? 1.0f : 100.0f;

    const float dt = 0.01f;   // 100 Hz
    float time = 0.0f;
    int step = 0;
    const int kPrintEvery = bench ? INT_MAX : 25;
    const float rad2deg = 57.29578f;

    MetricsCollector metrics;
    MetricsCollector* metrics_ptr = bench ? &metrics : nullptr;

    const float kSteadyStateBeginS = 30.0f;

    auto printSnapshot = [&](const char* momentLabel, float t, int stepIndex) {
        const Quat& q = state.quaternion;
        printf("\n========== %s | sim time = %.3f s (step %i) ==========\n", momentLabel, t,
               stepIndex);
        printf("  position ENU (m)     x=%.4f  y=%.4f  z(true)=%.6f  z(meas)=%.6f\n",
               state.position.x, state.position.y, state.position.z, state.altitudeMeasured);
        printf("  velocity ENU (m/s)   vx=%.4f  vy=%.4f  vz=%.6f\n", state.velocity.x,
               state.velocity.y, state.velocity.z);
        printf("  quaternion (w,x,y,z) %.4f  %.4f  %.4f  %.4f\n", q.w, q.x, q.y, q.z);
        printf("  euler ZYX (deg)      roll=%.3f  pitch=%.3f  yaw=%.3f\n",
               state.orientation.roll * rad2deg, state.orientation.pitch * rad2deg,
               state.orientation.yaw * rad2deg);
        printf("  body rates (rad/s)   p=%.5f  q=%.5f  r=%.5f\n", state.angularVel.x,
               state.angularVel.y, state.angularVel.z);
        printf("  motor / cmd throttle  %.4f / %.4f\n", state.motorOutput, state.commandedThrottle);
        printf("  cmd torque body N*m  tx=%.6f  ty=%.6f  tz=%.6f\n", state.commandedTorqueBody.x,
               state.commandedTorqueBody.y, state.commandedTorqueBody.z);
        printf("==================================================\n");
        fflush(stdout);
    };

    if (bench) {
        printf("FlightSim: BENCHMARK | %d iterations (~%.2f s sim), then METRICS + exit.\n",
               bench_steps, bench_steps * dt);
        printf("Steady-state altitude stats use sim time >= %.1f s.\n\n", kSteadyStateBeginS);
    } else {
        printf("FlightSim: CONTINUOUS | runs until Ctrl+C (use --bench for finite run + metrics).\n\n");
    }
    fflush(stdout);

    printSnapshot("initial (before first tick)", time, step);

    const int max_iter = bench ? bench_steps : -1;

    scheduler.run(
        [&]() {
            if (metrics_ptr) {
                metrics_ptr->mark_iteration_wall_start();
            }

            baro.update(state);
            const flight::ImuSample imuSample = imuModel.sample(state, dt);

            state.targetAltitude = handheld_mode ? 1.0f : 100.0f;

            controller.update(state, imuSample, dt);

            if (handheld_mode) {
                // Attitude is imposed, not integrated: the hand is the plant.
                // The flight core cannot tell the difference, which is the point.
                handheld.update(state, time + dt, dt);
            } else {
                motor.apply(state, state.commandedThrottle, dt);
                physics.update(state, dt);
            }


            time += dt;
            ++step;

            logger.log(state, time);

            if (metrics_ptr) {
                metrics_ptr->record_step(state, time, state.targetAltitude, step,
                                         kSteadyStateBeginS);
            }

            if (step % kPrintEvery == 0) {
                printSnapshot("periodic", time, step);
            }
        },
        max_iter);

    if (bench && metrics_ptr) {
        metrics_ptr->print_report(dt, kSteadyStateBeginS);
        printf("Telemetry rows written: %d (nominal %.1f Hz if wall clock kept pace)\n", step,
               static_cast<double>(step) / static_cast<double>(time > 0.0f ? time : dt));
    }

    return 0;
}
