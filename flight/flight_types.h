#pragma once

// Plain data crossing the flight-core boundary. No HAL, no OS, no simulator
// types: everything here is equally meaningful on host, in HIL, and on the MCU.

#include <cstdint>

#include "math3d.h"

namespace flight {

// One synchronous inertial sample in the body frame.
//   gyro  : rad/s, right-handed about body x/y/z (+z up)
//   accel : m/s^2 specific force. Level and static reads (0, 0, +g) -- the
//           accelerometer senses the normal force opposing gravity, not gravity.
struct ImuSample {
    Vec3 gyro;
    Vec3 accel;
};

// Estimator output. Radians, aerospace ZYX (yaw about up, then pitch, then roll).
struct Attitude {
    float roll = 0.0f;
    float pitch = 0.0f;
    float yaw = 0.0f;
};

// What the pilot / outer loop asks for. Radians.
struct AttitudeSetpoint {
    float roll = 0.0f;
    float pitch = 0.0f;
};

// Normalized control-surface demand, [-1, 1] per axis. Deliberately unitless:
// the sim turns it into a body torque, the airframe turns it into deflection.
struct SurfaceDemand {
    float roll = 0.0f;
    float pitch = 0.0f;
};

// Final actuator command: servo pulse width in microseconds, one per elevon.
// Maps straight onto a timer capture/compare register when the timer is
// prescaled to a 1 us tick (ARR = 20000 gives the 50 Hz frame).
struct ServoCommand {
    std::uint16_t leftUs = 1500;
    std::uint16_t rightUs = 1500;
};

// Why the core is not currently tracking the setpoint. Surfaced in telemetry so
// a HIL fault-injection run can assert on it.
enum class FlightStatus : std::uint8_t {
    Ok = 0,
    Initializing,      // estimator still settling after first sample
    ImuFault,          // NaN / non-finite sample rejected
    ImuStale,          // no fresh sample within the allowed window
};

}  // namespace flight
