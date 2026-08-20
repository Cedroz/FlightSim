#pragma once

#include "../flight/flight_types.h"
#include "../flight/math3d.h"

struct Orientation {
    float pitch;
    float roll;
    float yaw;
};

// Body-frame angular velocity (rad/s): p about x, q about y, r about z (+z up, aligned with ENU at identity)
struct AngularVelocity {
    float x;
    float y;
    float z;
};

// Simulator state. Everything here is TRUTH owned by the plant, except the
// fields explicitly marked as measured or estimated. Flight code must never see
// this struct -- it takes flight::ImuSample in and returns flight::ServoCommand
// out, which is what lets the same sources run on the MCU unchanged.
struct SystemState {
    // --- 6-DOF state (Earth ENU: x east, y north, z up) ---
    Vec3 position;
    Vec3 velocity;
    Quat quaternion;

    // Derived / convenience (updated by physics each step)
    Orientation orientation;
    AngularVelocity angularVel;
    // Specific force in Earth ENU (m/s^2): total acceleration MINUS gravity,
    // i.e. exactly what an ideal accelerometer measures. Held still this is
    // (0,0,+9.81), not zero; in free fall it is zero, not -9.81. Written by
    // whichever plant is driving the sim.
    Vec3 specificForceEarth;

    float altitude;
    float verticalVelocity;
    // Noisy altitude for control (simulates baro / fusion output); truth is `altitude`
    float altitudeMeasured;

    // --- Sensed / estimated (what the flight core actually sees) ---
    flight::ImuSample imuMeasured;
    flight::Attitude attitudeEstimate;
    flight::SurfaceDemand surfaceDemand;
    flight::ServoCommand servoCommand;
    flight::FlightStatus flightStatus = flight::FlightStatus::Initializing;

    float motorOutput;
    float commandedThrottle;
    Vec3 commandedTorqueBody;  // N*m, body +z up (aligned with ENU at identity)

    float targetAltitude;
};
