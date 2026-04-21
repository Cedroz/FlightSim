#pragma once

#include "Math3D.h"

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

struct SystemState {
    // --- 6-DOF state (Earth ENU: x east, y north, z up) ---
    Vec3 position;
    Vec3 velocity;
    Quat quaternion;

    // Derived / convenience (updated by physics each step)
    Orientation orientation;
    AngularVelocity angularVel;

    float altitude;
    float verticalVelocity;
    // Noisy altitude for control (simulates baro / fusion output); truth is `altitude`
    float altitudeMeasured;

    float motorOutput;
    float commandedThrottle;
    Vec3 commandedTorqueBody;  // N*m, body +z up (aligned with ENU at identity)

    float targetAltitude;
};
