#pragma once

// Single source for dynamics + control trim (keep in sync with integrator)
namespace Vehicle {
constexpr float kMass = 1.0f;
constexpr float kGravity = 9.81f;
constexpr float kThrustPerUnitThrottle = 10.0f;

constexpr float kIx = 0.012f;
constexpr float kIy = 0.012f;
constexpr float kIz = 0.024f;

constexpr float kAngDamp = 0.008f;

// Horizontal linear drag (1/s) on vx, vy only — removes perpetual sideways drift with no lat controller
constexpr float kLinDragHorizontal = 0.06f;

inline float hoverThrottle01() { return kGravity / kThrustPerUnitThrottle; }
}  // namespace Vehicle
