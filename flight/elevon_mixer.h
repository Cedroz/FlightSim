#pragma once

// Elevon mixing: two surfaces do the work of aileron plus elevator.
//   left  = pitch + roll
//   right = pitch - roll
// Both move together for pitch, opposite for roll. Output is pulse width in
// microseconds -- load it straight into TIM3 CCR1 / CCR2.

#include "flight_types.h"

namespace flight {

struct MixerConfig {
    std::uint16_t centerUs = 1500;   // neutral surface
    std::uint16_t travelUs = 400;    // +/- swing at full demand
    std::uint16_t minUs = 1000;      // hard endpoints; mechanical binding is real
    std::uint16_t maxUs = 2000;
    float leftTrim = 0.0f;           // normalized, added after mixing
    float rightTrim = 0.0f;
    bool reverseLeft = false;        // servos mounted mirrored: one must invert
    bool reverseRight = true;
};

class ElevonMixer {
public:
    explicit ElevonMixer(const MixerConfig& cfg = MixerConfig{});

    ServoCommand mix(const SurfaceDemand& demand) const;
    // Surfaces to neutral. What a failsafe commands, and what the servos should
    // hold before the estimator has converged.
    ServoCommand neutral() const;

    MixerConfig config;
};

}  // namespace flight
