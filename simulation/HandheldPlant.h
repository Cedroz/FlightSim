#pragma once

// A board held in your hand and tilted, rather than a vehicle in free flight.
//
// Why this exists: on a freely-accelerating multirotor, thrust is body-fixed and
// trims against gravity, so the accelerometer ends up pointing along body +z no
// matter how far the vehicle is banked. Bank angle is genuinely unobservable
// from accel alone in that regime -- see the note in README. A supported board
// has no such degeneracy: the only specific force is the hand holding it up, so
// gravity really is measurable, and the estimator can be scored honestly.
//
// This is also the exact case the hardware demo runs in: tilt the board, watch
// the elevons track. Validate here, then Phase 4 replays the same profile over
// serial to the real board.

#include "../core/SystemState.h"

class HandheldPlant {
public:
    // Prescribed tilt profile. Two incommensurate frequencies so roll and pitch
    // do not stay in lockstep and the estimator sees genuinely 2-axis motion.
    struct Profile {
        float rollAmpRad = 0.52f;    // ~30 deg
        float rollFreqHz = 0.13f;
        float pitchAmpRad = 0.35f;   // ~20 deg
        float pitchFreqHz = 0.19f;
    };

    HandheldPlant();
    explicit HandheldPlant(const Profile& profile);

    // Advance to absolute sim time `t` and write truth into `state`. Position and
    // velocity stay fixed: the board is held, not flying.
    void update(SystemState& state, float t, float dt);

private:
    Profile profile_;
    Quat prevQ_{};
    bool havePrev_ = false;
};
