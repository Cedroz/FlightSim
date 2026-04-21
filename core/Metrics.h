#pragma once

#include "SystemState.h"

#include <chrono>
#include <vector>

// Collects wall-clock loop timing and simple control-quality stats over a finite
// host run (see `flightsim --bench`).
class MetricsCollector {
public:
    void mark_iteration_wall_start();

    // Call once per tick after physics; `sim_time_s` is simulation time at end of tick.
    void record_step(const SystemState& state, float sim_time_s, float target_alt_m, int step_index,
                     float steady_state_begin_s);

    void print_report(float nominal_dt_s, float steady_state_begin_s) const;

private:
    std::chrono::high_resolution_clock::time_point prev_wall_{};
    bool have_prev_wall_ = false;
    std::vector<float> period_ms_;
    std::vector<float> alt_abs_err_steady_;
    int settle_step_ = -1;
    int in_band_streak_ = 0;
    static constexpr float kAngleBandRad_ = 5.0f * 3.14159265f / 180.0f;
    static constexpr int kSettleConsecutive_ = 20;
};
