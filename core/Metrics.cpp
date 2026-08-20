#include "Metrics.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
namespace {

float percentile_sorted(std::vector<float> sorted, float p01) {
    if (sorted.empty()) {
        return 0.0f;
    }
    const float clamped = std::clamp(p01, 0.0f, 1.0f);
    const size_t idx =
        static_cast<size_t>(std::floor(clamped * static_cast<float>(sorted.size() - 1)));
    return sorted[idx];
}

}  // namespace

void MetricsCollector::mark_iteration_wall_start() {
    const auto now = std::chrono::steady_clock::now();
    if (have_prev_wall_) {
        const float ms = std::chrono::duration<float, std::milli>(now - prev_wall_).count();
        period_ms_.push_back(ms);
    }
    prev_wall_ = now;
    have_prev_wall_ = true;
}

void MetricsCollector::record_step(const SystemState& state, float sim_time_s, float target_alt_m,
                                   int step_index, float steady_state_begin_s) {
    const float roll_true = state.orientation.roll;
    const float pitch_true = state.orientation.pitch;

    if (sim_time_s >= steady_state_begin_s) {
        const float e = state.altitudeMeasured - target_alt_m;
        alt_abs_err_steady_.push_back(std::fabs(e));

        // Estimator quality: what the filter believes minus what is true.
        constexpr float kRad2Deg = 57.2957795f;
        roll_est_err_deg_.push_back((state.attitudeEstimate.roll - roll_true) * kRad2Deg);
        pitch_est_err_deg_.push_back((state.attitudeEstimate.pitch - pitch_true) * kRad2Deg);
    }

    const float roll = roll_true;
    const float pitch = pitch_true;
    if (std::fabs(roll) < kAngleBandRad_ && std::fabs(pitch) < kAngleBandRad_) {
        ++in_band_streak_;
        if (in_band_streak_ == kSettleConsecutive_ && settle_step_ < 0) {
            settle_step_ = step_index;  // first tick where 20 consecutive in-band samples end
        }
    } else {
        in_band_streak_ = 0;
    }
}

void MetricsCollector::print_report(float nominal_dt_s, float steady_state_begin_s) const {
    const float nominal_ms = nominal_dt_s * 1000.0f;

    printf("\n========== METRICS (host wall clock + simulation) ==========\n");
    printf("Nominal sim dt:        %.4f s (%.2f ms)\n", nominal_dt_s, nominal_ms);
    printf("Steady-state window:  sim time >= %.1f s (|alt_meas - target|)\n",
           steady_state_begin_s);

    if (period_ms_.size() < 2) {
        printf("Wall-clock periods:  (insufficient samples)\n");
    } else {
        double sum = 0.0;
        for (float p : period_ms_) {
            sum += static_cast<double>(p);
        }
        const double mean = sum / static_cast<double>(period_ms_.size());
        double var = 0.0;
        for (float p : period_ms_) {
            const double d = static_cast<double>(p) - mean;
            var += d * d;
        }
        const double stdev =
            period_ms_.size() > 1 ? std::sqrt(var / static_cast<double>(period_ms_.size() - 1))
                                  : 0.0;
        const auto [mn_it, mx_it] = std::minmax_element(period_ms_.begin(), period_ms_.end());

        std::vector<float> sorted = period_ms_;
        std::sort(sorted.begin(), sorted.end());
        const float p95 = percentile_sorted(sorted, 0.95f);
        const float p99 = percentile_sorted(sorted, 0.99f);

        size_t over_11ms = 0;
        size_t over_12ms = 0;
        for (float p : period_ms_) {
            if (p > 11.0f) {
                ++over_11ms;
            }
            if (p > 12.0f) {
                ++over_12ms;
            }
        }

        printf("Wall-clock period:    n=%zu samples (iteration-to-iteration)\n",
               period_ms_.size());
        printf("  mean_ms             %.4f\n", mean);
        printf("  stddev_ms           %.4f\n", stdev);
        printf("  min_ms / max_ms     %.4f / %.4f\n", *mn_it, *mx_it);
        printf("  p95_ms / p99_ms     %.4f / %.4f\n", p95, p99);
        printf("  > 11 ms ticks       %zu (%.3f%%)\n", over_11ms,
               100.0 * static_cast<double>(over_11ms) / static_cast<double>(period_ms_.size()));
        printf("  > 12 ms ticks       %zu (%.3f%%)\n", over_12ms,
               100.0 * static_cast<double>(over_12ms) / static_cast<double>(period_ms_.size()));

        std::vector<float> jitter;
        jitter.reserve(period_ms_.size());
        for (float p : period_ms_) {
            jitter.push_back(p - nominal_ms);
        }
        std::sort(jitter.begin(), jitter.end());
        const float j_max = jitter.empty() ? 0.0f : jitter.back();
        const float j_p95 = percentile_sorted(jitter, 0.95f);
        printf("Jitter vs nominal:    max (period - %.2f ms) = %.4f ms\n", nominal_ms, j_max);
        printf("                      p95 jitter = %.4f ms\n", j_p95);
    }

    if (alt_abs_err_steady_.empty()) {
        printf("Altitude |error|:     (no samples in steady window — extend run or lower "
               "steady_state_begin_s)\n");
    } else {
        double sum_e = 0.0;
        double sum_sq = 0.0;
        float mx = 0.0f;
        for (float a : alt_abs_err_steady_) {
            sum_e += static_cast<double>(a);
            sum_sq += static_cast<double>(a) * static_cast<double>(a);
            mx = std::max(mx, a);
        }
        const double n = static_cast<double>(alt_abs_err_steady_.size());
        const float mean_abs = static_cast<float>(sum_e / n);
        const float rmse = static_cast<float>(std::sqrt(sum_sq / n));
        printf("Altitude |error|:     n=%zu (measured vs target, steady window)\n",
               alt_abs_err_steady_.size());
        printf("  mean_abs_m          %.6f\n", mean_abs);
        printf("  rmse_m              %.6f\n", rmse);
        printf("  max_abs_m           %.6f\n", mx);
    }

    if (roll_est_err_deg_.empty()) {
        printf("Estimator error:      (no samples in steady window)\n");
    } else {
        auto stats = [](const std::vector<float>& v, float& mean_abs, float& rmse, float& mx) {
            double s = 0.0, sq = 0.0;
            mx = 0.0f;
            for (float e : v) {
                s += std::fabs(static_cast<double>(e));
                sq += static_cast<double>(e) * static_cast<double>(e);
                mx = std::max(mx, std::fabs(e));
            }
            const double n = static_cast<double>(v.size());
            mean_abs = static_cast<float>(s / n);
            rmse = static_cast<float>(std::sqrt(sq / n));
        };
        float rm = 0.0f, rr = 0.0f, rx = 0.0f, pm = 0.0f, pr = 0.0f, px = 0.0f;
        stats(roll_est_err_deg_, rm, rr, rx);
        stats(pitch_est_err_deg_, pm, pr, px);
        printf("Estimator error:      n=%zu (estimate - truth, steady window)\n",
               roll_est_err_deg_.size());
        printf("  roll  mean|e| / rmse / max_deg   %.4f / %.4f / %.4f\n", rm, rr, rx);
        printf("  pitch mean|e| / rmse / max_deg   %.4f / %.4f / %.4f\n", pm, pr, px);
        printf("  (yaw omitted: gyro-only, unbounded without a magnetometer)\n");
    }

    if (settle_step_ < 0) {
        printf("Attitude settle:      did not complete |roll|,|pitch| < 5 deg for %d consecutive "
               "ticks\n",
               kSettleConsecutive_);
    } else {
        const float t_settle = static_cast<float>(settle_step_) * nominal_dt_s;
        printf("Attitude settle:      criterion first met at tick %d (~%.3f s sim time)\n",
               settle_step_, t_settle);
        printf("  (|roll| and |pitch| < 5 deg for %d consecutive ticks)\n", kSettleConsecutive_);
    }

    printf("============================================================\n\n");
    fflush(stdout);
}
