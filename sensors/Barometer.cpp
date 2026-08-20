#include "Barometer.h"

#if !defined(FLIGHTSIM_PLATFORM_MCU)
#include <random>

namespace {

thread_local std::mt19937 gGen{std::random_device{}()};
// Baro-like noise before low-pass (m, 1-sigma)
std::normal_distribution<float> gAltNoise{0.0f, 0.028f};

}  // namespace

#endif

void Barometer::update(SystemState& state) {
#if defined(FLIGHTSIM_PLATFORM_MCU)
    state.altitudeMeasured = state.altitude;
#else
    const float raw = state.altitude + gAltNoise(gGen);
    if (!altFiltInit_) {
        altFiltered_ = raw;
        altFiltInit_ = true;
    } else {
        const float a = 0.085f;  // LPF ~200 ms; keeps PID D-term from thrashing on baro speckle
        altFiltered_ += a * (raw - altFiltered_);
    }
    state.altitudeMeasured = altFiltered_;
#endif
}
