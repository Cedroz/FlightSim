#include "elevon_mixer.h"

#include <algorithm>
#include <cmath>

namespace flight {
namespace {

std::uint16_t toPulse(float deflection, bool reverse, const MixerConfig& cfg) {
    if (!std::isfinite(deflection)) {
        return cfg.centerUs;
    }
    // Clamp before scaling: mixing two axes can sum past full scale, and letting
    // that through would trade roll authority for pitch authority silently.
    deflection = std::clamp(deflection, -1.0f, 1.0f);
    if (reverse) {
        deflection = -deflection;
    }

    const float us = static_cast<float>(cfg.centerUs) +
                     deflection * static_cast<float>(cfg.travelUs);
    const float clamped = std::clamp(us, static_cast<float>(cfg.minUs),
                                     static_cast<float>(cfg.maxUs));
    return static_cast<std::uint16_t>(clamped + 0.5f);
}

}  // namespace

ElevonMixer::ElevonMixer(const MixerConfig& cfg) : config(cfg) {}

ServoCommand ElevonMixer::mix(const SurfaceDemand& demand) const {
    const float left = demand.pitch + demand.roll + config.leftTrim;
    const float right = demand.pitch - demand.roll + config.rightTrim;

    ServoCommand cmd;
    cmd.leftUs = toPulse(left, config.reverseLeft, config);
    cmd.rightUs = toPulse(right, config.reverseRight, config);
    return cmd;
}

ServoCommand ElevonMixer::neutral() const {
    ServoCommand cmd;
    cmd.leftUs = toPulse(config.leftTrim, config.reverseLeft, config);
    cmd.rightUs = toPulse(config.rightTrim, config.reverseRight, config);
    return cmd;
}

}  // namespace flight
