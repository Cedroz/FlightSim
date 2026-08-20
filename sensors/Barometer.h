#pragma once
#include "Sensor.h"

// Barometric altitude model: noise plus a low-pass, matching the BMP280's
// behaviour closely enough to tune the altitude loop against. Truth stays in
// `state.altitude`; only `state.altitudeMeasured` is what control may read.
class Barometer : public Sensor {
public:
    void update(SystemState& state) override;

private:
    bool altFiltInit_ = false;
    float altFiltered_ = 0.0f;
};
