#pragma once
#include "Sensor.h"

class IMU : public Sensor {
public:
    void update(SystemState& state) override;

private:
    bool altFiltInit_ = false;
    float altFiltered_ = 0.0f;
};
