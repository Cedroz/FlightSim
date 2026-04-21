#pragma once

#include <functional>

class Scheduler {
public:
    Scheduler(float frequencyHz);
    // `max_iterations` < 0 runs forever; otherwise stops after that many `loop()` calls.
    void run(std::function<void()> loop, int max_iterations = -1);

private:
    float intervalMs;
};