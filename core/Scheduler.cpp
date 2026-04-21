#include "Scheduler.h"
#include "port/Platform.h"

#include <chrono>

Scheduler::Scheduler(float frequencyHz) {
    intervalMs = 1000.0f / frequencyHz;
}

void Scheduler::run(std::function<void()> loop, int max_iterations) {
    int count = 0;
    while (true) {
        auto start = std::chrono::high_resolution_clock::now();

        loop();

        auto end = std::chrono::high_resolution_clock::now();
        float elapsed = std::chrono::duration<float, std::milli>(end - start).count();

        if (elapsed < intervalMs) {
            port::sleep_ms(static_cast<unsigned>(intervalMs - elapsed));
        }

        ++count;
        if (max_iterations >= 0 && count >= max_iterations) {
            break;
        }
    }
}