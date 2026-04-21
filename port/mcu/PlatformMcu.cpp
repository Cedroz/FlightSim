#include "port/Platform.h"

#include <cstdint>

namespace {

// Rough busy-wait for bring-up when no SysTick HAL is linked yet.
void busy_spin_ms(unsigned ms) {
    for (unsigned i = 0; i < ms; ++i) {
        for (unsigned j = 0; j < 8000u; ++j) {
            volatile std::uint32_t x = j;
            (void)x;
        }
    }
}

}  // namespace

namespace port {

void sleep_ms(unsigned ms) {
    busy_spin_ms(ms);
}

unsigned long uptime_ms() {
    static unsigned long t = 0;
    return t++;
}

void debug_line(const char* /*msg*/) {}

}  // namespace port
