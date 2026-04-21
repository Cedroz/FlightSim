#pragma once

// Portable hooks for time, sleep, and diagnostics. Host uses OS services; MCU
// skeleton uses stubs suitable for bare-metal bring-up (replace bodies later).

namespace port {

void sleep_ms(unsigned ms);

// Monotonic milliseconds since first call (host: steady clock; MCU: stub).
unsigned long uptime_ms();

// Single-line diagnostic (no heap). Host prints to stderr; MCU is no-op by default.
void debug_line(const char* msg);

}  // namespace port
