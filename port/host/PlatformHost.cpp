#include "port/Platform.h"

#include <chrono>
#include <cstdio>
#include <thread>

namespace port {

void sleep_ms(unsigned ms) {
    std::this_thread::sleep_for(std::chrono::milliseconds(static_cast<int>(ms)));
}

unsigned long uptime_ms() {
    static const auto kStart = std::chrono::steady_clock::now();
    const auto now = std::chrono::steady_clock::now();
    return static_cast<unsigned long>(
        std::chrono::duration_cast<std::chrono::milliseconds>(now - kStart).count());
}

void debug_line(const char* msg) {
    if (!msg) {
        return;
    }
    std::fputs(msg, stderr);
    std::fputc('\n', stderr);
    std::fflush(stderr);
}

}  // namespace port
