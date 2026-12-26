#pragma once

#include <atomic>
#include <chrono>
#include <cstdio>

namespace IO {
class LinkLog {
public:
    using Clock = std::chrono::steady_clock;

    bool failed() { return !offline.exchange(true); }
    bool timed_out(Clock::time_point now) {
        return now - last_frame >= std::chrono::seconds(1) && failed();
    }
    bool received(Clock::time_point now) {
        last_frame = now;
        return offline.load() && offline.exchange(false);
    }
    void check(const char *kind, const char *name) {
        if (timed_out(Clock::now()))
            std::fprintf(stderr, "%s[%s] offline: no valid frames for 1 s\n", kind, name);
    }
    void frame(const char *kind, const char *name) {
        if (received(Clock::now())) std::fprintf(stderr, "%s[%s] reconnected\n", kind, name);
    }

private:
    std::atomic<bool> offline{false};
    Clock::time_point last_frame = Clock::now();
};
}
