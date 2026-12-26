#pragma once

#include <algorithm>
#include <chrono>
#include <cmath>
#include <sstream>
#include <string>

namespace Chassis {
    // Guarded by Robot_set::infantry_tunnel_mtx. Only a local startup option can enter bench mode.
    struct WheelBench {
        using Clock = std::chrono::steady_clock;
        bool enabled = false;
        bool ready = false;
        int wheel = -1;  // index in wheels_config, -1 means zero output on ALL wheels
        float speed = 0;
        Clock::time_point deadline{}, heartbeat{};

        void stop() {
            wheel = -1;
            speed = 0;
        }

        void update(Clock::time_point now, bool permitted, float limit) {
            ready = enabled && permitted;
            if (!ready || now >= deadline || now >= heartbeat || std::abs(speed) > limit)
                stop();
        }

        // Echo the most recent D timestamp. Delayed starts and buffered heartbeats
        // must not restart or extend a timed run after a network stall.
        std::string command(const std::string &line, Clock::time_point now,
                            double elapsed, float limit) {
            if (line == "WSTOP") {
                stop();
                return "OK WSTOP\n";
            }
            if (!enabled) return "ERR bench disabled\n";
            std::istringstream input(line);
            std::string op, extra;
            double stamp;
            if (!(input >> op >> stamp) || !std::isfinite(stamp) ||
                stamp < 0 || stamp > elapsed + 0.001 || elapsed - stamp > 0.18)
                return "ERR stale telemetry\n";
            update(now, ready, limit);
            if (!ready) return "ERR interlock\n";
            if (op == "WHEEL") {
                int index, ms;
                float v;
                if (!(input >> index >> v >> ms) || input >> extra ||
                    index < 0 || index >= 4 || !std::isfinite(v) ||
                    std::abs(v) < 0.01f || std::abs(v) > limit || ms < 200 || ms > 10000)
                    return "ERR wheel range\n";
                if (wheel >= 0) return "ERR busy\n";
                wheel = index;
                speed = v;
                deadline = now + std::chrono::milliseconds(ms);
            } else if (op != "WKEEP" || input >> extra || wheel < 0) {
                return "ERR inactive\n";
            }
            heartbeat = now + std::chrono::milliseconds(300);
            return "OK " + op + "\n";
        }
    };
}
