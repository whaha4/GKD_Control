#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <fstream>
#include <sstream>
#include <string>
#include <thread>
#include <utility>

namespace Gimbal {
// 单生产者（控制线程）和单消费者（文件线程）。磁盘阻塞时丢行，不堵塞控制。
class InfantryTunnelCsv {
    static constexpr unsigned capacity = 256;
    std::array<std::string, capacity> rows;
    std::atomic<unsigned> in{0}, out{0};
    std::atomic<bool> failed{false};
    unsigned lost = 0;
    std::ofstream stream;
    std::jthread worker;

    void write(std::stop_token stop) {
        using namespace std::chrono_literals;
        for (;;) {
            const bool quit = stop.stop_requested();
            auto i = out.load(std::memory_order_relaxed);
            const auto end = in.load(std::memory_order_acquire);
            if (i != end) {
                while (i != end) {
                    stream << rows[i];
                    i = (i + 1) % capacity;
                }
                out.store(i, std::memory_order_release);
                stream.flush();  // 整机退出在停机请求约 150 ms 后调用 _Exit
                if (!stream) failed.store(true);
            }
            if (quit) return;
            std::this_thread::sleep_for(25ms);
        }
    }

public:
    bool open(const char* path) {
        if (ready()) return false;
        stream.open(path);
        if (!stream) return false;
        worker = std::jthread([this](std::stop_token stop) { write(stop); });
        return true;
    }
    bool ready() const { return worker.joinable(); }
    bool healthy() const { return ready() && !failed.load() && !lost; }
    unsigned dropped() const { return lost; }
    void push(std::string line) {
        const auto i = in.load(std::memory_order_relaxed);
        const auto next = (i + 1) % capacity;
        if (next == out.load(std::memory_order_acquire)) {
            ++lost;
            return;
        }
        rows[i] = std::move(line);
        in.store(next, std::memory_order_release);
    }
};
} // namespace Gimbal
