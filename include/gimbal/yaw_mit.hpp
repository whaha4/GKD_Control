#pragma once

#include "bubin_yaw.hpp"
#include <chrono>
#include <sstream>
#include <string>

namespace Gimbal::BubinYaw {
// Angles in degrees, except MIT position (rad) and rotor speed (rad/s).
// Access mutable state under Robot_set::bubin_mtx.
struct MitTrial {
    using Clock = std::chrono::steady_clock;
    using Time = Clock::time_point;
    enum Phase { idle, waiting, moving, settled, manual, cancelled };
    enum class Kind { absolute, relative };
    static constexpr float kp = 12.f, kd = 1.5f;
    static constexpr float max_step = 3.f, max_offset = 1.5f, jog_speed = 5.f;
    struct Input {
        float world, encoder_rad, relative, rotor_rad_s, world_rate, torque, wheel_peak;
        float stick, dt, pmax;
        bool up, middle;
    };
    struct Output {
        float position = 0, error = 0, rate = 0, estimate = 0;
        bool limited = false;
    };
    bool enabled = false;  // immutable after process startup
    bool active = false, ready = false;
    Phase phase = idle;
    float goal = 0, pending = 0;
    Output out{};
    Time last{}, stationary{}, deadline{}, quiet{}, requested{};
    bool cancel = false, remote = false, was_up = false, inhibit_stick = false;

    void reset() {
        active = ready = cancel = remote = was_up = inhibit_stick = false;
        phase = idle;
        last = stationary = deadline = quiet = requested = {};
        goal = pending = 0;
        out = {};
    }
    bool fresh(Time now) const {
        return active && now >= last && now - last < std::chrono::milliseconds(25);
    }
    void hold() {
        if (active) cancel = true;
        ready = false;
    }
    void disconnect() {
        if (remote && (phase == waiting || phase == moving)) hold();
    }
    // NUC code calls this directly. TCP and NUC use the same on-site confirm.
    bool request(Kind kind, float degrees, Time now, bool from_tcp = false) {
        if (!enabled || !ready || !fresh(now) || cancel || !std::isfinite(degrees) ||
            std::abs(degrees) > (kind == Kind::relative ? max_step : 180.f)) return false;
        const float world = wrap(goal - out.error);
        const float dest = kind == Kind::relative ? wrap(world + degrees) : degrees;
        if (std::abs(wrap(dest - world)) > max_step + .001f) return false;
        pending = dest;
        ready = false;
        phase = waiting;
        remote = from_tcp;
        requested = now;
        was_up = false;
        deadline = now + std::chrono::seconds(10);
        return true;
    }
    std::string command(const std::string &line, Time now, double elapsed) {
        if (!enabled) return "ERR MIT trial disabled\n";
        if (line == "YHOLD") { hold(); return "OK YHOLD\n"; }
        std::istringstream in(line);
        std::string op, kind, extra;
        float angle;
        double stamp;
        if (!(in >> op >> kind >> angle >> stamp) || in >> extra || op != "YPOS" ||
            (kind != "ABS" && kind != "REL") || !std::isfinite(angle))
            return "ERR invalid YPOS\n";
        if (!std::isfinite(stamp) || stamp < 0 || stamp > elapsed + .001 || elapsed - stamp > .15)
            return "ERR stale yaw telemetry\n";
        return request(kind == "REL" ? Kind::relative : Kind::absolute, angle, now, true)
            ? "OK YPOS\n" : "ERR MIT not ready or step exceeds 3 deg\n";
    }

    // No position ramp and no outer torque PID. Only the world error wraps.
    // Never wrap the multi-turn motor coordinate or add the mechanical zero twice.
    const char *tick(Time now, const Input &x) {
        using namespace std::chrono;
        if (!enabled || x.up == x.middle || !(x.dt > 0 && x.dt < .025f) ||
            (active && !fresh(now))) return "ID7 MIT 控制超时或模式无效";
        if (!std::isfinite(x.world) || !std::isfinite(x.encoder_rad) ||
            !(std::abs(x.stick) <= 1 && std::isfinite(x.pmax) && x.pmax > 0))
            return "ID7 MIT 姿态、编码器或遥控输入无效";
        if (!(std::abs(x.relative) < 8)) return "ID7 MIT 相对角达到 8 度或无效";
        if (!(std::abs(x.rotor_rad_s) < 55 * rad)) return "ID7 MIT 电机转速达到 55 度每秒或无效";
        if (!(std::abs(x.world_rate) < 55)) return "ID7 MIT 世界角速度达到 55 度每秒或无效";
        if (!(std::abs(x.torque) < 2.5f)) return "ID7 MIT 反馈力矩达到 2.5 Nm 或无效";
        if (!(x.wheel_peak >= 0 && x.wheel_peak < .25f)) return "ID7 MIT 轮速达到 0.25 m/s 或无效";
        if (!active) {
            if (x.stick != 0) return "ID7 MIT 进入前须回中";
            active = true;
            was_up = x.up;
            goal = x.world;
        }
        last = now;
        const bool still = std::abs(x.relative) < 1 && std::abs(x.rotor_rad_s) < 4 * rad &&
            std::abs(x.world_rate) < 4 && x.wheel_peak < .025f && x.stick == 0;
        const bool expired = phase == waiting && now >= deadline;
        if (cancel || expired || (x.up && !was_up && phase != waiting) ||
            (phase == waiting && (!still || (x.middle && !was_up)))) {
            goal = x.world;
            cancel = remote = false;
            inhibit_stick = x.stick != 0;
            phase = cancelled;
            stationary = {};
        }
        if (x.stick == 0) inhibit_stick = false;
        float rate = 0;
        if (x.middle && x.stick != 0 && !inhibit_stick) {
            if (phase != manual) goal = x.world;
            phase = manual;
            remote = false;
            rate = jog_speed * x.stick;
            goal = wrap(goal + rate * std::min(x.dt, .010f));
        } else if (phase == manual) {
            phase = idle;
        } else if (phase == waiting && x.middle) {
            if (std::abs(wrap(pending - x.world)) > max_step + .1f)
                return "ID7 MIT 确认时起点变化";
            goal = pending;
            phase = moving;
            deadline = now + seconds(3);
            quiet = {};
        }
        // With a 100 ms RC freshness window, this requires a post-request
        // upper-switch frame. A pre-existing change to middle cannot confirm.
        was_up = x.up && (phase != waiting || now - requested >= milliseconds(100));
        const float error = wrap(goal - x.world);
        if (!(std::abs(error) < 4)) return "ID7 MIT 世界角误差达到 4 度";
        const float delta = std::clamp(error, -max_offset, max_offset);
        const float position = x.encoder_rad + delta * rad;
        const float estimate = kp * delta * rad - kd * x.rotor_rad_s;
        if (!(std::abs(position) < x.pmax && std::abs(x.relative + delta) < 8))
            return "ID7 MIT 目标超出编码器或相对角范围";
        if (!(std::abs(estimate) < 1.5f)) return "ID7 MIT 估算力矩达到 1.5 Nm";
        out = {position, error, rate, estimate, delta != error};
        if (phase == moving) {
            if (now >= deadline) return "ID7 MIT 到位超时";
            if (!still || std::abs(error) > .5f) quiet = {};
            else if (quiet == Time{}) quiet = now;
            else if (now - quiet >= milliseconds(200)) {
                phase = settled;
                remote = false;
            }
        } else if (phase == settled && (!still || std::abs(error) > .5f)) phase = idle;
        if (!x.up || !still || std::abs(error) > .5f || phase == waiting) stationary = {};
        else if (stationary == Time{}) stationary = now;
        ready = stationary != Time{} && now - stationary >= milliseconds(300);
        return nullptr;
    }
};
}  // namespace Gimbal::BubinYaw
