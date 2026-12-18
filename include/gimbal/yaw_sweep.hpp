#pragma once

#include <algorithm>
#include <chrono>
#include <cmath>
#include <sstream>
#include <string>

namespace Gimbal::BubinYaw {
// All accesses except the immutable startup flag are under Robot_set::bubin_mtx.
// The network can request a fixed experiment, never supply its trajectory or gains.
struct Sweep {
    using Clock = std::chrono::steady_clock;
    using Time = Clock::time_point;
    enum Phase { idle, waiting, running, done, aborted };
    bool enabled = false, follow = false, ready = false, cancel = false;
    Phase phase = idle;
    Time heartbeat{}, requested{}, start{}, last{};
    int completed = 0;
    float origin = 0, target = 0, rate = 0;
    float last_score = -1, best_score = -1, best_kp = 0, best_damp = 0;
    double loss = 0, seconds = 0;
    float overshoot = 0, residual = 0;
    bool positive = false, negative = false;
    float follow_tail = 0;
    bool wheels_moved = false;

    bool active() const { return phase == waiting || phase == running; }
    bool allow_follow(Time now) const {
        return enabled && follow && phase == running && !cancel && now < heartbeat &&
               now - last < std::chrono::milliseconds(30);
    }
    float kp() const { return 12.f + 4.f * (completed / 3); }
    float damp() const { return 0.5f + 0.3f * (completed % 3); }

    template<class Tune> void override_gains(Tune &t) const {
        if (phase != running) return;
        t.yaw_pos_kp = kp();
        t.yaw_damp_nm_s_per_rad = damp();
        t.yaw_ki = 0;
        t.yaw_max_torque_nm = std::min(1.5f, t.yaw_max_torque_nm);
    }

    void stop() {
        ready = false;
        if (active()) cancel = true;
    }
    void locked() {
        stop();
        if (enabled) phase = aborted;
    }

    std::string command(const std::string &line, Time now, double elapsed) {
        if (line == "YSTOP") {
            stop();
            return "OK YSTOP\n";
        }
        if (!enabled) return "ERR yaw bench disabled\n";
        std::istringstream in(line);
        std::string op, extra;
        double stamp;
        if (!(in >> op >> stamp) || in >> extra || !std::isfinite(stamp) ||
            stamp < 0 || stamp > elapsed + .001 || elapsed - stamp > .15)
            return "ERR stale yaw telemetry\n";
        if (op == (follow ? "YFSTART" : "YSTART")) {
            if (!ready || active()) return "ERR yaw not ready\n";
            wheels_moved = false;
            follow_tail = 0;
            ready = cancel = positive = negative = false;
            completed = 0;
            loss = seconds = overshoot = residual = 0;
            last_score = best_score = -1;
            best_kp = best_damp = 0;
            phase = waiting;
            requested = now;
        } else if (op != "YKEEP" || !active() || cancel || now >= heartbeat) {
            return "ERR yaw inactive\n";
        }
        heartbeat = now + std::chrono::milliseconds(250);
        return "OK " + op + "\n";
    }

    struct Input {
        bool safe, up, middle;
        float world, relative, velocity, gyro, torque, command;
        float wheel_peak = 0;
    };

    // Return a reason for immediate latched shutdown in the gimbal thread.
    const char *tick(Time now, Input x) {
        if (!enabled) return nullptr;
        const bool sane = x.safe && std::isfinite(x.world) && x.wheel_peak < (follow ? .25f : .04f) &&
            std::abs(x.relative) < 8 && std::abs(x.velocity) < 55 &&
            std::abs(x.gyro) < 55 && std::abs(x.torque) < 2.5f;
        const bool still = sane && x.wheel_peak < .025f && std::abs(x.relative) < 1 &&
            std::abs(x.velocity) < 4 && std::abs(x.gyro) < 4 &&
            std::abs(std::remainder(x.command - x.world, 360.f)) < .5f;
        ready = phase != aborted && !active() && still && x.up;
        if (!active()) return nullptr;
        if (cancel || now >= heartbeat) return "ID7 自动整定中止或心跳超时";
        if (!sane) return "ID7 自动整定联锁或反馈超限";
        if (phase == waiting) {
            if (!still || (!x.up && !x.middle) || now - requested >= std::chrono::seconds(10))
                return "ID7 等待确认超时或姿态变化";
            if (x.up) return nullptr;
            phase = running;
            start = last = now;
            origin = target = x.command;
        }
        const double dt = std::chrono::duration<double>(now - last).count();
        last = now;
        if (!x.middle || dt > .030 || now - requested > std::chrono::seconds(70))
            return "ID7 拨杆中止或整定超时";
        const float displacement = std::remainder(x.world - origin, 360.f);
        if (std::abs(displacement) >= 6 || std::abs(std::remainder(target - x.world, 360.f)) >= 4)
            return "ID7 整定偏差超限";

        // Four 1.5 s legs: 0 -> +3 -> 0 -> -3 -> 0 degrees. Each begins with
        // a 0.4 s smoothstep, followed by a 1.1 s hold. Score on the NUC clock.
        double elapsed = std::chrono::duration<double>(now - start).count();
        if (elapsed >= 6) {
            if (follow && (!wheels_moved || follow_tail > 1.5f || x.wheel_peak > .04f))
                return "ID7 底盘未跟随或未回稳，停止搜索";
            if (!positive || !negative || residual > .8f || std::abs(displacement) > .6f ||
                std::abs(x.velocity) > 5 || std::abs(x.gyro) > 5 || seconds < 5.9)
                return "ID7 响应不足或未回稳，停止搜索";
            last_score = static_cast<float>(std::sqrt(loss / seconds)) + .6f * overshoot +
                         residual + .25f * follow_tail;
            if (best_score < 0 || last_score < best_score) {
                best_score = last_score;
                best_kp = kp();
                best_damp = damp();
            }
            target = origin;
            rate = 0;
            if (++completed == 9) {
                phase = done;
                return nullptr;
            }
            start = now;
            loss = seconds = overshoot = residual = 0;
            positive = negative = false;
            follow_tail = 0;
            wheels_moved = false;
            elapsed = 0;
        }
        constexpr float points[] = {0, 3, 0, -3, 0};
        const int leg = static_cast<int>(elapsed / 1.5);
        const float t = static_cast<float>(elapsed - 1.5 * leg);
        const float u = std::min(1.f, t / .4f);
        const float delta = points[leg + 1] - points[leg];
        const float offset = points[leg] + delta * u * u * (3 - 2 * u);
        target = std::remainder(origin + offset, 360.f);
        rate = delta * 15 * u * (1 - u);
        const float error = displacement - offset;
        loss += dt * (error * error + .0004f * x.gyro * x.gyro + .01f * x.torque * x.torque);
        seconds += dt;
        if (t >= .4f) {
            overshoot = std::max(overshoot, delta > 0 ? error : -error);
            if (leg == 0 && displacement > 1.5f) positive = true;
            if (leg == 2 && displacement < -1.5f) negative = true;
        }
        if (t >= 1.25f) residual = std::max(residual, std::abs(error));
        if (follow) {
            // Let the chassis catch up. Judge residual alignment only in the final
            // 250 ms, never treat nonzero motor speed at release as yaw overshoot.
            wheels_moved |= x.wheel_peak > .01f;
            if (t >= 1.25f) follow_tail = std::max(follow_tail, std::abs(x.relative));
        }
        return nullptr;
    }
};
}
