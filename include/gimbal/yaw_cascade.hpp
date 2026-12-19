#pragma once

#include "bubin_yaw.hpp"
#include <chrono>
#include <sstream>
#include <string>

namespace Gimbal::BubinYaw {
// Normal B mode only. The gimbal thread advances both loops, the scope thread
// can only put a target in the mailbox. Caller holds Robot_set::bubin_mtx.
struct Cascade {
    using Clock = std::chrono::steady_clock;
    using Time = Clock::time_point;
    // A large following error can keep the chassis at full speed after ch0
    // returns to zero. Slow its return immediately. Only the brief, closing
    // part of that return may use the higher encoder trip threshold.
    struct ReleaseBrake {
        Time started{}, over_since{};
        float turn = 0;
        bool closing = false;
        int over_ms = 0;
        static constexpr auto window = std::chrono::milliseconds(400);
        static constexpr auto max_over = std::chrono::milliseconds(80);
        bool active() const { return turn != 0; }

        void observe(Time now, float rel_deg, float velocity, float normal_limit) {
            using namespace std::chrono;
            if (!active()) return;
            if (now < started || !std::isfinite(rel_deg) || !std::isfinite(velocity) ||
                (now - started >= window && std::abs(rel_deg) < 8 && std::abs(velocity) < 60)) {
                *this = {};
                return;
            }
            // Raw encoder angle, not the wrapped chassis error. Never extend
            // the trip threshold across a half turn or near the zero crossing.
            closing = now - started < window && rel_deg * turn > 0 && velocity * turn < 0 &&
                      std::abs(rel_deg) >= 15 && std::abs(rel_deg) < 180;
            if (!closing || std::abs(velocity) <= normal_limit) {
                over_since = {};
                over_ms = 0;
            } else {
                if (over_since == Time{}) over_since = now;
                over_ms = static_cast<int>(duration_cast<milliseconds>(now - over_since).count());
            }
        }
        bool sustained() const { return over_ms >= max_over.count(); }
        float limit(float normal, float peak) const {
            return closing && !sustained() ? peak : normal;
        }
        bool trip(float velocity, float normal, float peak) const {
            return !std::isfinite(velocity) || std::abs(velocity) >= peak ||
                   std::abs(velocity) > limit(normal, peak);
        }
    } release;
    enum Phase { holding, waiting, turning, settled, manual, cancelled };
    enum class Kind { absolute, relative };
    bool active = false, ready = false, from_tcp = false, stop = false;
    bool seen_up = false, was_up = false, inhibit = false, saturated = false;
    Phase phase = holding;
    Time last{}, stationary{}, requested{}, deadline{}, quiet{};
    float world = 0, goal = 0, pending = 0, stick_rate = 0;
    float error = 0, rate = 0, rate_error = 0, integral = 0, torque = 0, direction = 0;
    struct Input {
        float angle, gyro_rad_s, stick, dt;
        bool up, middle, neutral, still;
    };
    void reset() { *this = {}; }
    void hold() { stop = active; ready = false; }
    void disconnect() {
        if (from_tcp && (phase == waiting || phase == turning)) hold();
    }
    bool request(Kind kind, float degrees, Time now, bool tcp = false) {
        using namespace std::chrono;
        if (!active || !ready || stop || now < last || now - last >= milliseconds(25) ||
            !(std::abs(degrees) <= 180)) return false;
        pending = kind == Kind::absolute ? degrees : wrap(world + degrees);
        direction = kind == Kind::relative ? degrees : wrap(pending - world);
        ready = seen_up = false;
        from_tcp = tcp;
        phase = waiting;
        requested = now;
        deadline = now + seconds(10);
        return true;
    }
    std::string command(const std::string &line, Time now, double elapsed) {
        if (line == "YHOLD") { hold(); return "OK YHOLD\n"; }
        std::istringstream in(line);
        std::string op, kind, extra;
        float degrees;
        double stamp;
        if (!(in >> op >> kind >> degrees >> stamp) || in >> extra || op != "YGO" ||
            (kind != "ABS" && kind != "REL") || !(std::abs(degrees) <= 180))
            return "ERR YGO ABS|REL degrees timestamp\n";
        if (!(stamp >= 0 && stamp <= elapsed + .001 && elapsed - stamp <= .15))
            return "ERR stale yaw telemetry\n";
        return request(kind == "ABS" ? Kind::absolute : Kind::relative, degrees, now, true)
            ? "OK YGO\n" : "ERR yaw cascade not ready\n";
    }
    void capture(Phase next) {
        phase = next;
        goal = world;
        rate = stick_rate = integral = 0;
        from_tcp = false;
        quiet = stationary = {};
    }
    template<class Tune>
    const char *step(const Tune &p, Time now, const Input &x) {
        using namespace std::chrono;
        if (!(x.dt > 0 && x.dt < .025f) ||
            (active && (now < last || now - last >= milliseconds(25))))
            return "ID7 串级控制周期超时";
        if (!std::isfinite(x.angle) || !std::isfinite(x.gyro_rad_s) || !(std::abs(x.stick) <= 1))
            return "ID7 串级反馈无效";
        last = now;
        world = x.angle;
        const float dt = std::min(.010f, x.dt);
        const float vmax = p.yaw_rate_limit;
        const float accel = p.yaw_accel_deg_s2;
        const float limit = std::min(p.yaw_tau_limit, p.yaw_max_torque_nm);
        if (!(vmax >= 5 && vmax <= 360 && accel > 0 && p.yaw_angle_kp > 0 && p.yaw_rate_kp > 0 &&
              p.yaw_rate_ki >= 0 && limit >= 0)) return "ID7 串级参数无效";
        if (!active) {
            active = true;
            was_up = x.up;
            capture(holding);
        }
        const bool still = x.neutral && x.still && x.stick == 0 && std::abs(x.gyro_rad_s) < 4 * rad;
        const bool abort_wait = phase == waiting &&
            (!still || now >= deadline || (!x.up && !(x.middle && seen_up)));
        const bool abort_turn = phase == turning && (!x.middle || !x.neutral || now >= deadline);
        if (stop || abort_wait || abort_turn || (x.up && !was_up)) {
            inhibit = stop && x.stick != 0;
            stop = false;
            capture(cancelled);
        }
        if (x.stick == 0) inhibit = false;
        was_up = x.up;
        if (phase == waiting) {
            // The pre-command switch frame cannot authorize a turn.
            if (x.up && now - requested >= milliseconds(100)) seen_up = true;
            if (x.middle && seen_up) {
                phase = turning;
                goal = pending;
                rate = integral = 0;
                quiet = {};
                deadline = now + duration_cast<Clock::duration>(
                    duration<float>(4 + 2 * std::abs(wrap(goal - world)) / vmax + vmax / accel));
            }
        }
        // Manual yaw takes priority. Limit how far the integrated reference
        // can run ahead of the IMU. On release brake and hold the measured angle.
        if (!x.up && !inhibit && x.stick != 0) {
            if (phase != manual) capture(manual);
            const float requested_rate = x.stick * vmax;
            if (requested_rate * stick_rate < 0) capture(manual);
            stick_rate += std::clamp(requested_rate - stick_rate, -accel*dt, accel*dt);
            stick_rate = std::clamp(stick_rate, -vmax, vmax);
            const float lead = wrap(goal + stick_rate * dt - world);
            goal = wrap(world + std::clamp(lead, -8.f, 8.f));
        } else if (phase == manual) {
            const float measured = x.gyro_rad_s / rad;
            if (x.middle && x.stick == 0 && std::abs(measured) >= 120 && measured * stick_rate > 0)
                release = {now, {}, measured};
            capture(holding);
        }
        if (phase != holding || !x.middle) release = {};

        error = wrap(goal - world);
        // Near the antipode, IMU noise must not reverse a requested half turn.
        if (phase == turning && std::abs(error) > 175 && error * direction < 0)
            error += std::copysign(360.f, direction);
        // Position P -> bounded world rate. Reduce the reference immediately
        // during braking, and slew increases only. No queued trajectory.
        const float desired = std::clamp(stick_rate + p.yaw_angle_kp * error, -vmax, vmax);
        if (desired * rate < 0) rate = 0;
        if (std::abs(desired) <= std::abs(rate)) rate = desired;
        else rate += std::clamp(desired - rate, -accel*dt, accel*dt);
        rate_error = rate - x.gyro_rad_s / rad;
        const float err_rad_s = rate_error * rad;
        const float proportional = p.yaw_rate_kp * err_rad_s;
        const float cap = std::min(.25f, limit);
        if (p.yaw_rate_ki == 0 || !limit || std::abs(rate) < 1) integral = 0;
        else {
            if (rate * integral < 0) integral = 0;
            integral = std::clamp(integral, -cap, cap);
            const float raw = proportional + integral;
            if (std::abs(raw) < limit || raw * err_rad_s < 0)
                integral = std::clamp(integral + p.yaw_rate_ki * err_rad_s * dt, -cap, cap);
        }
        torque = std::clamp(proportional + integral, -limit, limit);
        saturated = std::abs(proportional + integral) >= limit;
        if (!std::isfinite(torque)) return "ID7 串级输出无效";
        const bool at_rest = still && std::abs(error) <= .5f;
        if (phase == turning) {
            if (!at_rest) quiet = {};
            else if (quiet == Time{}) quiet = now;
            else if (now - quiet >= milliseconds(200)) {
                phase = settled;
                from_tcp = false;
            }
        } else if (phase == settled && !at_rest) phase = holding;
        if (!at_rest || !x.up || phase == waiting || !limit) stationary = {};
        else if (stationary == Time{}) stationary = now;
        ready = stationary != Time{} && now - stationary >= milliseconds(300);
        return nullptr;
    }
};
} // namespace Gimbal::BubinYaw
