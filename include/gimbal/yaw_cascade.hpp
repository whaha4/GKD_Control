#pragma once

#include "bubin_yaw.hpp"
#include <chrono>
#include <cmath>
#include <numbers>
#include <sstream>
#include <string>

namespace Gimbal::BubinYaw {
// Normal B mode only. The gimbal thread advances both loops, the scope thread
// can only put a target in the mailbox. Caller holds Robot_set::bubin_mtx.
struct Cascade {
    static constexpr float max_world_rate = 2000.f; // °/s, command only, independent of encoder trip
    static constexpr float max_accel = 5000.f;      // °/s²
    using Clock = std::chrono::steady_clock;
    using Time = Clock::time_point;
    // ID7 reports shaft position and velocity from the same CAN frame.
    // Differentiate only distinct receive timestamps. The independent trip
    // continues to use the unfiltered velocity, even when the estimate is invalid.
    struct RotorMotion {
        Time sample{}, anchor{};
        float position = 0, last_speed = 0, diff = 0, predicted = 0;
        bool diff_valid = false;
        void observe(Time stamp, float angle, float speed) {
            using namespace std::chrono;
            if (!std::isfinite(angle) || !std::isfinite(speed) || stamp == Time{}) {
                *this = {};
                return;
            }
            if (sample == stamp) return;
            if (sample == Time{} || stamp < sample || stamp - sample >= 25ms) {
                sample = anchor = stamp;
                position = angle;
                last_speed = predicted = speed;
                diff_valid = false;
                diff = 0;
                return;
            }
            const float dt = duration<float>(stamp - sample).count();
            const float accel = (speed - last_speed) / dt;
            // Extrapolate only outward acceleration over the next two ticks.
            const float extra = std::clamp(accel * .010f, -80.f, 80.f);
            predicted = speed + (extra * speed > 0 ? extra : 0.f);
            sample = stamp;
            last_speed = speed;
            const auto elapsed = stamp - anchor;
            if (elapsed >= 7ms) {
                diff_valid = elapsed < 25ms;
                diff = diff_valid ? wrap(angle - position) / duration<float>(elapsed).count() : 0.f;
                anchor = stamp;
                position = angle;
            }
        }
    } rotor;
    float base_filtered = 0, ripple = 0, rel_budget = 0, torque_scale = 1;
    float planned_accel = 0, output_limit = 0;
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
    bool drive_guard = false, reverse_brake = false;
    Time brake_started{};
    enum Phase { holding, waiting, turning, settled, manual, cancelled, oscillating };
    enum class Kind { absolute, relative };
    bool active = false, ready = false, from_tcp = false, stop = false;
    bool seen_up = false, was_up = false, inhibit = false, saturated = false;
    Phase phase = holding;
    Time last{}, stationary{}, requested{}, deadline{}, quiet{};
    float world = 0, goal = 0, pending = 0, stick_rate = 0;
    float pending_pitch = 0, head_pitch_delta = 0; // 联动目标附带的相对 pitch 变化（°）
    float error = 0, rate = 0, rate_error = 0, integral = 0, torque = 0, direction = 0;
    // 外环积分单位 °/s。内环 D 对 IMU 反馈做微分，目标跳变不产生微分冲击。
    float angle_integral = 0, prev_goal = 0, gyro_prev = 0, gyro_accel = 0;
    float angle_d = 0, rate_d_nm = 0;
    bool goal_valid = false, rate_deriv_valid = false;
    // Freeze the center on S2 confirmation. Only advance phase after that sample.
    bool osc_pending = false, rel_limited = false;
    float osc_amp = 0, osc_period = 0, osc_center = 0, osc_ramp_s = 0, osc_ff = 0;
    Time osc_start{};
    float follow_scale() const {
        // A short, small sine reverses before the base can catch up.
        if (phase != oscillating || osc_amp > 45.f) return 1.f;
        return std::clamp(.5f * osc_period, .5f, 1.f);
    }
    struct Input {
        float angle, gyro_rad_s, stick, dt;
        bool up, middle, neutral, still;
        float rotor_deg_s, chassis_deg_s, trip_deg_s;
        Time encoder_stamp{};
        float encoder_angle = 0;
    };
    void reset() { *this = {}; }
    void hold() { stop = active; ready = false; }
    void disconnect() {
        if (from_tcp && (phase == waiting || phase == turning || phase == oscillating)) hold();
    }
    bool request(Kind kind, float degrees, Time now, bool tcp = false, float head_pitch = 0.f) {
        using namespace std::chrono;
        if (!active || !ready || stop || now < last || now - last >= milliseconds(25) ||
            !(std::abs(degrees) <= 180) || !(std::abs(head_pitch) <= 30.f)) return false;
        pending = kind == Kind::absolute ? degrees : wrap(world + degrees);
        pending_pitch = kind == Kind::relative ? head_pitch : 0.f;
        direction = kind == Kind::relative ? degrees : wrap(pending - world);
        osc_pending = false;
        osc_amp = osc_period = osc_center = 0;
        ready = seen_up = false;
        from_tcp = tcp;
        phase = waiting;
        requested = now;
        deadline = now + seconds(10);
        return true;
    }
    // 周期往复：振幅 0.5..180°，周期 0.5..120 s。确认流程与 YGO 相同。
    bool request_osc(float amplitude, float period_s, Time now, bool tcp = true) {
        using namespace std::chrono;
        if (!active || !ready || stop || now < last || now - last >= milliseconds(25) ||
            !std::isfinite(amplitude) || !(std::abs(amplitude) <= 180.f) ||
            !(std::abs(amplitude) >= 0.5f) || !std::isfinite(period_s) ||
            !(period_s >= 0.5f && period_s <= 120.f)) return false;
        osc_pending = true;
        osc_amp = std::abs(amplitude);
        osc_period = period_s;
        osc_center = world; // preview only, recaptured at execution
        pending = osc_amp;
        pending_pitch = 0;
        direction = 0;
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
        float degrees = 0, pitch = 0;
        double stamp = 0;
        if (!(in >> op)) return "ERR YGO ABS|REL degrees timestamp\n";
        if (op == "YMOVE") {
            if (!(in >> kind >> degrees >> pitch >> stamp) || in >> extra || kind != "REL" ||
                !(std::abs(degrees) <= 180) || !(std::abs(pitch) <= 30.f))
                return "ERR YMOVE REL yaw_deg pitch_deg timestamp\n";
            if (!(stamp >= 0 && stamp <= elapsed + .001 && elapsed - stamp <= .15))
                return "ERR stale yaw telemetry\n";
            return request(Kind::relative, degrees, now, true, pitch)
                ? "OK YMOVE\n" : "ERR yaw cascade not ready\n";
        }
        if (op == "YOSC") {
            float amplitude = 0, period = 0;
            if (!(in >> amplitude >> period >> stamp) || in >> extra)
                return "ERR YOSC amplitude_deg period_s timestamp\n";
            if (!(stamp >= 0 && stamp <= elapsed + .001 && elapsed - stamp <= .15))
                return "ERR stale yaw telemetry\n";
            if (!std::isfinite(amplitude) || !(std::abs(amplitude) <= 180.f) ||
                !(std::abs(amplitude) >= 0.5f) || !std::isfinite(period) ||
                !(period >= 0.5f && period <= 120.f))
                return "ERR YOSC amplitude_deg period_s timestamp\n";
            return request_osc(amplitude, period, now, true)
                ? "OK YOSC\n" : "ERR yaw cascade not ready\n";
        }
        if (!(in >> kind >> degrees >> stamp) || in >> extra || op != "YGO" ||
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
        planned_accel = 0;
        angle_integral = 0;
        angle_d = gyro_accel = rate_d_nm = 0;
        goal_valid = rate_deriv_valid = false;
        from_tcp = false;
        quiet = stationary = {};
        pending_pitch = 0;
        head_pitch_delta = 0;
        osc_pending = false;
    }
    template<class Tune>
    const char *step(const Tune &p, Time now, const Input &x) {
        using namespace std::chrono;
        // The cascade runs at 5 ms. A missed sample is a real control fault,
        // while all tuning limits are checked here before any torque is sent.
        if (!(x.dt > 0 && x.dt < .025f) ||
            (active && (now < last || now - last >= milliseconds(25))))
            return "ID7 yaw ??????";
        if (!std::isfinite(x.angle) || !std::isfinite(x.gyro_rad_s) ||
            !std::isfinite(x.stick) || std::abs(x.stick) > 1.f ||
            !std::isfinite(x.rotor_deg_s) || !std::isfinite(x.chassis_deg_s) ||
            !std::isfinite(x.trip_deg_s) || x.trip_deg_s <= 0.f ||
            !std::isfinite(x.encoder_angle))
            return "ID7 yaw ????";
        last = now;
        world = x.angle;
        const float dt = std::min(.010f, x.dt);
        // Keep the raw encoder observation for diagnostics and lock reports.
        // It never participates in the normal command path.
        rotor.observe(x.encoder_stamp, x.encoder_angle, x.rotor_deg_s);

        const float vmax = p.yaw_rate_limit;
        const float accel = p.yaw_accel_deg_s2;
        const float limit = std::min(p.yaw_tau_limit, p.yaw_max_torque_nm);
        if (!(vmax >= 5.f && vmax <= max_world_rate) ||
            !(accel >= 10.f && accel <= max_accel) ||
            !(p.yaw_angle_kp >= 0.f && p.yaw_angle_ki >= 0.f && p.yaw_angle_kd >= 0.f) ||
            !(p.yaw_rate_kp >= 0.f && p.yaw_rate_ki >= 0.f && p.yaw_rate_kd >= 0.f) ||
            !(limit > 0.f && limit <= 10.f))
            return "ID7 yaw ????";

        if (!active) {
            active = true;
            was_up = x.up;
            capture(holding);
        }

        const bool still = x.neutral && x.still && x.stick == 0.f &&
                           std::abs(x.gyro_rad_s) < 4.f * rad;
        const bool abort_wait = phase == waiting &&
            (!still || now >= deadline || (!x.up && !(x.middle && seen_up)));
        const bool abort_turn = (phase == turning || phase == oscillating) &&
            (!x.middle || !x.neutral || (phase == turning && now >= deadline));
        if (stop || abort_wait || abort_turn || (x.up && !was_up)) {
            inhibit = stop && x.stick != 0.f;
            stop = false;
            capture(cancelled);
        }
        if (x.stick == 0.f) inhibit = false;
        was_up = x.up;

        if (phase == waiting) {
            if (x.up && now - requested >= milliseconds(100)) seen_up = true;
            if (x.middle && seen_up) {
                if (osc_pending) {
                    osc_pending = false;
                    phase = oscillating;
                    osc_start = now;
                    osc_center = goal = world;
                    rate = stick_rate = integral = angle_integral = 0.f;
                    goal_valid = rate_deriv_valid = false;
                    osc_ff = 0.f;
                    quiet = {};
                } else {
                    phase = turning;
                    goal = pending;
                    rate = integral = angle_integral = 0.f;
                    goal_valid = rate_deriv_valid = false;
                    head_pitch_delta = pending_pitch;
                    pending_pitch = 0.f;
                    quiet = {};
                    deadline = now + duration_cast<Clock::duration>(
                        duration<float>(4.f + 2.f * std::abs(wrap(goal - world)) / vmax +
                                        vmax / accel));
                }
            }
        }

        // Manual mode is a direct world-rate command. Releasing the stick
        // immediately captures the measured angle and commands zero rate.
        bool manual = false;
        if (!x.up && !inhibit && x.stick != 0.f) {
            manual = true;
            if (phase != Phase::manual) capture(Phase::manual);
            const float requested_rate = x.stick * vmax;
            if (requested_rate * stick_rate < 0.f) stick_rate = 0.f;
            stick_rate += std::clamp(requested_rate - stick_rate, -accel * dt, accel * dt);
            stick_rate = std::clamp(stick_rate, -vmax, vmax);
            goal = world;
        } else if (phase == Phase::manual) {
            capture(Phase::holding);
        }

        if (phase == Phase::oscillating) {
            const double elapsed_s = duration<double>(now - osc_start).count();
            const double omega = 2.0 * std::numbers::pi / std::max(.5f, osc_period);
            goal = wrap(osc_center + osc_amp *
                static_cast<float>(std::sin(omega * elapsed_s)));
        }
        if (phase == Phase::holding || phase == Phase::cancelled || phase == Phase::settled)
            goal = world;

        const float gyro_deg_s = x.gyro_rad_s / rad;
        const bool has_prev_goal = goal_valid;
        const float goal_rate = has_prev_goal
            ? std::clamp(wrap(goal - prev_goal) / std::max(x.dt, .001f), -vmax, vmax)
            : 0.f;
        prev_goal = goal;
        goal_valid = true;
        error = wrap(goal - world);
        if (phase == Phase::turning && std::abs(error) > 175.f && error * direction < 0.f)
            error += std::copysign(360.f, direction);

        // Outer position PID produces a world-rate target. Manual mode bypasses
        // the position error and feeds its stick-rate target directly.
        angle_d = has_prev_goal ? p.yaw_angle_kd * (goal_rate - gyro_deg_s) : 0.f;
        float desired_rate = manual ? stick_rate : p.yaw_angle_kp * error + angle_d;
        if (!manual && phase == Phase::oscillating)
            desired_rate += goal_rate;
        if (!manual && p.yaw_angle_ki > 0.f && phase != Phase::waiting &&
            phase != Phase::holding && phase != Phase::cancelled) {
            angle_integral = std::clamp(angle_integral + p.yaw_angle_ki * error * dt,
                                        -vmax, vmax);
            desired_rate += angle_integral;
        } else {
            angle_integral = 0.f;
        }
        desired_rate = std::clamp(desired_rate, -vmax, vmax);

        // One acceleration ramp is shared by manual and position commands.
        if (desired_rate * rate < 0.f) rate = 0.f;
        rate += std::clamp(desired_rate - rate, -accel * dt, accel * dt);
        rate = std::clamp(rate, -vmax, vmax);
        stick_rate = manual ? stick_rate : 0.f;

        // Inner world-speed PID. The derivative is taken from measured IMU
        // acceleration and low-passed once. There is no encoder-derived
        // pre-limit, prediction, hidden brake or torque scaling in this path.
        rate_error = rate - gyro_deg_s;
        if (!rate_deriv_valid) {
            gyro_accel = 0.f;
            rate_deriv_valid = true;
        } else {
            gyro_accel = (.020f * gyro_accel + (x.gyro_rad_s - gyro_prev)) /
                         (.020f + std::max(x.dt, .001f));
        }
        gyro_prev = x.gyro_rad_s;
        rate_d_nm = -p.yaw_rate_kd * gyro_accel;
        rate_d_nm = std::clamp(rate_d_nm, -limit, limit);
        const float proportional = p.yaw_rate_kp * rate_error * rad;
        const float raw = proportional + rate_d_nm + integral;
        if (p.yaw_rate_ki > 0.f && std::abs(rate) >= 1.f &&
            (std::abs(raw) < limit || raw * rate_error < 0.f)) {
            integral = std::clamp(integral + p.yaw_rate_ki * rate_error * rad * dt,
                                  -limit, limit);
        } else if (std::abs(rate) < 1.f || phase == Phase::holding || phase == Phase::cancelled) {
            integral = 0.f;
        }
        torque = std::clamp(proportional + rate_d_nm + integral, -limit, limit);
        saturated = std::abs(proportional + rate_d_nm + integral) >= limit;
        output_limit = limit;
        planned_accel = 0.f;
        base_filtered = ripple = 0.f;
        rel_budget = x.trip_deg_s;
        rel_limited = false;
        torque_scale = 1.f;
        reverse_brake = false;
        brake_started = {};
        osc_ff = 0.f;
        rate_ff_nm = 0.f;
        if (!std::isfinite(torque)) return "ID7 yaw ????";

        const bool at_rest = still && std::abs(error) <= .5f && std::abs(rate) < 1.f;
        if (phase == Phase::turning) {
            if (!at_rest) quiet = {};
            else if (quiet == Time{}) quiet = now;
            else if (now - quiet >= milliseconds(200)) {
                phase = settled;
                from_tcp = false;
            }
        } else if (phase == Phase::settled && !at_rest) {
            phase = holding;
        }
        if (!at_rest || !x.up || phase == waiting || !limit)
            stationary = {};
        else if (stationary == Time{})
            stationary = now;
        ready = stationary != Time{} && now - stationary >= milliseconds(300);
        return nullptr;
    }
};
} // namespace Gimbal::BubinYaw
