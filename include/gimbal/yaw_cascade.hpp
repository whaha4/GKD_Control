#pragma once

#include "infantry_tunnel_yaw.hpp"
#include "control/ramp.hpp"
#include <chrono>
#include <cmath>
#include <limits>
#include <numbers>
#include <sstream>
#include <string>

namespace Gimbal::InfantryTunnelYaw {
inline float advance_heading(float &goal, float heading, float rate, float dt, float vmax, float kp) {
    const float lead = wrap(goal - heading);
    const float span = kp == 0.f ? 179.99f : std::min(vmax / std::abs(kp), 179.99f);
    const float advance = std::clamp(rate * dt, std::min(0.f, -span - lead),
                                    std::max(0.f, span - lead));
    goal = wrap(goal + advance);
    return advance;
}

// Absolute deadlines keep the two rates aligned. A late wakeup processes
// one sample with the measured dt and skips missed slots.
struct ControlSchedule {
    using Clock = std::chrono::steady_clock;
    using Time = Clock::time_point;
    using Period = std::chrono::milliseconds;
    Period gimbal_period, state_period;
    Time next, next_state, last_gimbal, last_state;
    float gimbal_dt = 0, state_dt = 0;

    ControlSchedule(Time start, Period gimbal, Period state)
        : gimbal_period(gimbal), state_period(state), next(start), next_state(start),
          last_gimbal(start - gimbal), last_state(start - state) {}

    bool advance(Time now) {
        next += gimbal_period * (1 + (now - next) / gimbal_period);
        gimbal_dt = std::chrono::duration<float>(now - last_gimbal).count();
        last_gimbal = now;
        if (now < next_state) return false;
        next_state += state_period * (1 + (now - next_state) / state_period);
        state_dt = std::chrono::duration<float>(now - last_state).count();
        last_state = now;
        return true;
    }
};

// Both coordinates use the same PID state. The caller supplies the signed
// error (multi-turn for homing, wrapped for world control) and rate in rad/s.
struct CascadePid {
    float error = 0, rate = 0, rate_error = 0, torque = 0, output_limit = 0;
    float angle_integral = 0, integral = 0, angle_d = 0, rate_d_nm = 0;
    float gyro_prev = 0, gyro_accel = 0;
    bool rate_deriv_valid = false, saturated = false;

    void clear_pid() { *this = {}; }

    static float integrate(float i, float delta, float base, float limit, float cap) {
        const float raw = base + i;
        if (std::abs(raw) < limit || raw * delta < 0) i += delta;
        return std::clamp(i, -cap, cap);
    }

    template<class Tune>
    void control(const Tune &p, float angle_error, float gyro_rad_s, float dt,
                 float vmax, float torque_limit, float reference_rate = 0, float feedforward = 0,
                 float rate_step = std::numeric_limits<float>::infinity(),
                 bool clear_reverse_i = false) {
        error = angle_error;
        output_limit = torque_limit;
        angle_d = rate_deriv_valid ? p.yaw_angle_kd * (reference_rate - gyro_rad_s / rad) : 0.f;
        const float outer = feedforward + p.yaw_angle_kp * error + angle_d;
        // B mode limits changes in the speed setpoint, not the moving angle reference.
        // B 模式两环分别判断，反向当拍清零，下一拍再积分。
        if (!p.yaw_angle_ki || !output_limit || (clear_reverse_i && angle_integral * error < 0.f)) {
            angle_integral = 0;
        } else {
            const float change = outer + angle_integral - rate;
            const bool ramp_limited = std::abs(change) > rate_step && change * error > 0;
            if (!ramp_limited && (!saturated || torque * error <= 0))
                angle_integral = integrate(angle_integral, p.yaw_angle_ki * error * dt, outer, vmax, 3.f);
        }
        const float limited = UserLib::Ramp::advance(rate, outer + angle_integral, rate_step);
        rate = std::clamp(limited, -vmax, vmax);

        rate_error = rate - gyro_rad_s / rad;
        gyro_accel = rate_deriv_valid ?
            (.020f * gyro_accel + gyro_rad_s - gyro_prev) / (.020f + dt) : 0.f;
        gyro_prev = gyro_rad_s;
        rate_deriv_valid = true;
        rate_d_nm = -p.yaw_rate_kd * gyro_accel;
        const float inner = p.yaw_rate_kp * rate_error * rad + rate_d_nm;
        if (!p.yaw_rate_ki || !output_limit || (clear_reverse_i && integral * rate_error < 0.f)) integral = 0;
        else integral = integrate(integral, p.yaw_rate_ki * rate_error * rad * dt,
                                  inner, output_limit, std::min(.25f, output_limit));
        const float raw = inner + integral;
        saturated = std::abs(raw) >= output_limit;
        torque = std::clamp(raw, -output_limit, output_limit);
    }
};

// Only the gimbal thread advances the PID. Scope updates the B-mode
// reference under the same Robot_set::infantry_tunnel_mtx as the control thread.
struct Cascade : CascadePid {
    bool mode_a_mit = false; // 记录当前指令类型，供示波器和 CSV 区分。
    static constexpr float max_world_rate = 2000.f; // °/s
    static constexpr float max_accel = 5000.f;      // °/s²
    using Clock = std::chrono::steady_clock;
    using Time = Clock::time_point;
#ifndef GKD_MATCH
    // Encoder difference is diagnostic only.
    struct EncoderDifference {
        Time anchor{};
        float position = 0, diff = 0;
        bool diff_valid = false;
        void observe(Time stamp, float angle) {
            using namespace std::chrono;
            if (stamp == Time{} || !std::isfinite(angle)) { *this = {}; return; }
            const auto elapsed = stamp - anchor;
            if (elapsed >= 0ms && elapsed < 7ms && anchor != Time{}) return;
            diff_valid = anchor != Time{} && elapsed >= 7ms && elapsed < 25ms;
            diff = diff_valid ? wrap(angle - position) / duration<float>(elapsed).count() : 0.f;
            anchor = stamp;
            position = angle;
        }
    } rotor;
#endif
    // Keep the original wire values for existing log readers.
    enum Phase { holding = 0, turning = 2, settled, manual, cancelled, oscillating };
    enum class Kind { absolute, relative };
    bool active = false, ready = false, from_tcp = false, stop = false;
    bool was_up = false, inhibit = false, tracking_goal = false;
    Phase phase = holding;
    Time quiet{};
    float world = 0, goal = 0, stick_rate = 0, head_pitch_delta = 0;
    float direction = 0;
    float osc_amp = 0, osc_period = 0, osc_center = 0, osc_ff = 0;
    Time osc_start{};
    struct Input {
        float angle, gyro_rad_s, stick, dt;
        bool up = false, middle = false, neutral = false, still = false;
        bool auto_aim = false;
        float auto_target = 0.f;
        float auto_yaw_ff_deg_s = 0.f;
    };
    void reset() { *this = {}; }
#ifndef GKD_MATCH
    void hold() { stop = active; ready = false; }
    void disconnect() {
        if (from_tcp && (phase == turning || phase == oscillating)) hold();
    }
    bool request(Kind kind, float degrees, bool tcp = false, float head_pitch = 0.f) {
        if (!active || !ready || stop || !(std::abs(degrees) <= 180) ||
            !(std::abs(head_pitch) <= 30.f)) return false;
        phase = turning;
        tracking_goal = true;
        ready = false;
        quiet = {};
        from_tcp = tcp;
        goal = kind == Kind::absolute ? degrees : wrap(world + degrees);
        direction = kind == Kind::relative ? degrees : wrap(goal - world);
        head_pitch_delta = kind == Kind::relative ? head_pitch : 0.f;
        osc_amp = osc_period = osc_center = osc_ff = 0;
        return true;
    }
    bool request_osc(float amplitude, float period_s, Time now, bool tcp = true) {
        if (!active || !ready || stop || !(std::abs(amplitude) <= 180.f) ||
            !(std::abs(amplitude) >= .5f) || !(period_s >= .5f && period_s <= 120.f)) return false;
        phase = oscillating;
        tracking_goal = false;
        ready = false;
        from_tcp = tcp;
        osc_amp = std::abs(amplitude);
        osc_period = period_s;
        osc_start = now;
        goal = osc_center = world;
        head_pitch_delta = 0;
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
            return request(Kind::relative, degrees, true, pitch)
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
        return request(kind == "ABS" ? Kind::absolute : Kind::relative, degrees, true)
            ? "OK YGO\n" : "ERR yaw cascade not ready\n";
    }
#endif
    void capture(Phase next) {
        phase = next;
        tracking_goal = false;
        goal = world;
        clear_pid();
        stick_rate = osc_ff = 0;
        from_tcp = false;
        quiet = {};
        head_pitch_delta = 0;
    }

    // Only transitions capture the current angle. Holding and settled keep
    // their reference even when the chassis rotates underneath the gimbal.
    float update_target([[maybe_unused]] Time now, const Input &x, float vmax, float kp) {
        using namespace std::chrono;
        if (x.auto_aim) {
            // 自瞄直接写世界角目标，忽略摇杆和其他接管条件。
            stop = false;
            inhibit = false;
            was_up = x.up;
            stick_rate = 0;
            osc_ff = 0;
            goal = wrap(x.auto_target);
            tracking_goal = true;
            return 0.f;
        }
#ifndef GKD_MATCH
        const bool takeover = (phase == turning || phase == oscillating) &&
            (!x.middle || !x.neutral || x.stick != 0);
        if (stop || takeover || (x.up && !was_up)) {
            inhibit = stop && x.stick != 0;
            stop = false;
            capture(cancelled);
        }
        if (x.stick == 0) inhibit = false;
        was_up = x.up;
#endif
        if (!x.up && !inhibit && x.stick != 0) {
            phase = manual;
            tracking_goal = false;
            stick_rate = x.stick * vmax;
            // Stop winding up a moving reference at the position loop's speed
            // limit. Never wrap a stalled target into the opposite direction.
            return advance_heading(goal, world, stick_rate, x.dt, vmax, kp) / x.dt;
        } else if (phase == manual) {
            phase = holding;
            stick_rate = 0;
        }
#ifndef GKD_MATCH
        if (phase == oscillating) {
            const double omega = 2 * std::numbers::pi / osc_period;
            const double theta = omega * duration<double>(now - osc_start).count();
            goal = wrap(osc_center + static_cast<float>(osc_amp * std::sin(theta)));
            // Analytic reference velocity, no preview or extra motor torque.
            osc_ff = now == osc_start ? 0.f : static_cast<float>(osc_amp * omega * std::cos(theta));
        }
#endif
        return osc_ff;
    }

    template<class Tune>
    void step(const Tune &p, Time now, const Input &x) {
        using namespace std::chrono;
        const float vmax = p.yaw_rate_limit;
        world = x.angle;
        if (!active) {
            active = true;
            was_up = x.up;
            capture(holding);
        }
        const float reference_rate = update_target(now, x, vmax, p.yaw_angle_kp);
        float delta = wrap(goal - world);
#ifndef GKD_MATCH
        if (phase == turning && std::abs(delta) > 175 && delta * direction < 0)
            delta += std::copysign(360.f, direction);
#endif
        // 自瞄速度前馈只加到位置环输出，不进入位置 D 项，沿用原速度斜坡和限幅。
        const float feedforward = x.auto_aim ? x.auto_yaw_ff_deg_s : osc_ff;
        control(p, delta, x.gyro_rad_s, x.dt, vmax, std::min(p.yaw_tau_limit, p.yaw_max_torque_nm),
                reference_rate, feedforward, p.yaw_accel_deg_s2 * x.dt, /*clear_reverse_i=*/true);

#ifndef GKD_MATCH
        const bool still = x.neutral && x.still && x.stick == 0 && std::abs(x.gyro_rad_s) < 4 * rad;
        const bool at_rest = still && std::abs(error) <= .5f && std::abs(rate) < 1.f;
        if (phase == turning || (phase == holding && tracking_goal)) {
            if (!at_rest) quiet = {};
            else if (quiet == Time{}) quiet = now;
            else if (now - quiet >= 200ms) {
                phase = settled;
                from_tcp = false;
            }
        } else if (phase == settled && !at_rest) {
            phase = holding;
            quiet = {};
        }
        ready = x.middle && x.neutral && x.stick == 0 && !stop &&
                phase != turning && phase != oscillating;
#endif
    }
};
} // namespace Gimbal::InfantryTunnelYaw
