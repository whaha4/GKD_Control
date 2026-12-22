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
    // Encoder difference is diagnostic only. The motor guard checks raw velocity.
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
    bool drive_guard = false; // For the trip threshold displayed in Scope and CSV.
    float output_limit = 0;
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
    float angle_integral = 0, gyro_prev = 0, gyro_accel = 0;
    float angle_d = 0, rate_d_nm = 0;
    bool rate_deriv_valid = false;
    // Freeze the center on S2 confirmation. Only advance phase after that sample.
    bool osc_pending = false;
    float osc_amp = 0, osc_period = 0, osc_center = 0, osc_ff = 0;
    Time osc_start{};
    struct Input {
        float angle, gyro_rad_s, stick, dt;
        bool up, middle, neutral, still;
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
        rate = stick_rate = osc_ff = integral = angle_integral = 0;
        angle_d = gyro_accel = rate_d_nm = 0;
        saturated = rate_deriv_valid = from_tcp = osc_pending = false;
        quiet = stationary = {};
        pending_pitch = head_pitch_delta = 0;
    }

    // Only transitions capture the current angle. Holding and settled keep
    // their reference even when the chassis rotates underneath the gimbal.
    void update_target(Time now, const Input &x, bool still, float vmax, float accel) {
        using namespace std::chrono;
        const bool abort_wait = phase == waiting &&
            (!still || now >= deadline || (!x.up && !(x.middle && seen_up)));
        const bool abort_turn = (phase == turning || phase == oscillating) &&
            (!x.middle || !x.neutral || (phase == turning && now >= deadline));
        if (stop || abort_wait || abort_turn || (x.up && !was_up)) {
            inhibit = stop && x.stick != 0;
            stop = false;
            capture(cancelled);
        }
        if (x.stick == 0) inhibit = false;
        was_up = x.up;
        if (phase == waiting) {
            if (x.up && now - requested >= 100ms) seen_up = true;
            if (x.middle && seen_up) {
                const bool sine = osc_pending, tcp = from_tcp;
                const float pitch = pending_pitch;
                capture(sine ? oscillating : turning);
                from_tcp = tcp;
                if (sine) {
                    osc_start = now;
                    osc_center = world;
                } else {
                    goal = pending;
                    head_pitch_delta = pitch;
                    deadline = now + duration_cast<Clock::duration>(
                        duration<float>(4 + 2 * std::abs(wrap(goal - world)) / vmax + vmax / accel));
                }
            }
        }
        if (!x.up && !inhibit && x.stick != 0) {
            if (phase != manual) capture(manual);
            stick_rate = x.stick * vmax;
            goal = world; // manual is a rate command, with no queued position error
        } else if (phase == manual) {
            capture(holding);
        }
        if (phase == oscillating) {
            const double omega = 2 * std::numbers::pi / osc_period;
            const double theta = omega * duration<double>(now - osc_start).count();
            goal = wrap(osc_center + static_cast<float>(osc_amp * std::sin(theta)));
            // Analytic reference velocity, no preview or extra motor torque.
            osc_ff = now == osc_start ? 0.f : static_cast<float>(osc_amp * omega * std::cos(theta));
        }
    }

    // Conditional integration: freeze only the direction that pushes further
    // into saturation. Ki=0 discards the old contribution on the same tick.
    static float integrate(float i, float delta, float base, float limit, float cap) {
        const float raw = base + i;
        if (std::abs(raw) < limit || raw * delta < 0) i += delta;
        return std::clamp(i, -cap, cap);
    }

    template<class Tune>
    float position_pid(const Tune &p, float gyro, float dt) {
        error = wrap(goal - world);
        if (phase == turning && std::abs(error) > 175 && error * direction < 0)
            error += std::copysign(360.f, direction);
        if (phase == manual) return stick_rate;
        angle_d = rate_deriv_valid ? p.yaw_angle_kd * (osc_ff - gyro) : 0.f;
        const float base = osc_ff + p.yaw_angle_kp * error + angle_d;
        if (!p.yaw_angle_ki || !output_limit || error * angle_integral < 0) angle_integral = 0;
        const float change = base + angle_integral - rate;
        const bool ramp_limited = std::abs(change) > p.yaw_accel_deg_s2 * dt && change * error > 0;
        const bool torque_limited = saturated && torque * error > 0;
        if (output_limit && !ramp_limited && !torque_limited)
            angle_integral = integrate(angle_integral, p.yaw_angle_ki * error * dt,
                                       base, p.yaw_rate_limit, 3.f);
        return base + angle_integral;
    }

    template<class Tune>
    void speed_pid(const Tune &p, float gyro_rad_s, float dt) {
        rate_error = rate - gyro_rad_s / rad;
        // D uses the measured IMU acceleration, low-passed at 20 ms.
        gyro_accel = rate_deriv_valid ?
            (.020f * gyro_accel + gyro_rad_s - gyro_prev) / (.020f + dt) : 0.f;
        gyro_prev = gyro_rad_s;
        rate_deriv_valid = true;
        rate_d_nm = -p.yaw_rate_kd * gyro_accel;
        const float base = p.yaw_rate_kp * rate_error * rad + rate_d_nm;
        if (!p.yaw_rate_ki || !output_limit || std::abs(rate) < 1.f) integral = 0;
        else integral = integrate(integral, p.yaw_rate_ki * rate_error * rad * dt,
                                  base, output_limit, std::min(.25f, output_limit));
        const float raw = base + integral;
        saturated = std::abs(raw) >= output_limit;
        torque = std::clamp(raw, -output_limit, output_limit);
    }

    template<class Tune>
    const char *step(const Tune &p, Time now, const Input &x) {
        using namespace std::chrono;
        if (!(x.dt > 0 && x.dt < .025f) || (active && (now < last || now - last >= 25ms)))
            return "ID7 串级控制周期超时";
        if (!std::isfinite(x.angle) || !std::isfinite(x.gyro_rad_s) || !(std::abs(x.stick) <= 1))
            return "ID7 串级反馈无效";
        const float vmax = p.yaw_rate_limit, accel = p.yaw_accel_deg_s2;
        if (!(vmax >= 5 && vmax <= max_world_rate && accel >= 10 && accel <= max_accel &&
              p.yaw_angle_kp > 0 && p.yaw_rate_kp > 0 &&
              p.yaw_tau_limit >= 0 && p.yaw_tau_limit <= 10 &&
              p.yaw_max_torque_nm >= 0 && p.yaw_max_torque_nm <= 10))
            return "ID7 串级参数无效";
        for (float gain : {p.yaw_angle_kp, p.yaw_angle_ki, p.yaw_angle_kd,
                           p.yaw_rate_kp, p.yaw_rate_ki, p.yaw_rate_kd})
            if (!std::isfinite(gain) || gain < 0) return "ID7 串级增益无效";
        last = now;
        world = x.angle;
        if (!active) {
            active = true;
            was_up = x.up;
            capture(holding);
        }
        const bool still = x.neutral && x.still && x.stick == 0 && std::abs(x.gyro_rad_s) < 4 * rad;
        update_target(now, x, still, vmax, accel);

        output_limit = std::min(p.yaw_tau_limit, p.yaw_max_torque_nm);
        const float desired = position_pid(p, x.gyro_rad_s / rad, x.dt);
        const float step_max = accel * x.dt;
        rate += std::clamp(desired - rate, -step_max, step_max);
        rate = std::clamp(rate, -vmax, vmax);
        speed_pid(p, x.gyro_rad_s, x.dt);
        if (!std::isfinite(desired) || !std::isfinite(torque)) return "ID7 串级输出无效";

        const bool at_rest = still && std::abs(error) <= .5f && std::abs(rate) < 1.f;
        if (phase == turning) {
            if (!at_rest) quiet = {};
            else if (quiet == Time{}) quiet = now;
            else if (now - quiet >= 200ms) {
                phase = settled;
                from_tcp = false;
            }
        } else if (phase == settled && !at_rest) phase = holding;
        if (!at_rest || !x.up || phase == waiting || !output_limit) stationary = {};
        else if (stationary == Time{}) stationary = now;
        ready = stationary != Time{} && now - stationary >= 300ms;
        return nullptr;
    }
};
} // namespace Gimbal::BubinYaw
