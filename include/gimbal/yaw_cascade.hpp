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
        if (!(x.dt > 0 && x.dt < .025f) ||
            (active && (now < last || now - last >= milliseconds(25))))
            return "ID7 串级控制周期超时";
        if (!std::isfinite(x.angle) || !std::isfinite(x.gyro_rad_s) || !(std::abs(x.stick) <= 1) ||
            !std::isfinite(x.rotor_deg_s) || !std::isfinite(x.chassis_deg_s) ||
            !std::isfinite(x.trip_deg_s) || x.trip_deg_s <= 0 || !std::isfinite(x.encoder_angle))
            return "ID7 串级反馈无效";
        last = now;
        world = x.angle;
        const float dt = std::min(.010f, x.dt);
        rotor.observe(x.encoder_stamp, x.encoder_angle, x.rotor_deg_s);
        const float vmax = p.yaw_rate_limit;
        const float accel = p.yaw_accel_deg_s2;
        if (!(vmax >= 5 && vmax <= max_world_rate && accel >= 10 && accel <= max_accel &&
              p.yaw_angle_kp > 0 && p.yaw_angle_ki >= 0 &&
              p.yaw_angle_kd >= 0 && p.yaw_rate_kp > 0 && p.yaw_rate_ki >= 0 &&
              p.yaw_rate_kd >= 0 && p.yaw_tau_limit >= 0 && p.yaw_tau_limit <= 10 &&
              p.yaw_max_torque_nm >= 0 && p.yaw_max_torque_nm <= 10)) return "ID7 串级参数无效";
        if (!active) {
            active = true;
            was_up = x.up;
            capture(holding);
        }
        const bool still = x.neutral && x.still && x.stick == 0 && std::abs(x.gyro_rad_s) < 4 * rad;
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
            planned_accel = 0;
            // The pre-command switch frame cannot authorize a turn.
            if (x.up && now - requested >= milliseconds(100)) seen_up = true;
            if (x.middle && seen_up) {
                if (osc_pending) {
                    osc_pending = false;
                    phase = oscillating;
                    osc_start = now;
                    osc_center = goal = world;
                    // Bring the phase velocity up from rest, then keep the requested period.
                    osc_ramp_s = std::clamp(2.f * std::numbers::pi_v<float> * osc_amp / (osc_period * accel),
                                            .04f, .25f);
                    rate = stick_rate = integral = 0;
                    angle_integral = gyro_accel = 0;
                    goal_valid = rate_deriv_valid = false;
                    pending_pitch = 0;
                    quiet = {};
                } else {
                    phase = turning;
                    goal = pending;
                    rate = integral = 0;
                    angle_integral = gyro_accel = 0;
                    goal_valid = rate_deriv_valid = false;
                    head_pitch_delta = pending_pitch;
                    pending_pitch = 0;
                    quiet = {};
                    deadline = now + duration_cast<Clock::duration>(
                        duration<float>(4 + 2 * std::abs(wrap(goal - world)) / vmax + vmax / accel));
                }
            }
        }
        // Manual yaw takes priority. Limit how far the integrated reference
        // can run ahead of the IMU. On release brake and hold the measured angle.
        if (!x.up && !inhibit && x.stick != 0) {
            if (phase != manual) capture(manual);
            const float requested_rate = x.stick * vmax;
            if (requested_rate * stick_rate < 0) {
                const float previous = rate;
                capture(manual);
                if (accel > 1000.f) rate = previous;
                else if (std::abs(x.gyro_rad_s) >= 120 * rad) brake_started = now;
            }
            stick_rate += std::clamp(requested_rate - stick_rate, -accel*dt, accel*dt);
            stick_rate = std::clamp(stick_rate, -vmax, vmax);
            const float lead = wrap(goal + stick_rate * dt - world);
            goal = wrap(world + std::clamp(lead, -8.f, 8.f));
        } else if (phase == manual) {
            const float measured = x.gyro_rad_s / rad;
            if (x.middle && x.stick == 0 && std::abs(measured) >= 120) {
                if (measured * stick_rate > 0) release = {now, {}, measured};
                brake_started = now;
            }
            capture(holding);
        }
        if (phase != holding || !x.middle) release = {};
        // Slow the base as soon as the operator reverses, even while the
        // world rate is still ramping down. No release trip exception here.
        reverse_brake = phase == manual && x.middle && x.stick * x.chassis_deg_s < 0 &&
                        std::abs(x.chassis_deg_s) > 60.f;
        output_limit = std::min(p.yaw_tau_limit, p.yaw_max_torque_nm);
        if (!x.middle || (phase != manual && phase != holding)) brake_started = {};
        if (brake_started != Time{}) {
            // Keep the brake transition across a short neutral crossing.
            // This never carries the release speed exception into manual.
            const float age = std::max(0.f, duration<float>(now - brake_started).count());
            const float brake = std::min(4.f, 2.f + 100.f * age) + 100.f * std::max(0.f, age - .12f);
            output_limit = std::min(output_limit, brake);
            if (age >= .18f) brake_started = {};
        }
        const float limit = output_limit;

        osc_ff = 0;
        bool slew_braking = false;
        if (phase == oscillating) {
            const double elapsed_s = duration<double>(now - osc_start).count();
            const double ramp = std::min(1.0, elapsed_s / osc_ramp_s);
            const double phase_s = ramp < 1 ? .5 * elapsed_s * ramp : elapsed_s - .5 * osc_ramp_s;
            const double omega = 2.0 * std::numbers::pi / osc_period;
            const double theta = omega * phase_s;
            goal = wrap(osc_center + static_cast<float>(osc_amp * std::sin(theta)));
            // Lead only the known sinusoid. The 23:09:37 ramp lag was about
            // 71 deg/s at 2000 deg/s². Never extrapolate stick or IMU samples.
            constexpr double preview_s = .035;
            const double ff_peak = std::min(osc_amp * omega, accel / omega);
            osc_ff = std::clamp(static_cast<float>(ff_peak * ramp *
                std::cos(theta + omega * preview_s * ramp)), -vmax, vmax);
            slew_braking = osc_amp * omega * omega <= accel;
        }
        const bool has_prev_goal = goal_valid;
        float goal_rate = 0;
        if (has_prev_goal) goal_rate = std::clamp(wrap(goal - prev_goal) / x.dt, -vmax, vmax);
        prev_goal = goal;
        goal_valid = true;
        error = wrap(goal - world);
        // Near the antipode, IMU noise must not reverse a requested half turn.
        if (phase == turning && std::abs(error) > 175 && error * direction < 0)
            error += std::copysign(360.f, direction);
        // Position PID -> bounded world rate. No queued trajectory.
        const float gyro_deg_s = x.gyro_rad_s / rad;
        // On release or cancel, keep the captured speed target at zero for this tick.
        angle_d = has_prev_goal ? p.yaw_angle_kd * (goal_rate - gyro_deg_s) : 0.f;
        const float angle_base = stick_rate + osc_ff + p.yaw_angle_kp * error + angle_d;
        // Project the world command into the ID7 speed budget. The four wheels
        // estimate base rotation. The encoder cross-check also works during slip.
        // Never force movement, impede a stop, or use the release exception here.
        // A single rotor sample used to feed directly back into the target.
        // At 23:52:23 this moved the target by 81 deg/s in 10 ms. Track the
        // slower chassis motion separately from short shaft-speed excursions.
        const float base_sample = gyro_deg_s - x.rotor_deg_s;
        base_filtered += dt / (.024f + dt) * (base_sample - base_filtered);
        const float residual = std::abs(base_sample - x.chassis_deg_s);
        ripple += dt / ((residual > ripple ? .015f : .120f) + dt) * (residual - ripple);
        const float margin = std::clamp(.012f * accel, 32.f, 60.f) +
                             std::clamp(ripple - 12.f, 0.f, 72.f);
        rel_budget = std::max(0.f, x.trip_deg_s - margin);
        const float upper = std::clamp(rel_budget + std::min(x.chassis_deg_s, base_filtered), 0.f, vmax);
        const float lower = std::clamp(-rel_budget + std::max(x.chassis_deg_s, base_filtered), -vmax, 0.f);
        // Only trim a small residual. Do not wind up behind the rate ramp or
        // the inner torque limiter during a large move or a release.
        const float angle_cap = std::min(3.f, .1f * vmax);
        if (p.yaw_angle_ki <= 0 || !limit || x.stick != 0 || phase == manual ||
            phase == waiting || !x.middle || std::abs(error) > 8.f || std::abs(error) < .1f)
            angle_integral = 0;
        else {
            if (error * angle_integral < 0) angle_integral = 0;
            angle_integral = std::clamp(angle_integral, -angle_cap, angle_cap);
            const float raw = angle_base + angle_integral;
            const float reachable = std::min(raw > 0 ? upper : -lower,
                (raw * rate > 0 ? std::abs(rate) : 0.f) + accel*dt);
            if ((!saturated || torque * error < 0) && (std::abs(raw) < reachable || raw * error < 0))
                angle_integral = std::clamp(angle_integral + p.yaw_angle_ki * error * dt,
                                            -angle_cap, angle_cap);
        }
        const float desired = std::clamp(angle_base + angle_integral, -vmax, vmax);
        const float bounded = std::clamp(desired, lower, upper);
        rel_limited = bounded != desired;
        if ((phase == manual || phase == turning || phase == oscillating) && accel > 1000.f) {
            // Ease into the acceleration limit over 25 ms and start tapering
            // before hitting the speed bound. A reversal never queues a command
            // in the old direction. Capture/hold and lower limits are immediate.
            const float delta = bounded - rate;
            const float requested_accel = std::clamp(delta / .015f, -accel, accel);
            if (planned_accel * delta < 0) planned_accel = 0;
            const float change = accel * dt / .025f;
            planned_accel += std::clamp(requested_accel - planned_accel, -change, change);
            planned_accel = std::clamp(planned_accel, -accel, accel);
            const float inc = planned_accel * dt;
            rate = std::abs(inc) >= std::abs(delta) ? bounded : rate + inc;
        } else if (slew_braking) {
            planned_accel = 0;
            // Slew both halves of a feasible sine. Never queue a reversal
            // behind a slower ramp. Hold, cancel and release brake immediately.
            rate += std::clamp(desired - rate, -accel*dt, accel*dt);
        } else {
            planned_accel = 0;
            if (desired * rate < 0) rate = 0;
            if (std::abs(desired) <= std::abs(rate)) rate = desired;
            else rate += std::clamp(desired - rate, -accel*dt, accel*dt);
        }
        rate = std::clamp(rate, -vmax, vmax);
        rel_limited = rel_limited || rate > upper || rate < lower;
        rate = std::clamp(rate, lower, upper);
        stick_rate = std::clamp(stick_rate, lower, upper);
        rate_error = rate - gyro_deg_s;
        const float err_rad_s = rate_error * rad;
        // 20 ms low-pass on measured angular acceleration. The first sample
        // after a mode switch establishes the baseline without a torque kick.
        if (!rate_deriv_valid) {
            gyro_accel = 0;
            rate_deriv_valid = true;
        } else {
            gyro_accel = (.020f * gyro_accel + (x.gyro_rad_s - gyro_prev)) / (.020f + x.dt);
        }
        gyro_prev = x.gyro_rad_s;
        const float proportional = p.yaw_rate_kp * err_rad_s;
        const float d_cap = std::min(.25f, .2f * limit);
        rate_d_nm = std::clamp(-p.yaw_rate_kd * gyro_accel, -d_cap, d_cap);
        const float cap = std::min(.25f, limit);
        const float peak = std::max(std::abs(x.rotor_deg_s), std::abs(rotor.predicted));
        const float drive_scale = std::clamp((x.trip_deg_s - 15.f - peak) / 55.f, 0.f, 1.f);
        if (p.yaw_rate_ki == 0 || !limit || std::abs(rate) < 1) integral = 0;
        else {
            if (rate * integral < 0) integral = 0;
            integral = std::clamp(integral, -cap, cap);
            const float raw = proportional + rate_d_nm + integral;
            const bool clipped = drive_scale < 1 && raw * x.rotor_deg_s > 0;
            if ((!clipped && std::abs(raw) < limit) || raw * err_rad_s < 0)
                integral = std::clamp(integral + p.yaw_rate_ki * err_rad_s * dt, -cap, cap);
        }
        torque = std::clamp(proportional + rate_d_nm + integral, -limit, limit);
        saturated = std::abs(proportional + rate_d_nm + integral) >= limit;
        // Remove only drive torque in the direction of a predicted overspeed.
        // Do not suppress braking or use a prediction to relax the raw trip.
        torque_scale = 1;
        if (torque * x.rotor_deg_s > 0) {
            torque_scale = drive_scale;
            torque *= torque_scale;
            saturated = saturated || torque_scale < 1;
            rel_limited = rel_limited || torque_scale < 1;
        }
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
