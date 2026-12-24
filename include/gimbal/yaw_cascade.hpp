#pragma once

#include "bubin_yaw.hpp"
#include "control/ramp.hpp"
#include <chrono>
#include <cmath>
#include <limits>

namespace Gimbal::BubinYaw {
// Absolute deadlines keep the two rates aligned. A late wakeup processes
// one sample with the measured dt and skips missed slots.
struct ControlSchedule {
    using Clock = std::chrono::steady_clock;
    using Time = Clock::time_point;
    using Period = std::chrono::milliseconds;
    Period yaw_period, pitch_period;
    Time next, next_pitch, last_yaw, last_pitch;
    float yaw_dt = 0, pitch_dt = 0;

    ControlSchedule(Time start, Period yaw, Period pitch)
        : yaw_period(yaw), pitch_period(pitch), next(start), next_pitch(start),
          last_yaw(start - yaw), last_pitch(start - pitch) {}

    bool advance(Time now) {
        next += yaw_period * (1 + (now - next) / yaw_period);
        yaw_dt = std::chrono::duration<float>(now - last_yaw).count();
        last_yaw = now;
        if (now < next_pitch) return false;
        next_pitch += pitch_period * (1 + (now - next_pitch) / pitch_period);
        pitch_dt = std::chrono::duration<float>(now - last_pitch).count();
        last_pitch = now;
        return true;
    }
};

// A uses multi-turn relative error. B uses wrapped world error. Gyro and rotor rates are rad/s.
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

    template<class Params>
    void control(const Params &p, float angle_error, float gyro_rad_s, float dt,
                 float vmax, float torque_limit, float reference_rate = 0,
                 float rate_step = std::numeric_limits<float>::infinity()) {
        error = angle_error;
        output_limit = torque_limit;
        angle_d = rate_deriv_valid ? p.yaw_angle_kd * (reference_rate - gyro_rad_s / rad) : 0.f;
        const float outer = p.yaw_angle_kp * error + angle_d;
        // B mode limits changes in the speed setpoint, not the moving angle reference.
        const float change = outer + angle_integral - rate;
        const bool ramp_limited = std::abs(change) > rate_step && change * error > 0;
        if (!p.yaw_angle_ki || !output_limit) angle_integral = 0;
        else if (!ramp_limited && (!saturated || torque * error <= 0))
            angle_integral = integrate(angle_integral, p.yaw_angle_ki * error * dt, outer, vmax, 3.f);
        const float limited = UserLib::Ramp::advance(rate, outer + angle_integral, rate_step);
        rate = std::clamp(limited, -vmax, vmax);

        rate_error = rate - gyro_rad_s / rad;
        gyro_accel = rate_deriv_valid ?
            (.020f * gyro_accel + gyro_rad_s - gyro_prev) / (.020f + dt) : 0.f;
        gyro_prev = gyro_rad_s;
        rate_deriv_valid = true;
        rate_d_nm = -p.yaw_rate_kd * gyro_accel;
        const float inner = p.yaw_rate_kp * rate_error * rad + rate_d_nm;
        if (!p.yaw_rate_ki || !output_limit) integral = 0;
        else integral = integrate(integral, p.yaw_rate_ki * rate_error * rad * dt,
                                  inner, output_limit, std::min(.25f, output_limit));
        const float raw = inner + integral;
        saturated = std::abs(raw) >= output_limit;
        torque = std::clamp(raw, -output_limit, output_limit);
    }
};

// Only the gimbal thread owns the reference and the PID state.
struct Cascade : CascadePid {
    float goal = 0.f;
    bool active = false, was_up = false;

    void reset() { *this = {}; }

    template<class Params>
    void step(const Params &p, float world, float gyro_rad_s, float stick, float dt, bool up) {
        if (!active || (up && !was_up)) {
            goal = world;
            clear_pid();
            active = true;
        }
        was_up = up;
        const float vmax = p.yaw_rate_limit;
        float reference_rate = 0.f;
        if (!up && stick != 0.f) {
            // Limit target lead without wrapping a stalled command into reverse.
            const float lead = wrap(goal - world);
            const float span = std::min(vmax / p.yaw_angle_kp, 179.99f);
            const float advance = std::clamp(stick * vmax * dt, std::min(0.f, -span - lead),
                                                               std::max(0.f, span - lead));
            goal = wrap(goal + advance);
            reference_rate = advance / dt;
        }
        // Releasing the stick leaves the accumulated reference and PID history intact.
        control(p, wrap(goal - world), gyro_rad_s, dt, vmax,
                std::min(p.yaw_tau_limit, p.yaw_max_torque_nm),
                reference_rate, p.yaw_accel_deg_s2 * dt);
    }
};
} // namespace Gimbal::BubinYaw
