#pragma once

#include <algorithm>
#include <cmath>

namespace Gimbal::BubinYaw {
    constexpr float rad = 0.017453292519943295f;

    inline float wrap(float deg) {
        return std::remainder(deg, 360.0f);
    }

    // Integrate bias-corrected gyro directly. Filtering the integral input
    // would create a speed-dependent angle error (tau * angular rate).
    struct WorldRate {
        float raw = 0, filtered = 0;
        bool valid = false;

        float update(float angle_deg, float wz, float dt) {
            raw = wz;
            constexpr float tau = .012f;
            filtered = valid ? filtered + dt / (tau + dt) * (wz - filtered) : wz;
            valid = true;
            return wrap(angle_deg + wz * dt / rad);
        }
    };

    // All rates in deg/s except the damping inputs, which are rad/s.
    struct Controller {
        float rate = 0;
        float integral = 0;
        float error_deg = 0;
        float tff = 0, rate_ff_nm = 0;
        bool world = false;

        void reset(bool use_world = false) {
            *this = {};
            world = use_world;
        }

        float advance(float target, float requested, float accel, float dt) {
            // Don't keep integrating a moving target after stick release or on Hold.
            if (requested == 0 || requested * rate < 0) rate = 0;
            const float step = accel * std::min(dt, 0.010f);
            if (std::abs(requested) < std::abs(rate)) rate = requested;
            rate += std::clamp(requested - rate, -step, step);
            return wrap(target + rate * std::min(dt, 0.010f));
        }

        // Parameters are read from one Robot_set::Bubin_tune snapshot per cycle.
        template<class Tune>
        float step(const Tune &p, bool use_world, float target_deg, float actual_deg,
                   float velocity_rad_s, float dt) {
            if (world != use_world) reset(use_world);
            error_deg = use_world ? wrap(target_deg - actual_deg) : target_deg - actual_deg;
            const float error = error_deg * rad;
            const float limit = use_world ? p.yaw_max_torque_nm :
                std::min(p.yaw_max_torque_nm, p.yaw_rel_limit_nm);
            const float kp = use_world ? p.yaw_pos_kp : p.yaw_rel_kp;
            const float kd = use_world ? p.yaw_damp_nm_s_per_rad : p.yaw_rel_damp;
            // MIT Kd acts on *relative* speed with a zero setpoint. Compensate
            // only part of world damping, never cancel the motor's own damping.
            const float ff_limit = std::min(.7f, limit);
            rate_ff_nm = use_world && kp > 0 ?
                std::clamp(p.yaw_rate_ff * kd * rate * rad, -ff_limit, ff_limit) : 0.f;
            const float pd = kp * error - kd * velocity_rad_s + rate_ff_nm;

            // No integrator in relative mode. MIT already damps rotor velocity.
            if (!use_world || p.yaw_ki <= 0 || limit <= 0) {
                integral = 0;
            } else {
                const float cap = std::min(0.4f, limit);
                integral = std::clamp(integral, -cap, cap);
                const float raw = pd + integral;
                if (std::abs(raw) < limit || raw * error <= 0)
                    integral = std::clamp(integral + p.yaw_ki * error * std::min(dt, 0.010f),
                                          -cap, cap);
            }
            tff = std::clamp(pd + integral, -limit, limit);
            return tff;
        }
    };

    // Normally inactive. A protection stop requires a deliberate sequence after
    // the fault. Neither reconnecting the GUI nor a centered radio can reset it.
    struct Rearm {
        bool blocked = false;
        bool acknowledged = false;
        bool confirming = false;
        double since = -1;

        void trip() {
            blocked = true;
            acknowledged = confirming = false;
            since = -1;
        }

        // Only pass the middle position to the normal 400 ms neutral/bias check.
        // Keep the latch until the arm attempt actually succeeds.
        bool allow(double now, bool neutral, bool up, bool middle) {
            if (!blocked) return true;
            if (!neutral || (!up && !middle)) {
                trip();
            } else if (up) {
                if (confirming) trip();
                if (since < 0) since = now;
                if (now - since >= 0.50) acknowledged = true;
            } else if (acknowledged) {
                confirming = true;
                return true;
            } else {
                since = -1;
            }
            return false;
        }
    };
}
