#pragma once

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>

namespace Gimbal::InfantryTunnelYaw {
    constexpr float rad = 0.017453292519943295f;

    inline float wrap(float deg) {
        return std::remainder(deg, 360.0f);
    }

    // 只在接受新视觉包时更新，以接收时间计算约 50 ms 内的平均角速度。
    class VisionYawRate {
        using Time = std::chrono::steady_clock::time_point;
        static constexpr auto window = std::chrono::milliseconds(50);
        static constexpr float jump_deg = 3.f;
        struct Sample { Time time; float deg; };
        std::array<Sample, 64> history{};
        std::size_t next = 0, count = 0;
        float rate_deg_s = 0.f;

        const Sample &previous(std::size_t back) const {
            return history[(next + history.size() - back) % history.size()];
        }

    public:
        void reset() {
            count = 0;
            rate_deg_s = 0.f;
        }

        void observe(Time now, float deg) {
            if (!std::isfinite(deg)) { reset(); return; }
            deg = wrap(deg);
            if (count) {
                const auto &last = previous(1);
                // 换板、断包或时钟异常时只重建速度历史，目标角仍直接接管。
                if (now <= last.time || now - last.time >= window ||
                    std::abs(wrap(deg - last.deg)) > jump_deg) reset();
            }
            rate_deg_s = 0.f;
            for (std::size_t i = 1; i <= count; ++i) {
                const auto &start = previous(i);
                const auto dt = now - start.time;
                if (dt < window) continue;
                rate_deg_s = wrap(deg - start.deg) / std::chrono::duration<float>(dt).count();
                break;
            }
            history[next] = {now, deg};
            next = (next + 1) % history.size();
            count = std::min(count + 1, history.size());
        }

        float feedforward(Time now, float gain, float limit_deg_s) const {
            if (!count || now < previous(1).time || now - previous(1).time >= window) return 0.f;
            return std::clamp(gain * rate_deg_s, -limit_deg_s, limit_deg_s);
        }
    };

    // IMU 世界角速度一阶低通。
    struct WorldRate {
        float raw = 0, filtered = 0;
        bool valid = false;

        void update(float wz, float dt) {
            raw = wz;
            constexpr float tau = .012f;
            filtered = valid ? filtered + dt / (tau + dt) * (wz - filtered) : wz;
            valid = true;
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

        // Parameters are read from one Robot_set::InfantryTunnel_tune snapshot per cycle.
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
