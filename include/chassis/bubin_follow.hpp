#pragma once

#include <algorithm>
#include <cmath>
#include <numbers>

namespace Chassis {
// B mode only. Relative angle and measured rotor speed are in rad and rad/s.
// Keep the operator's legacy I/D units, normalized to the old 2 ms loop.
struct BubinFollow {
    // ID7 reports a multi-turn shaft angle relative to the homed zero. A
    // half-turn *change in one sample* cannot be a real motion. Reject a
    // discontinuity (e.g. a position range rollover) before changing direction.
    // Keep observing during S2 Hold, independently of PID resets.
    struct EncoderAngle {
        float radians = 0;
        bool valid = false;

        bool observe(float multi_turn_rad) {
            if (!std::isfinite(multi_turn_rad) ||
                (valid && std::abs(multi_turn_rad - radians) >= std::numbers::pi_v<float>))
                return false;
            radians = multi_turn_rad;
            valid = true;
            return true;
        }
    };

    float integral = 0, speed = 0, ff_mps = 0;

    void reset() { *this = {}; }

    template<class Tune>
    float step(const Tune &p, float rel, float rotor, float target_deg_s,
               float dt, float direction, bool sweep, float release_limit = 0) {
        if (!std::isfinite(rel) || !std::isfinite(rotor) ||
            !std::isfinite(target_deg_s) || !std::isfinite(dt) || dt <= 0) {
            reset();
            return 0;
        }
        constexpr float nominal = .002f;
        if (dt > .020f) reset();
        dt = std::min(dt, .010f);
        // The encoder already reports velocity. Do not differentiate a held
        // 5 ms angle sample at the chassis loop rate.
        speed += dt / (.020f + dt) * (rotor - speed);
        float limit = std::min(p.follow_max_out, p.chassis_max_wheel_mps);
        if (sweep) limit = std::min(limit, .12f);
        // In ordinary B mode rel retains full turns. P, I and feedforward must
        // all use the same signed error, including while catching up on release.
        const float prop = p.follow_kp * rel;
        const float deriv = p.follow_kd * nominal * speed;
        // Pure-turn logs give about 270 deg/s per m/s of common wheel speed.
        // Feedforward may use the full wheel limit, but still scales with the P
        // term so there is no independent wheel command at zero error or on reversal.
        const float bound = std::min(limit, std::abs(prop));
        const bool braking = !sweep && release_limit > 0;
        const float ff = !braking && target_deg_s * rel > 0 ?
            std::clamp(p.follow_rate_ff * target_deg_s / 270.f, -bound, bound) : 0.f;
        ff_mps = -direction * ff;
        // Only the rotational request changes. Wheel acceleration and mixed
        // translation still go through the normal chassis ramp.
        if (braking) {
            limit = std::min(limit, release_limit);
            integral = 0;
        }
        const float cap = std::min(limit, p.follow_max_iout);
        // Accumulate only near alignment. A long saturated turn must not
        // leave a wheel request after the chassis crosses the gimbal heading.
        const bool trim = !braking && p.follow_ki > 0 && std::abs(rel) < .20f &&
                          std::abs(rel) > .0035f;
        integral = trim && integral * rel > 0 ? std::clamp(integral, -cap, cap) : 0.f;
        const float base = prop + deriv + ff;
        const float raw = base + integral;
        if (trim && (std::abs(raw) < limit || raw * rel <= 0))
            integral = std::clamp(integral + p.follow_ki * rel * dt / nominal, -cap, cap);
        return -direction * std::clamp(base + integral, -limit, limit);
    }
};
}  // namespace Chassis
