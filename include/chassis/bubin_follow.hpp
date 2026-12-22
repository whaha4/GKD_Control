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
               float dt, float direction, bool sweep) {
        if (!std::isfinite(rel) || !std::isfinite(rotor) ||
            !std::isfinite(target_deg_s) || !std::isfinite(dt) || dt <= 0) {
            reset();
            return 0;
        }
        constexpr float nominal = .002f;
        if (dt > .020f) reset();
        dt = std::min(dt, .010f);
        // ID7 already reports velocity. A single low-pass keeps encoder ripple
        // out of the derivative term without adding a second state machine.
        speed += dt / (.020f + dt) * (rotor - speed);
        float limit = std::min(p.follow_max_out, p.chassis_max_wheel_mps);
        if (sweep) limit = std::min(limit, .12f); // Dedicated legacy bench only.
        if (!(limit > 0.f)) {
            reset();
            return 0;
        }
        // rel is deliberately multi-turn and signed. The same error drives P,
        // I and the optional rate feedforward, so a reversal cannot select the
        // faster side by accident.
        const float prop = p.follow_kp * rel;
        const float deriv = p.follow_kd * nominal * speed;
        // Fade the feedforward with position error to avoid a step at alignment.
        const float bound = std::min(limit, std::abs(prop));
        const float ff = target_deg_s * rel > 0.f
            ? std::clamp(p.follow_rate_ff * target_deg_s / 270.f, -bound, bound)
            : 0.f;
        ff_mps = -direction * ff;
        const float cap = std::min(limit, std::max(0.f, p.follow_max_iout));
        if (p.follow_ki > 0.f && std::abs(rel) < .20f && std::abs(rel) > .0035f) {
            if (integral * rel < 0.f) integral = 0.f;
            const float raw = prop + deriv + ff + integral;
            if (std::abs(raw) < limit || raw * rel < 0)
                integral += p.follow_ki * rel * dt / nominal;
            integral = std::clamp(integral, -cap, cap);
        } else {
            integral = 0.f;
        }
        return -direction * std::clamp(prop + deriv + ff + integral, -limit, limit);
    }
};
}  // namespace Chassis
