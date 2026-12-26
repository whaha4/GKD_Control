#pragma once

#include <algorithm>
#include <cmath>

namespace Chassis {
// B mode only. Relative angle and measured rotor speed are in rad and rad/s.
// Keep the operator's legacy D units, normalized to the old 2 ms loop.
struct InfantryTunnelFollow {
    float speed = 0, ff_mps = 0;

    void reset() { *this = {}; }

    template<class Tune>
    float step(const Tune &p, float rel, float rotor, float target_deg_s,
               float dt, float direction, bool sweep) {
        constexpr float nominal = .002f;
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
        const float prop = p.follow_kp * rel;
        const float deriv = p.follow_kd * nominal * speed;
        // Only the legacy bench sweeps the rate feedforward coefficient.
        ff_mps = 0;
        if (sweep && target_deg_s * rel > 0.f) {
            const float bound = std::min(limit, std::abs(prop));
            ff_mps = -direction * std::clamp(p.follow_rate_ff * target_deg_s / 270.f, -bound, bound);
        }
        return std::clamp(-direction * (prop + deriv) + ff_mps, -limit, limit);
    }
};
}  // namespace Chassis
