#pragma once

#include <algorithm>
#include <cmath>

namespace Chassis {
// B mode only. Relative angle and measured rotor speed are in rad and rad/s.
// Keep the operator's legacy D units, normalized to the old 2 ms loop.
struct BubinFollow {
    float speed = 0;

    void reset() { *this = {}; }

    template<class Tune>
    float step(const Tune &p, float rel, float rotor,
               float dt, float direction) {
        constexpr float nominal = .002f;
        dt = std::min(dt, .010f);
        // ID7 already reports velocity. A single low-pass keeps encoder ripple
        // out of the derivative term without adding a second state machine.
        speed += dt / (.020f + dt) * (rotor - speed);
        const float limit = std::min(p.follow_max_out, p.follow_wheel_limit_mps);
        if (!(limit > 0.f)) {
            reset();
            return 0;
        }
        const float prop = p.follow_kp * rel;
        const float deriv = p.follow_kd * nominal * speed;
        return std::clamp(-direction * (prop + deriv), -limit, limit);
    }
};
}  // namespace Chassis
