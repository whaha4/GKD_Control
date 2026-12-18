#include <cassert>
#include <cmath>

#include "gimbal/bubin_yaw.hpp"

namespace {
struct Tune {
    float yaw_pos_kp = 20, yaw_ki = 0, yaw_damp_nm_s_per_rad = 0.5f;
    float yaw_max_torque_nm = 5, yaw_rel_limit_nm = 1.2f;
    float yaw_rel_kp = 12, yaw_rel_damp = 0;
};
}

int main() {
    Gimbal::BubinYaw::Controller yaw;
    Tune p;
    constexpr float dt = 0.005f;
    yaw.reset(true);
    auto target = yaw.advance(0, 100, 500, dt);
    assert(yaw.rate == 2.5f && std::abs(target - 0.0125f) < 1e-6f);
    for (int i = 0; i < 100; ++i) target = yaw.advance(target, 100, 500, dt);
    assert(yaw.rate == 100);
    assert(yaw.advance(target, 0, 500, dt) == target && yaw.rate == 0);
    yaw.advance(target, -100, 500, 0.05f);
    assert(yaw.rate == -5);
    yaw.advance(target, 100, 500, dt);
    assert(yaw.rate == 2.5f);

    yaw.step(p, true, -179, 179, 0, dt);
    assert(yaw.error_deg == 2 && yaw.tff > 0);
    yaw.step(p, true, 179, -179, 0, dt);
    assert(yaw.error_deg == -2 && yaw.tff < 0);
    assert(yaw.step(p, true, 0, 0, 2, dt) == -1);
    p.yaw_ki = 10;
    for (int i = 0; i < 3000; ++i) yaw.step(p, true, 1, 0, 0, dt);
    assert(std::abs(yaw.integral - 0.4f) < 1e-6f);
    p.yaw_ki = 0;
    assert(yaw.step(p, true, 0, 0, 0, dt) == 0 && yaw.integral == 0);
    p.yaw_ki = 10;
    assert(yaw.step(p, true, 80, 0, 0, dt) == 5 && yaw.integral == 0);
    yaw.step(p, true, 1, 0, 0, dt);
    assert(yaw.integral > 0);
    assert(yaw.step(p, false, 0, 0, 3, dt) == 0);
    assert(yaw.integral == 0 && yaw.rate == 0);
    assert(std::abs(yaw.step(p, false, -170, 170, 0, dt) + 1.2f) < 1e-6f);
    p.yaw_max_torque_nm = 0;
    assert(yaw.step(p, false, 90, 0, 0, dt) == 0);

    Gimbal::BubinYaw::Rearm latch;
    latch.trip();
    for (int n = 0; n < 1000; ++n) assert(!latch.allow(n*dt, true, false, true));
    assert(!latch.allow(6, true, true, false));
    assert(!latch.allow(6.4, true, false, true));
    assert(!latch.allow(7, true, true, false));
    assert(!latch.allow(7.6, true, true, false));
    assert(!latch.allow(7.7, false, false, true));
    assert(!latch.allow(8, true, false, true));
    assert(!latch.allow(9, true, true, false));
    assert(!latch.allow(9.6, true, true, false));
    assert(latch.allow(9.7, true, false, true));
    assert(latch.blocked);  // cleared by GimbalT only after successful rearm
    assert(!latch.allow(9.8, true, false, false));
    assert(!latch.allow(10, true, false, true));
}
