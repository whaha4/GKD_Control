#include <cassert>
#include <cmath>

#include "gimbal/bubin_yaw.hpp"
#include "chassis/bubin_follow.hpp"

namespace {
struct Tune {
    float follow_kp = 1.6f, follow_ki = 0, follow_kd = 10, follow_rate_ff = 1.0f;
    float follow_max_out = 6, follow_max_iout = .2f, chassis_max_wheel_mps = .7f;
    float yaw_rate_ff = 0.6f;
    float yaw_pos_kp = 20, yaw_ki = 0, yaw_damp_nm_s_per_rad = 0.5f;
    float yaw_max_torque_nm = 5, yaw_rel_limit_nm = 1.2f;
    float yaw_rel_kp = 12, yaw_rel_damp = 0;
};
}

int main() {
    Gimbal::BubinYaw::Controller yaw;
    Tune p;
    constexpr float dt = 0.005f;
    const auto rad = Gimbal::BubinYaw::rad;
    Gimbal::BubinYaw::WorldRate sensor;
    float world = sensor.update(179, 0, dt);
    for (int i = 0; i < 4; ++i) world = sensor.update(world, 100 * rad, dt);
    assert(std::abs(world + 179) < .001f);
    assert(sensor.raw > sensor.filtered && sensor.filtered > 0);
    assert(sensor.update(world, 0, dt) == world); // no integral tail on a stop
    for (float sign : {-1.f, 1.f}) {
        yaw.reset(true);
        yaw.rate = sign * 100;
        const auto u = yaw.step(p, true, 0, 0, sign * 100 * rad, dt);
        assert(std::abs(u + sign * .4f * .5f * 100 * rad) < 1e-5f);
        yaw.rate = sign * 300;
        assert(std::abs(yaw.step(p, true, 0, 0, 0, dt) - sign * .7f) < 1e-6f);
        yaw.advance(0, 0, 350, dt);
        assert(yaw.step(p, true, 0, 0, 0, dt) == 0 && yaw.rate_ff_nm == 0);
        Chassis::BubinFollow follow;
        assert(follow.step(p, 0, 0, sign * 100, .002f, -1, false) == 0);
        // Full-rate feedforward: capped by the P term, not the old 0.12 m/s cap.
        auto w = follow.step(p, sign * .2f, 0, sign * 100, .002f, -1, false);
        assert(std::abs(w - sign * .64f) < 1e-5f);
        assert(std::abs(follow.ff_mps) > .3f);
        assert(std::abs(follow.step(p, sign * .2f, 0, sign * 100, .002f, -1, true) - sign * .12f) < 1e-6f);
        assert(std::abs(follow.step(p, sign, 0, -sign * 100, .002f, -1, false) - sign * .7f) < 1e-6f);
        assert(follow.ff_mps == 0);
        for (int i = 0; i < 150; ++i)
            w = follow.step(p, 0, sign, 0, i % 2 ? .001f : .003f, -1, false);
        assert(std::abs(w - sign * .02f) < .0001f);
        assert(follow.step(p, 0, NAN, 0, .002f, -1, false) == 0);
        assert(follow.speed == 0 && follow.ff_mps == 0);

        // B-mode full stick: the wheel command must cover 200 deg/s at 270 deg/m.
        Tune drive = p;
        drive.chassis_max_wheel_mps = .85f;
        yaw.reset(true);
        float angle = 0;
        for (int i = 0; i < 120; ++i)
            angle = yaw.advance(angle, sign * 200, 350, dt);
        assert(yaw.rate == sign * 200);
        w = follow.step(drive, sign * .39f, 0, yaw.rate, .002f, -1, false);
        assert(w * sign >= 200.f / 270.f && w * sign <= drive.chassis_max_wheel_mps);
        assert(yaw.advance(angle, 0, 350, dt) == angle && yaw.rate == 0);
    }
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

    yaw.reset(true);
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
