#include "gimbal/yaw_cascade.hpp"
#include <cassert>

using namespace Gimbal::InfantryTunnelYaw;
using namespace std::chrono_literals;

struct Tune {
    float yaw_angle_kp = 4.5f, yaw_angle_ki = .2f, yaw_angle_kd = .2f;
    float yaw_rate_kp = 1.5f, yaw_rate_ki = .6f, yaw_rate_kd = .008f;
    float yaw_rate_limit = 420.f;
    float yaw_tau_limit = 10.f, yaw_max_torque_nm = 10.f;
};

static void reverse_integral_test(float sign, bool auto_aim) {
    Tune p;
    p.yaw_angle_kp = 6.5f;
    p.yaw_rate_kp = 2.f;
    Cascade c;
    Cascade::Time now{1s};
    Cascade::Input x{0, 0, 0, .001f, false, true, true, true, auto_aim, 0};
    auto tick = [&] { c.step(p, now += 1ms, x); };
    tick();
    c.angle_integral = sign;
    c.integral = .1f * sign;

    // 速度误差已反向，但角度误差仍同向。只清内环。
    x.angle = -sign;
    x.gyro_rad_s = sign * 10 * rad;
    tick();
    assert(c.angle_integral * sign >= 1 && c.rate_error * sign < 0 && c.integral == 0);
    tick();
    assert(c.integral * sign < 0);
    // 位置过零时清外环，内环继续同向积分。
    x.angle = sign * 10;
    tick();
    assert(c.angle_integral == 0 && c.rate_error * sign < 0 && c.integral * sign < 0);
    x.angle = sign * .25f;
    tick();
    assert(c.angle_integral * sign < 0);

    // 恰好零误差保留两环原积分。归零调用保持原来的积分方式。
    c.integral = .1f * sign;
    x.angle = x.gyro_rad_s = 0;
    c.angle_integral = 0;
    c.rate = 0;
    tick();
    assert(c.rate_error == 0 && c.integral == .1f * sign);
    c.angle_integral = sign;
    tick();
    assert(c.error == 0 && c.angle_integral == sign);
    CascadePid relative;
    relative.angle_integral = sign;
    relative.integral = sign * .1f;
    relative.control(p, -sign, 0, .001f, 90, 1.2f);
    assert(relative.angle_integral * sign > 0 && relative.integral * sign > 0);
}

int main() {
    for (float sign : {-1.f, 1.f}) {
        reverse_integral_test(sign, false);
        reverse_integral_test(sign, true);
        // A vision target reversal reaches the opposite speed limit in one tick.
        Cascade aim;
        const Tune tune;
        Cascade::Time stamp{1s};
        for (float dt : {.0006f, .0014f, .001f, .0025f}) {
            for (float direction : {sign, -sign}) {
                stamp += std::chrono::duration_cast<Cascade::Clock::duration>(std::chrono::duration<float>(dt));
                aim.step(tune, stamp, {.dt=dt, .auto_aim=true, .auto_target=direction*100.f});
                assert(aim.rate == direction*tune.yaw_rate_limit);
                assert(aim.angle_integral == 0);
                assert(aim.saturated && aim.torque == direction*tune.yaw_tau_limit);
            }
        }

        Cascade c;
        Tune p;
        Cascade::Time now{1s};
        Cascade::Input x{sign * 179, 0, 0, .001f, true, false, true, true};
        auto tick = [&] {
            now += 1ms;
            c.step(p, now, x);
            assert(std::abs(c.torque) <= c.output_limit);
        };
        tick();
        assert(!c.ready);
        x.up = false;
        x.middle = true;
        x.stick = sign;
        for (int i = 1; i <= 30; ++i) {
            tick();
            assert(std::abs(c.error-sign*.42f*i)<.001f);
            assert(std::abs(c.rate-(p.yaw_angle_kp*c.error+c.angle_integral+sign*84))<.001f);
        }
        const float before=c.goal;
        x.stick = -sign;
        tick();
        assert(std::abs(wrap(c.goal-before)+sign*.42f)<.001f && c.angle_integral*sign>0);
        assert(std::abs(c.rate-(p.yaw_angle_kp*c.error+c.angle_integral-sign*84))<.001f);
        const float target_on_release=c.goal;
        x.stick = 0;
        x.gyro_rad_s = sign * 340 * rad;
        tick();
        assert(c.goal==target_on_release && c.phase==Cascade::holding && c.torque*sign<0);
        assert(std::abs(c.rate-(p.yaw_angle_kp*c.error+c.angle_integral-sign*68))<.001f);
        assert(c.rate_d_nm*sign<0 && c.angle_integral*sign>0);
        x.angle=wrap(target_on_release+sign*2);
        x.gyro_rad_s=0;
        tick();
        assert(c.goal==target_on_release && std::abs(c.error+sign*2)<.001f);
        p.yaw_angle_ki = p.yaw_rate_ki = 0;
        tick();
        assert(!c.integral && !c.angle_integral);
        p.yaw_max_torque_nm = 0;
        tick();
        assert(!c.torque && !c.output_limit);
        p.yaw_max_torque_nm = 10;
        x.middle = false;
        x.up = true;
        tick();
        assert(!c.ready && c.phase == Cascade::cancelled);
        x.up=false; x.middle=true;
        tick();
        assert(c.request(Cascade::Kind::relative, sign * 2));
        const float target = c.goal;
        x.angle = target;
        for (int i = 0; i < 250; ++i) tick();
        assert(c.phase == Cascade::settled);
        x.angle = wrap(target - sign * 3);
        tick();
        assert(c.goal == target && c.error == sign * 3 && c.torque * sign > 0);

        c.hold();
        tick();
        assert(c.command("YOSC 30 .5 1", now, 1) == "OK YOSC\n");
        assert(c.goal == x.angle && c.osc_ff == 0 && !c.rate);
        // Check the commanded sine and the actual torque equation. No plant model.
        for (int i = 1; i <= 1000; ++i) {
            tick();
            const double phase = 2 * std::numbers::pi * i / 500;
            assert(std::abs(wrap(c.goal - x.angle) - 30 * std::sin(phase)) < .001);
            assert(std::abs(c.osc_ff - 120 * std::numbers::pi * std::cos(phase)) < .001);
            const float desired = std::clamp(c.osc_ff+c.error*p.yaw_angle_kp+c.angle_d,-420.f,420.f);
            assert(std::abs(c.rate-desired)<.001f);
            assert(std::abs(c.torque - std::clamp(p.yaw_rate_kp*c.rate_error*rad, -10.f, 10.f)) < .001f);
        }
        c.disconnect();
        tick();
        assert(c.phase == Cascade::cancelled && c.goal == x.angle && !c.rate);
        x.angle = wrap(x.angle + sign);
        tick();
        assert(c.error == -sign && c.torque * sign < 0);
    }
}
