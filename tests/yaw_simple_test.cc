#include "gimbal/yaw_cascade.hpp"
#include <cassert>

using namespace Gimbal::BubinYaw;
using namespace std::chrono_literals;

struct Tune {
    float yaw_angle_kp = 4.5f, yaw_angle_ki = .2f, yaw_angle_kd = .1f;
    float yaw_rate_kp = 1.5f, yaw_rate_ki = .6f, yaw_rate_kd = .004f;
    float yaw_rate_limit = 420.f, yaw_accel_deg_s2 = 5000.f;
    float yaw_tau_limit = 10.f, yaw_max_torque_nm = 10.f;
};

int main() {
    for (float sign : {-1.f, 1.f}) {
        Cascade c;
        Tune p;
        Cascade::Time now{1s};
        Cascade::Input x{sign * 179, 0, 0, .005f, true, false, true, true};
        auto tick = [&] {
            now += 5ms;
            assert(!c.step(p, now, x));
            assert(std::abs(c.torque) <= c.output_limit);
        };
        for (int i = 0; i < 65; ++i) tick();
        assert(c.ready);
        x.up = false;
        x.middle = true;
        x.stick = sign;
        for (int i = 1; i <= 17; ++i) {
            tick();
            assert(c.rate == sign * std::min(25.f*i, 420.f));
        }
        assert(c.saturated && c.torque == sign * 10);
        x.stick = -sign;
        tick();
        assert(c.rate == sign * 395); // no zero reset during a direct reversal
        for (int i = 0; i < 33; ++i) tick();
        assert(c.rate == -sign * 420);

        // Release at speed. Brake with the same gains, hold across ±180°.
        x.stick = 0;
        x.gyro_rad_s = -sign * 340 * rad;
        tick();
        assert(!c.rate && c.goal == x.angle && c.torque * sign > 8);
        x.angle = -sign * 179;
        x.gyro_rad_s = 0;
        tick();
        assert(c.goal == sign * 179 && c.error == -sign * 2 && c.torque * sign < 0);
        assert(c.integral && c.angle_integral);
        p.yaw_angle_ki = p.yaw_rate_ki = 0;
        tick();
        assert(!c.integral && !c.angle_integral);
        p.yaw_max_torque_nm = 0;
        tick();
        assert(!c.torque && !c.output_limit && !c.ready);
        p.yaw_max_torque_nm = 10;
        x.middle = false;
        x.up = true;
        for (int i = 0; i < 65; ++i) tick();
        assert(c.ready && c.phase == Cascade::cancelled);

        auto confirm = [&] {
            for (int i = 0; i < 21; ++i) tick();
            x.up = false;
            x.middle = true;
            tick();
        };
        assert(c.request(Cascade::Kind::relative, sign * 2, now));
        confirm();
        const float target = c.goal;
        x.angle = target;
        for (int i = 0; i < 50; ++i) tick();
        assert(c.phase == Cascade::settled);
        x.angle = wrap(target - sign * 3);
        tick();
        assert(c.goal == target && c.error == sign * 3 && c.torque * sign > 0);

        x.up = true;
        x.middle = false;
        for (int i = 0; i < 65; ++i) tick();
        assert(c.command("YOSC 30 .5 1", now, 1) == "OK YOSC\n");
        confirm();
        assert(c.goal == x.angle && c.osc_ff == 0 && !c.rate);
        // Check the commanded sine and the actual torque equation. No plant model.
        for (int i = 1; i <= 200; ++i) {
            float prev = c.rate;
            tick();
            const double phase = 2 * std::numbers::pi * i / 100;
            assert(std::abs(wrap(c.goal - x.angle) - 30 * std::sin(phase)) < .001);
            assert(std::abs(c.osc_ff - 120 * std::numbers::pi * std::cos(phase)) < .001);
            assert(std::abs(c.rate - prev) <= 25.001f && std::abs(c.rate) <= 420);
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
