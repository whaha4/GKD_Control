#include "gimbal/yaw_cascade.hpp"
#include <cassert>

using namespace Gimbal::BubinYaw;
using namespace std::chrono_literals;

struct Tune {
    float yaw_angle_kp = 4.5f, yaw_angle_ki = .2f, yaw_angle_kd = .2f;
    float yaw_rate_kp = 1.5f, yaw_rate_ki = .6f, yaw_rate_kd = .008f;
    float yaw_rate_limit = 420.f, yaw_accel_deg_s2 = 5000.f;
    float yaw_tau_limit = 10.f, yaw_max_torque_nm = 10.f;
};

int main() {
    for (float sign : {-1.f, 1.f}) {
        // Vary the actual period mid-ramp, then reverse without resetting the rate.
        CascadePid pid;
        const Tune tune;
        float expected = 0;
        for (float direction : {sign, -sign, -sign}) {
            for (float dt : {.0006f, .0014f, .001f, .0025f}) {
                const float step = tune.yaw_accel_deg_s2 * dt;
                pid.control(tune, direction * 90.f, 0, dt, tune.yaw_rate_limit,
                            tune.yaw_tau_limit, 0, step);
                expected += direction * step;
                assert(std::abs(pid.rate - expected) < .0001f);
                assert(pid.angle_integral == 0);
            }
        }

        Cascade c;
        Tune p;
        float angle = sign * 179, gyro = 0, stick = 0;
        bool up = true;
        auto tick = [&] {
            c.step(p, angle, gyro, stick, .001f, up);
            assert(std::abs(c.torque) <= c.output_limit);
        };
        tick();
        up = false;
        stick = sign;
        for (int i = 1; i <= 30; ++i) {
            tick();
            assert(std::abs(c.error-sign*.42f*i)<.001f);
            if (i <= 27) {
                assert(std::abs(c.rate-sign*5*i)<.001f);
                assert(!c.angle_integral);
            } else {
                assert(std::abs(c.rate-(p.yaw_angle_kp*c.error+c.angle_integral+sign*84))<.001f);
            }
        }
        const float before=c.goal;
        const float before_rate=c.rate;
        stick = -sign;
        tick();
        assert(std::abs(wrap(c.goal-before)+sign*.42f)<.001f && c.angle_integral*sign>0);
        assert(std::abs(c.rate-before_rate+sign*5)<.001f);
        const float target_on_release=c.goal;
        stick = 0;
        gyro = sign * 340 * rad;
        tick();
        assert(c.goal==target_on_release && c.torque*sign<0);
        assert(std::abs(c.rate-before_rate+sign*10)<.001f);
        assert(c.rate_d_nm*sign<0 && c.angle_integral*sign>0);
        angle=wrap(target_on_release+sign*2);
        gyro=0;
        tick();
        assert(c.goal==target_on_release && std::abs(c.error+sign*2)<.001f);
        p.yaw_angle_ki = p.yaw_rate_ki = 0;
        tick();
        assert(!c.integral && !c.angle_integral);
        p.yaw_max_torque_nm = 0;
        tick();
        assert(!c.torque && !c.output_limit);
        p.yaw_max_torque_nm = 10;
        up = true;
        tick();
        assert(c.goal == angle && !c.rate && !c.torque);
        angle = wrap(angle + sign);
        tick();
        assert(c.error == -sign && c.torque*sign < 0);
    }
}
