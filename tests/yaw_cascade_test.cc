#include "gimbal/yaw_cascade.hpp"
#include <cassert>

using namespace Gimbal::BubinYaw;
using C = Cascade;
struct Tune {
    float yaw_angle_kp = 5, yaw_angle_ki = 0, yaw_angle_kd = 0;
    float yaw_rate_kp = 1.5f, yaw_rate_ki = .6f, yaw_rate_kd = 0;
    float yaw_rate_limit = 90, yaw_accel_deg_s2 = 350, yaw_tau_limit = 2, yaw_max_torque_nm = 5;
};

int main() {
    for (float sign : {-1.f, 1.f}) {
        C c;
        Tune p;
        float angle = sign * 179.f;
        auto step = [&](float stick, float speed = 0.f) {
            c.step(p, angle, speed * rad, stick, .005f, false);
            assert(std::abs(c.rate) <= p.yaw_rate_limit);
            assert(std::isfinite(c.torque) && std::abs(c.torque) <= c.output_limit);
        };
        step(0);
        step(sign);
        assert(c.rate == sign * 1.75f);
        for (int i=0;i<3000;++i) step(sign);
        assert(std::abs(c.error-sign*18)<.001f && c.rate*sign>89.99f);
        assert(c.saturated && c.torque == sign*2);
        const float goal = c.goal;
        step(0);
        assert(c.goal == goal);
        angle = goal;
        for (int i=0;i<100;++i) step(0);
        assert(std::abs(c.rate)<.01f);
        c.reset();
        p.yaw_angle_ki = 2;
        step(0);
        angle = wrap(angle - sign*10);
        for (int i=0;i<28;++i) step(0);
        assert(!c.angle_integral && c.rate==sign*49);
        for (int i=0;i<50;++i) step(0);
        assert(c.angle_integral == sign*3);
        p.yaw_angle_ki=0;
        step(0);
        assert(!c.angle_integral);
        c.reset();
        p.yaw_angle_kd=.5f;
        p.yaw_rate_kd=1;
        step(0);
        step(0,sign*10);
        assert(c.rate*sign<0 && c.torque==-sign*2 && c.rate_d_nm == -c.gyro_accel);
    }
}
