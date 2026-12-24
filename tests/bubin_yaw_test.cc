#include <cassert>
#include <cmath>

#include "gimbal/bubin_yaw.hpp"
#include "chassis/bubin_follow.hpp"

int main() {
    constexpr float dt = 0.005f;
    const auto rad = Gimbal::BubinYaw::rad;
    Gimbal::BubinYaw::WorldRate sensor;
    float world = sensor.update(179, 0, dt);
    for (int i = 0; i < 4; ++i) world = sensor.update(world, 100 * rad, dt);
    assert(std::abs(world + 179) < .001f);
    assert(sensor.raw > sensor.filtered && sensor.filtered > 0);
    assert(sensor.update(world, 0, dt) == world); // no integral tail on a stop
    for (float sign : {-1.f, 1.f}) {
        struct Gains { float follow_kp=1.2f, follow_kd=25.f, follow_max_out=6.f, follow_wheel_limit_mps=.85f; } p;
        Chassis::BubinFollow follow;
        for (float deg : {179.19f,180.f,180.51f,181.96f,200.f,300.f,360.f,450.f,539.99f,540.58f})
            assert(follow.step(p, sign*deg*rad, sign*140*rad, .002f, -1) == sign*.85f);
        follow.reset();
        assert(std::abs(follow.step(p,sign*.2f,0,.002f,-1)-sign*.24f)<1.e-5f);
        for (int i=0;i<150;++i)
            follow.step(p,0,sign,i%2 ? .001f : .003f,-1);
        assert(std::abs(follow.step(p,0,sign,.002f,-1)-sign*.05f)<.0001f);
        follow.reset();
        assert(!follow.speed);
    }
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
