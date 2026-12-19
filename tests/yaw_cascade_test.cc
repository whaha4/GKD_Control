#include "gimbal/yaw_cascade.hpp"
#include "chassis/bubin_follow.hpp"
#include <cassert>

using namespace Gimbal::BubinYaw;
using namespace std::chrono_literals;
using C = Cascade;
struct Tune {
    float yaw_angle_kp = 5, yaw_rate_kp = 1.5f, yaw_rate_ki = .6f;
    float yaw_rate_limit = 90, yaw_accel_deg_s2 = 350, yaw_tau_limit = 2, yaw_max_torque_nm = 5;
    float follow_kp = 1.6f, follow_ki = 0, follow_kd = 10, follow_rate_ff = 1.0f;
    float follow_max_out = 6, follow_max_iout = .2f, chassis_max_wheel_mps = .85f;
};

int main() {
    C c;
    Tune p;
    C::Time t{1s};
    C::Input x{};
    auto step = [&] { t += 5ms; return c.step(p,t,x); };
    auto prepare = [&] {
        c.reset();
        x = {179,0,0,.005f,true,false,true,true};
        for(int i=0;i<65;++i) assert(!step());
        assert(c.ready && c.goal == x.angle && !c.torque);
    };
    auto confirm = [&] {
        for (int i=0;i<21;++i) assert(!step() && c.phase==C::waiting);
        x.up=false;
        x.middle=true;
        assert(!step() && c.phase==C::turning);
    };
    prepare();
    for (auto bad : {"YGO REL nan 1","YGO REL 181 1","YGO ABS 1 1.4","YGO ABS 2 0","YGO ABS 2 1 junk"})
        assert(c.command(bad,t,1).starts_with("ERR"));
    assert(c.command("YGO ABS -179 1",t,1)=="OK YGO\n");
    confirm();
    assert(c.error==2 && c.rate==1.75f && c.torque>0);
    x.gyro_rad_s = 20*rad;
    assert(!step() && c.rate_error < 0 && c.torque < 0);
    c.disconnect();
    assert(!step() && c.phase==C::cancelled && !c.rate && !c.integral);
    prepare();
    assert(c.request(C::Kind::relative,3,t));
    x.up=false; x.middle=true;
    assert(!step() && c.phase==C::cancelled);
    prepare();
    assert(c.request(C::Kind::relative,2,t));
    for(int i=0;i<2002;++i) assert(!step());
    assert(c.phase==C::cancelled);
    prepare();
    assert(c.request(C::Kind::relative,180,t));
    confirm();
    x.angle-=.1f;
    assert(!step() && c.rate>0);
    for(int i=0;i<100;++i) assert(!step());
    assert(c.saturated && c.torque==p.yaw_tau_limit && c.integral<=.25f);
    x.stick=-1;
    assert(!step() && c.phase==C::manual && c.rate<0 && c.torque<0);
    c.hold();
    assert(!step() && !c.rate && c.goal==x.angle);
    assert(!step() && !c.rate);
    x.stick=0; assert(!step());
    x.stick=1;
    for(int i=0;i<100;++i) assert(!step() && c.rate<=90 && c.error<=8.001);
    x.stick=0;
    assert(!step() && !c.rate && !c.integral && c.goal==x.angle);
    prepare(); x.gyro_rad_s=NAN; assert(step());
    prepare(); t+=25ms; assert(step());
    for(float sign:{-1.f,1.f}) {
        p.yaw_rate_limit=360;
        prepare();
        x.up=false; x.middle=true; x.stick=sign;
        for(int i=0;i<230;++i) {
            x.angle=wrap(x.angle+c.rate*x.dt);
            x.gyro_rad_s=c.rate*rad;
            assert(!step() && std::abs(c.rate)<=360 && std::abs(c.torque)<=p.yaw_tau_limit);
        }
        assert(c.stick_rate==sign*360 && c.rate==sign*360);
        const C full = c;
        const auto last = t;
        const auto input = x;
        Chassis::BubinFollow follow;
        auto wheel = [&](float rel, float rotor) {
            return follow.step(p,sign*rel*rad,sign*rotor*rad,c.rate,.002f,-1,false,
                               c.release.active() ? .35f : 0.f);
        };
        assert(wheel(80,110)==sign*.85f && !c.release.active());
        x.stick=0;
        x.gyro_rad_s=sign*340.803f*rad;
        assert(!step() && c.release.active() && c.goal==x.angle && c.rate==0);
        assert(c.torque==-sign*2 && wheel(80,110)==sign*.35f && !follow.ff_mps);
        auto b = c.release;
        auto trip = [&](auto ms, float rel, float velocity) {
            b.observe(t+ms,sign*rel,sign*velocity,220);
            return b.trip(sign*velocity,220,300);
        };
        assert(!trip(0ms,80,109.555f) && b.limit(220,300)==220);
        assert(!trip(172ms,67.991f,-212.813f));
        assert(!trip(182ms,66.574f,-222.047f) && b.limit(220,300)==300);
        assert(!trip(261ms,50,-240) && b.over_ms==79);
        assert(trip(262ms,50,-240) && b.sustained());
        assert(!trip(263ms,50,-220) && b.over_ms==0);
        assert(trip(264ms,50,-300));    // immediate even during release
        assert(trip(265ms,50,221));     // moving away
        assert(trip(266ms,-50,221));    // crossed center
        assert(trip(267ms,14,-221));    // close to center
        assert(trip(268ms,180,-221));   // wrapped turn
        assert(!trip(399ms,45,-235) && trip(400ms,45,-235));
        assert(!trip(600ms,5,-30) && !b.active());
        assert(trip(601ms,45,-221) && trip(602ms,45,NAN));
        x.stick=sign;
        assert(!step() && !c.release.active());
        x.stick=0;
        x.gyro_rad_s=sign*100*rad;
        assert(!step() && !c.release.active());
        c=full; t=last; x=input;
        x.middle=false; x.up=true; x.stick=0;
        assert(!step() && !c.release.active());
        c=full; t=last; x=input;
        p.yaw_rate_limit=90;
        assert(!step() && std::abs(c.stick_rate)<=90 && std::abs(c.rate)<=90);
    }
    prepare(); p.yaw_rate_limit=361; assert(step()); p.yaw_rate_limit=90;
    // Deterministic inertial plant for logic checks, not a fitted vehicle model.
    for(float turn:{-90.f,-10.f,2.f,45.f,179.f}) {
        prepare();
        assert(c.request(C::Kind::relative,turn,t));
        confirm();
        c.disconnect(); // a native request is independent of the TCP client
        float speed=0;
        for(int i=0;i<1200;++i) {
            speed += x.dt*(c.torque - .035f*speed)/.05f;
            x.angle=wrap(x.angle + speed*x.dt/rad);
            x.gyro_rad_s=speed;
            assert(!step() && std::abs(c.torque)<=2 && std::abs(c.rate)<=90);
        }
        assert(c.phase==C::settled && std::abs(wrap(x.angle-179-turn))<.5f);
    }
}
