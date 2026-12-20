#include "gimbal/yaw_cascade.hpp"
#include "chassis/bubin_follow.hpp"
#include <cassert>

using namespace Gimbal::BubinYaw;
using namespace std::chrono_literals;
using C = Cascade;
struct Tune {
    float yaw_angle_kp = 5, yaw_angle_ki = 0, yaw_angle_kd = 0;
    float yaw_rate_kp = 1.5f, yaw_rate_ki = .6f, yaw_rate_kd = 0;
    float yaw_rate_limit = 90, yaw_accel_deg_s2 = 350, yaw_tau_limit = 2, yaw_max_torque_nm = 5;
    float follow_kp = 1.6f, follow_ki = 0, follow_kd = 10, follow_rate_ff = 1.0f;
    float follow_max_out = 6, follow_max_iout = .2f, chassis_max_wheel_mps = .85f;
};

int main() {
    C c;
    Tune p;
    C::Time t{1s};
    C::RotorMotion motion;
    motion.observe(t, 179, 90);
    motion.observe(t, 0, 999); // same CAN packet
    assert(!motion.diff_valid && motion.predicted == 90);
    motion.observe(t+10ms, -179, 210);
    assert(motion.diff_valid && std::abs(motion.diff-200)<.01f && motion.predicted==290);
    motion.observe(t+20ms, 179, -160);
    assert(std::abs(motion.diff+200)<.01f && motion.predicted==-240);
    motion.observe(t+25ms, 178, -140);
    assert(motion.predicted==-140);
    motion.observe(t+50ms, 177, 0);
    assert(!motion.diff_valid && motion.predicted==0);
    for (float measured : {-307.676f,-281.652f,-260.7f,-284.2f,-285.f})
        assert(c.release.trip(measured,260,300));
    C::Input x{};
    auto step = [&] { t += 5ms; return c.step(p,t,x); };
    auto prepare = [&] {
        c.reset();
        x = {179,0,0,.005f,true,false,true,true,0,0,260};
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
    prepare(); x.rotor_deg_s=NAN; assert(step());
    prepare(); x.chassis_deg_s=NAN; assert(step());
    prepare(); x.trip_deg_s=0; assert(step());
    prepare(); t+=25ms; assert(step());
    for(float sign:{-1.f,1.f}) {
        p.yaw_rate_limit=360;
        prepare();
        x.up=false; x.middle=true; x.stick=sign;
        for(int i=0;i<230;++i) {
            x.angle=wrap(x.angle+c.rate*x.dt);
            x.gyro_rad_s=c.rate*rad;
            x.chassis_deg_s=c.rate; // synthetic co-rotation, ID7 remains stationary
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
            b.observe(t+ms,sign*rel,sign*velocity,260);
            return b.trip(sign*velocity,260,300);
        };
        assert(!trip(0ms,80,109.555f) && b.limit(260,300)==260);
        assert(!trip(5ms,80,260) && trip(10ms,80,260.1f));
        assert(!trip(172ms,67.991f,-212.813f));
        assert(!trip(182ms,66.574f,-222.047f) && b.limit(260,300)==300);
        assert(!trip(262ms,50,-240) && !b.over_ms);
        assert(!trip(265ms,50,-261));
        assert(!trip(344ms,50,-280) && b.over_ms==79);
        assert(trip(345ms,50,-280) && b.sustained());
        assert(!trip(346ms,50,-260) && b.over_ms==0);
        assert(trip(347ms,50,-300));    // immediate even during release
        assert(trip(348ms,50,261));     // moving away
        assert(trip(349ms,-50,261));    // crossed center
        assert(trip(350ms,14,-261));    // close to center
        assert(trip(351ms,180,-261));   // wrapped turn
        assert(!trip(399ms,45,-275) && trip(400ms,45,-275));
        assert(!trip(600ms,5,-30) && !b.active());
        assert(trip(601ms,45,-261) && trip(602ms,45,NAN));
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
    prepare(); p.yaw_rate_limit=2001; assert(step()); p.yaw_rate_limit=90;
    prepare(); p.yaw_accel_deg_s2=5001; assert(step()); p.yaw_accel_deg_s2=350;
    for (float sign:{-1.f,1.f}) {
        // World command generator only. No physical motor or chassis is connected.
        prepare();
        p.yaw_rate_limit=2000; p.yaw_accel_deg_s2=5000;
        p.yaw_tau_limit=p.yaw_max_torque_nm=10;
        x.up=false; x.middle=true; x.stick=sign;
        for (int j=1;j<=5;++j) {
            const float before=c.rate;
            assert(!step() && std::abs(c.rate-before-sign*j*5)<.001f);
        }
        for (int j=0;j<150;++j) {
            x.angle=wrap(x.angle+c.rate*x.dt);
            x.gyro_rad_s=c.rate*rad;
            x.chassis_deg_s=c.rate; // synthetic co-rotation, ID7 remains stationary
            assert(!step() && std::abs(c.rate)<=2000 && std::abs(c.torque)<=10);
        }
        assert(c.stick_rate==sign*2000 && std::abs(c.rate-sign*2000)<.001f);
        p.yaw_rate_limit=90; p.yaw_accel_deg_s2=350;
        assert(!step() && std::abs(c.rate)<=90 && std::abs(c.stick_rate)<=90);
        prepare();
        x.gyro_rad_s = sign * 450.f * rad;
        p.yaw_tau_limit = 7; p.yaw_max_torque_nm = 10;
        assert(!step() && c.torque == -sign*7 && c.saturated);
        p.yaw_tau_limit = 10;
        assert(!step() && c.torque == -sign*10 && c.saturated);
        p.yaw_max_torque_nm = 3;
        assert(!step() && c.torque == -sign*3);
        p.yaw_tau_limit = 12;
        assert(step());
        p.yaw_tau_limit = 2; p.yaw_max_torque_nm = 5;
    }
    // Regression for the two actual starts plus both sides of the wrap.
    for (float a : {2000.f, 3000.f, 5000.f}) for (float start : {150.773f,151.538f,-179.f,179.f}) {
        prepare();
        p.yaw_rate_limit=360; p.yaw_accel_deg_s2=a;
        x.angle=wrap(start-.1f);
        assert(c.request_osc(30,.5f,t,true));
        for(int i=0;i<21;++i) assert(!step());
        x.angle=start; x.up=false; x.middle=true;
        assert(!step() && c.phase==C::oscillating && c.osc_center==start);
        assert(c.goal==start && !c.error && !c.rate && !c.torque && !c.osc_ff);
        assert(c.follow_scale()==.5f);
        for(int j=0;j<300;++j) {
            const float prev=c.goal;
            assert(!step() && std::abs(wrap(c.goal-start))<=30.001f);
            assert(std::abs(wrap(c.goal-prev))<1.9f);
            assert(std::abs(c.rate)<=230.001f);
        }
        c.disconnect();
        assert(!step() && !c.osc_ff && !c.rate && c.phase==C::cancelled && c.goal==start);
        assert(c.follow_scale()==1);
    }
    for (float sign : {-1.f,1.f}) {
        prepare();
        x.up=false; x.middle=true; x.stick=sign;
        for (int i=0;i<20;++i) assert(!step());
        assert(c.rel_limited && c.rel_budget==200 && std::abs(c.rate-sign*c.rel_budget)<.5f);
        x.gyro_rad_s=sign*210*rad; x.rotor_deg_s=sign*210;
        x.chassis_deg_s=sign*170; // wheel slip alone cannot increase the allowance
        assert(!step() && c.rel_budget<200 && std::abs(c.rate)<=c.rel_budget);
        x.rotor_deg_s=sign*40;
        assert(!step() && std::abs(c.rate)<220);
        for (int i=0;i<60;++i) assert(!step());
        assert(std::abs(c.rate-sign*360)<.001f);
        x.chassis_deg_s=-sign*155;
        assert(!step() && std::abs(c.rate)<=45 && c.rel_limited && c.reverse_brake);
        x.stick=0;
        assert(!step() && !c.rate && !c.rel_limited);
        assert(!c.reverse_brake && !c.release.active() && c.brake_started==t);
        prepare();
        p.yaw_tau_limit=p.yaw_max_torque_nm=10;
        x.up=false; x.middle=true; x.stick=sign;
        for (int i=0;i<20;++i) assert(!step());
        x.encoder_stamp=t;
        x.rotor_deg_s=sign*118;
        assert(!step());
        x.encoder_stamp=t; x.rotor_deg_s=sign*190;
        assert(!step() && c.torque_scale==0 && !c.torque && c.saturated);
        x.gyro_rad_s=sign*330*rad;
        assert(!step() && c.torque_scale==1 && c.torque*sign<0);
        x.chassis_deg_s=sign*200;
        x.stick=0;
        assert(!step() && !c.rate && c.release.active() && c.torque==-sign*2);
        for(int i=0;i<4;++i) assert(!step() && std::abs(c.torque)<=4);
        x.stick=-sign;
        assert(!step() && !c.release.active() && c.reverse_brake && c.output_limit==4);
        assert(c.release.trip(-sign*261,260,300));
        for(int i=0;i<36;++i) assert(!step());
        assert(c.output_limit==10);
        p.yaw_tau_limit=2; p.yaw_max_torque_nm=5;
    }
    p.yaw_rate_limit=90; p.yaw_accel_deg_s2=350;
    // 周期往复：确认流程、正弦目标、S2/接管/断连/保持停止。
    prepare();
    for (auto bad : {"YOSC 30 4 1.4", "YOSC 181 4 1", "YOSC 0 4 1", "YOSC 30 .4 1",
                     "YOSC 30 121 1", "YOSC 30 nan 1", "YOSC 30 4 1 junk", "YOSC 30 4"})
        assert(c.command(bad, t, 1).starts_with("ERR"));
    assert(c.phase == C::holding && !c.osc_pending && c.ready);
    assert(c.command("YOSC 30 4 1", t, 1) == "OK YOSC\n");
    assert(c.phase == C::waiting && c.osc_pending && c.osc_amp == 30 && c.osc_period == 4 && !c.ready);
    for (int i = 0; i < 21; ++i) assert(!step() && c.phase == C::waiting);
    x.up = false;
    x.middle = true;
    assert(!step() && c.phase == C::oscillating && c.goal == 179 && c.osc_center == 179 && !c.rate && !c.osc_ff);
    float speed = 0, hi = -1000, lo = 1000;
    for (int i = 0; i < 800; ++i) {
        speed += x.dt * (c.torque - .035f * speed) / .05f;
        x.angle = wrap(x.angle + speed * x.dt / rad);
        x.gyro_rad_s = speed;
        assert(!step() && c.phase == C::oscillating && !c.ready &&
               std::abs(c.torque) <= p.yaw_tau_limit);
        hi = std::max(hi, wrap(c.goal - c.osc_center));
        lo = std::min(lo, wrap(c.goal - c.osc_center));
    }
    assert(hi > 29.f && lo < -29.f);
    x.up = true;
    x.middle = false;
    x.gyro_rad_s = 0;
    assert(!step() && c.phase == C::cancelled && c.goal == x.angle && !c.rate);
    for (int i = 0; i < 61; ++i) assert(!step());
    assert(c.phase == C::cancelled && c.ready);
    assert(c.command("YGO ABS 10 1", t, 1) == "OK YGO\n");
    assert(!c.osc_pending && c.osc_amp == 0 && c.osc_period == 0 && c.pending == 10);
    prepare();
    assert(c.request_osc(45, 2, t));
    for (int i = 0; i < 21; ++i) assert(!step());
    x.up = false;
    x.middle = true;
    assert(!step() && c.phase == C::oscillating);
    assert(c.command("YHOLD", t, 1) == "OK YHOLD\n");
    assert(!step() && c.phase == C::cancelled && !c.rate);
    prepare();
    assert(c.request_osc(45, 2, t));
    for (int i = 0; i < 21; ++i) assert(!step());
    x.up = false;
    x.middle = true;
    assert(!step() && c.phase == C::oscillating);
    c.disconnect();
    assert(!step() && c.phase == C::cancelled);
    prepare();
    assert(c.request_osc(45, 2, t));
    for (int i = 0; i < 21; ++i) assert(!step());
    x.up = false;
    x.middle = true;
    assert(!step() && c.phase == C::oscillating);
    for (int i = 0; i < 10; ++i) assert(!step() && c.phase == C::oscillating);
    x.stick = .5f;
    assert(!step() && c.phase == C::manual);
    x.stick = 0;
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
    // 以上测试零增益兼容性。以下逐项验证保护、抗饱和及三个 PID 的正常驾驶初值。
    prepare();
    p.yaw_angle_ki = -1; assert(step()); p.yaw_angle_ki = 0;
    p.yaw_angle_kd = -1; assert(step()); p.yaw_angle_kd = 0;
    p.yaw_rate_kd = -1; assert(step()); p.yaw_rate_kd = 0;
    assert(!step());
    // 位置环 I：固定误差下积分累积并抬高期望角速度。
    prepare();
    p.yaw_angle_ki = 2;
    assert(c.request(C::Kind::relative, 10, t));
    confirm();
    const float first_rate = c.rate;
    for (int i = 0; i < 20; ++i) assert(!step());
    assert(c.error == 10 && c.angle_integral == 0 && c.rate > first_rate);
    x.angle=wrap(c.goal-3);
    for (int i = 0; i < 50; ++i) assert(!step());
    assert(c.error==3 && c.angle_integral>1 && c.angle_integral<3);
    for (int i = 0; i < 100; ++i) assert(!step());
    assert(c.angle_integral==3);
    c.hold();
    assert(!step() && !c.angle_integral && !c.rate);
    p.yaw_angle_ki = 0;
    // 位置环 D：实测世界角速度为负误差变化率，产生反向角速度指令。
    prepare();
    p.yaw_angle_kd = .5f;
    x.gyro_rad_s = 10 * rad;
    assert(!step() && c.error == 0 && c.rate < 0 && c.torque < 0);
    p.yaw_angle_kd = 0;
    // 速度环 D：实际角加速度的低通微分有独立限幅，目标阶跃无冲击。
    prepare();
    p.yaw_rate_kd = 1;
    x.gyro_rad_s = 5 * rad;
    assert(!step() && c.gyro_accel > 1 && c.rate_d_nm == -.25f && c.torque < -.25f);
    prepare();
    assert(c.request(C::Kind::relative, 30, t));
    confirm();
    assert(c.rate_d_nm==0);
    p.yaw_rate_kd=.004f; p.yaw_angle_kp=4.5f; p.yaw_angle_ki=.2f; p.yaw_angle_kd=.1f;
    p.follow_kp=1.2f; p.follow_ki=.0004f; p.follow_kd=25; p.follow_max_iout=.04f;
    p.yaw_rate_limit=360;
    // Replay the 00:18:19 crossing and its mirror image. Multi-turn error
    // remains signed through both half turns, even after releasing the stick.
    for (float sign : {-1.f, 1.f}) {
        Chassis::BubinFollow follow;
        Chassis::BubinFollow::EncoderAngle angle;
        auto drive = [&](float degrees, float relative_speed, float target, bool release) {
            assert(angle.observe(sign * degrees * rad));
            return sign * follow.step(p, angle.radians, sign * relative_speed * rad,
                                      sign * target, .002f, -1, false, release ? .35f : 0.f);
        };
        for (float deg : {179.19f,180.f,180.51f,181.96f,200.f,300.f,360.f,450.f,539.99f,540.58f})
            assert(drive(deg, 140, 360, false)==.85f && sign*follow.ff_mps>0);
        for (float deg : {541.77f,540.42f,539.43f,450.f,360.f,270.f,181.f,180.f,179.f})
            assert(drive(deg, -100, 0, true)==.35f && follow.ff_mps==0 && !follow.integral);
        // A Hold resets PID state without reselecting the nearest revolution.
        follow.reset();
        assert(drive(200, 0, 0, false)==.85f);
        assert(drive(110, -60, -90, true)==.35f && !follow.ff_mps);
        follow.reset();
        assert(drive(0, 0, 0, false)==0);
        assert(drive(-10, -30, -60, false)<0 && sign*follow.ff_mps<0);
        // At 2 ms, the 20 ms rotor low-pass takes 1/11 of the new sample.
        assert(std::abs(follow.speed+sign*30*rad/11)<1e-5f);
        angle = {};
        assert(angle.observe(sign*541.f*rad));
        assert(!angle.observe(-sign*541.f*rad) && !angle.observe(NAN));
        assert(angle.radians==sign*541.f*rad);
        assert(angle.observe(sign*540.f*rad));
    }
    for (float sign : {-1.f, 1.f}) {
        Chassis::BubinFollow follow;
        auto wheel = [&](float rel, float rotor=0, float brake=0) {
            return follow.step(p,rel,rotor,0,.002f,-1,false,brake);
        };
        for(int j=0;j<1400;++j) wheel(sign*.1f);
        assert(follow.integral == sign*.04f);
        assert(wheel(0)==0 && !follow.integral);
        assert(wheel(sign*.1f)*sign>0 && follow.integral*sign>0);
        wheel(sign*.1f,0,.35f);
        assert(!follow.integral);
        assert(wheel(sign,sign)==sign*.85f && !follow.integral);
        prepare();
        x.up=false; x.middle=true; x.stick=sign;
        for (int j=0;j<250;++j) {
            x.angle=wrap(x.angle+c.rate*x.dt);
            x.gyro_rad_s=c.rate*rad;
            x.chassis_deg_s=c.rate; // synthetic co-rotation, ID7 remains stationary
            assert(!step() && !c.angle_integral && std::abs(c.rate)<=360);
        }
        assert(std::abs(c.rate)==360);
        x.stick=0;
        assert(!step() && c.release.active() && !c.angle_integral && !c.rate_d_nm && !c.rate && !c.angle_d);
        assert(c.torque==-sign*2);
        for(float turn : {2.f,30.f,90.f,170.f}) {
            prepare();
            assert(c.request(C::Kind::relative, sign*turn, t));
            confirm();
            WorldRate sensor;
            float w=0;
            for(int j=0;j<900;++j) {
                w+=x.dt*(c.torque-.035f*w)/.062f;
                x.angle=sensor.update(x.angle,w,x.dt);
                x.gyro_rad_s=sensor.filtered;
                assert(!step() && std::abs(c.rate_d_nm)<=.25f && std::abs(c.torque)<=2);
            }
            assert(c.phase==C::settled && std::abs(c.error)<.5f);
        }
    }
}
