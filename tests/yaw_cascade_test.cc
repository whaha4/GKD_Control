#include "gimbal/yaw_cascade.hpp"
#include "chassis/infantry_tunnel_follow.hpp"
#include <cassert>

using namespace Gimbal::InfantryTunnelYaw;
using namespace std::chrono_literals;
using C = Cascade;
struct Tune {
    float yaw_angle_kp = 5, yaw_angle_ki = 0, yaw_angle_kd = 0;
    float yaw_rate_kp = 1.5f, yaw_rate_ki = .6f, yaw_rate_kd = 0;
    float yaw_rate_limit = 90, yaw_accel_deg_s2 = 350, yaw_tau_limit = 2, yaw_max_torque_nm = 5;
    float follow_kp = 1.6f, follow_ki = 0, follow_kd = 10, follow_rate_ff = 1.0f;
    float follow_max_out = 6, follow_max_iout = .2f, chassis_max_wheel_mps = .85f;
};

static void vision_feedforward_test() {
    const C::Time t{1s};
    for (float sign : {-1.f, 1.f}) {
        VisionYawRate v;
        const auto ff = [&](auto dt) { return v.feedforward(t + dt, .5f, 15.f); };
        // 跨 ±180°、非等间隔收包。1 ms 控制拍重复读同一帧不能改变速度。
        for (int ms : {0, 13, 36, 49, 55}) {
            v.observe(t + std::chrono::milliseconds(ms), wrap(sign * (179.5f + .02f * ms)));
            if (ms < 50) assert(ff(std::chrono::milliseconds(ms)) == 0);
        }
        assert(std::abs(ff(55ms) - sign * 10) < .001f);
        assert(ff(56ms) == ff(55ms) && ff(105ms) == 0);
        assert(v.feedforward(t + 55ms, 0, 15.f) == 0);
        v.observe(t + 105ms, sign * -179.f);
        assert(ff(105ms) == 0);
        v.observe(t + 130ms, sign * -178.f);
        v.observe(t + 155ms, sign * -177.f);
        assert(ff(155ms) == sign * 15);
        v.observe(t + 170ms, sign * -171.f);
        assert(ff(170ms) == 0);
        v.observe(t + 185ms, sign * -170.8f);
        assert(ff(185ms) == 0);
        v.reset();
        for (int ms = 0; ms <= 200; ++ms)
            v.observe(t + std::chrono::milliseconds(ms), sign * .01f * ms);
        assert(std::abs(ff(200ms) - sign * 5) < .001f);
        v.observe(t + 200ms, sign * 2.1f);
        assert(ff(200ms) == 0);
    }

    C c;
    Tune p;
    p.yaw_angle_kd = .2f;
    p.yaw_accel_deg_s2 = 5000.f;
    C::Input x{.dt = .001f, .auto_aim = true, .auto_yaw_ff_deg_s = 8.f};
    c.step(p, t, x);
    assert(c.rate == 5 && c.goal == 0);
    c.step(p, t + 1ms, x);
    assert(c.rate == 8 && c.angle_d == 0 && c.osc_ff == 0);
    x.auto_aim = false;
    c.step(p, t + 2ms, x);
    assert(c.rate == 3);
    c.step(p, t + 3ms, x);
    assert(c.rate == 0);
}

int main() {
    vision_feedforward_test();
    for (float kp : {0.f, -5.f, 10000.f}) {
        float goal = 0.f;
        const float delta = advance_heading(goal, 0.f, 10.f, .001f, 420.f, kp);
        assert(std::abs(delta - .01f) < 1e-6f && std::isfinite(goal));
    }
    C c;
    Tune p;
    C::Time t{1s};
    C::EncoderDifference motion;
    motion.observe(t, 179);
    motion.observe(t, 0); // same CAN packet
    assert(!motion.diff_valid);
    motion.observe(t+10ms, -179);
    assert(motion.diff_valid && std::abs(motion.diff-200)<.01f);
    motion.observe(t+20ms, 179);
    assert(std::abs(motion.diff+200)<.01f);
    motion.observe(t+50ms, 177);
    assert(!motion.diff_valid);
    C::Input x{};
    auto step = [&] {
        t += std::chrono::milliseconds(std::lround(x.dt * 1000));
        c.step(p,t,x);
        assert(std::isfinite(c.torque) && std::abs(c.torque) <= c.output_limit);
        assert(std::abs(c.rate) <= p.yaw_rate_limit);
    };
    auto prepare = [&] {
        c.reset();
        x = {179,0,0,.005f,false,true,true,true};
        step();
        assert(c.ready && c.goal == x.angle && !c.torque);
    };
    prepare();
    for (auto bad : {"YGO REL nan 1","YGO REL 181 1","YGO ABS 1 1.4","YGO ABS 2 0","YGO ABS 2 1 junk",
                     "YOSC 181 4 1","YOSC 0 4 1","YOSC 30 .4 1","YOSC 30 121 1","YOSC 30 nan 1",
                     "YMOVE REL 1 31 1"})
        assert(c.command(bad,t,1).starts_with("ERR"));
    assert(c.command("YGO ABS -179 1",t,1)=="OK YGO\n");
    assert(c.phase==C::turning && c.goal==-179 && !c.ready);
    step();
    assert(c.error==2 && c.rate==1.75f && c.torque>0);
    x.gyro_rad_s = 20*rad;
    step();
    assert(c.rate_error < 0 && c.torque < 0);
    c.disconnect();
    x.gyro_rad_s=0;
    step();
    assert(c.phase==C::cancelled && !c.rate && !c.integral);
    assert(c.command("YMOVE REL 4 -3 1",t,1)=="OK YMOVE\n");
    assert(c.head_pitch_delta==-3 && c.goal==-177);
    x.middle=false; x.up=true;
    step();
    assert(c.phase==C::cancelled && !c.head_pitch_delta && !c.ready);
    assert(!c.request(C::Kind::relative,2));
    prepare();
    assert(c.request(C::Kind::relative,180));
    x.angle -= .1f;
    for (int i=0;i<3000;++i) step();
    assert(c.phase==C::turning && c.rate>0 && c.saturated && c.torque==2 && c.integral<=.25f);
    x.stick=-1;
    step();
    assert(c.phase==C::manual && c.rate<0 && c.torque<0);
    c.hold();
    step();
    assert(!c.rate && c.goal==x.angle);
    step();
    assert(!c.rate);
    x.stick=0; step();
    x.stick=1;
    for(int i=0;i<100;++i) step();
    assert(std::abs(c.error-18)<.001f && c.rate>89.99f);
    x.stick=0;
    const auto goal=c.goal;
    step();
    assert(c.goal==goal && c.phase==C::holding && c.rate>89.99f);
    for(float sign:{-1.f,1.f}) {
        prepare();
        p.yaw_rate_limit=2000;
        p.yaw_tau_limit=p.yaw_max_torque_nm=10;
        x.stick=sign;
        for (int i=1;i<=5;++i) {
            step();
            assert(c.error==sign*10*i && c.rate==sign*1.75f*i);
        }
        for (int i=0;i<150;++i) {
            x.angle=wrap(x.angle+c.rate*x.dt);
            x.gyro_rad_s=c.rate*rad;
            step();
            assert(c.error*sign>0 && c.error*sign<180);
        }
        p.yaw_rate_limit=90;
        step();
        assert(c.stick_rate==sign*90);
        prepare();
        x.gyro_rad_s=sign*450.f*rad;
        p.yaw_tau_limit=7; step();
        assert(c.torque==-sign*7 && c.saturated);
        p.yaw_tau_limit=10; step();
        assert(c.torque==-sign*10 && c.saturated);
        p.yaw_max_torque_nm=3; step();
        assert(c.torque==-sign*3);
        p.yaw_tau_limit=2; p.yaw_max_torque_nm=5;
    }
    for (float start : {150.773f,151.538f,-179.f,179.f}) {
        prepare();
        x.angle=start;
        x.up=true; x.middle=false; step();
        x.up=false; x.middle=true; step();
        assert(c.command("YOSC 30 .5 1", t, 1)=="OK YOSC\n");
        assert(c.phase==C::oscillating && c.osc_center==start);
        for(int j=0;j<300;++j) {
            const float prev=c.goal;
            step();
            assert(std::abs(wrap(c.goal-start))<=30.001f);
            assert(std::abs(wrap(c.goal-prev))<1.9f);
        }
        c.disconnect(); step();
        assert(!c.osc_ff && !c.rate && c.phase==C::cancelled && c.goal==start);
    }
    for (int action : {0,1,2}) {
        prepare();
        assert(c.request_osc(45,2,t));
        for(int i=0;i<10;++i) step();
        if (action==0) assert(c.command("YHOLD",t,1)=="OK YHOLD\n");
        if (action==1) x.stick=.5f;
        if (action==2) { x.up=true; x.middle=false; }
        step();
        assert(c.phase==(action==1 ? C::manual : C::cancelled) && c.osc_ff==0);
    }
    // Deterministic inertial plant for logic checks, not a fitted vehicle model.
    for(float turn:{-90.f,-10.f,2.f,45.f,179.f}) {
        prepare();
        assert(c.request(C::Kind::relative,turn));
        c.disconnect(); // Native request, independent of TCP.
        float speed=0;
        for(int i=0;i<1200;++i) {
            speed += x.dt*(c.torque - .035f*speed)/.05f;
            x.angle=wrap(x.angle + speed*x.dt/rad);
            x.gyro_rad_s=speed;
            step();
        }
        assert(c.phase==C::settled && std::abs(wrap(x.angle-179-turn))<.5f);
    }
    // 位置环 I：固定误差下积分累积并抬高期望角速度。
    prepare();
    p.yaw_angle_ki = 2;
    assert(c.request(C::Kind::relative, 10));
    step();
    assert(c.rate==1.75f && !c.angle_integral);
    for (int i = 1; i < 28; ++i) step();
    assert(c.rate==49 && !c.angle_integral);
    const float first_rate = c.rate;
    for (int i = 0; i < 21; ++i) step();
    assert(c.error == 10 && c.angle_integral > 2 && c.rate > first_rate);
    x.angle=wrap(c.goal-3);
    for (int i = 0; i < 50; ++i) step();
    assert(c.error==3 && c.angle_integral==3);
    for (int i = 0; i < 100; ++i) step();
    assert(c.angle_integral==3);
    c.hold();
    step(); assert(!c.angle_integral && !c.rate);
    p.yaw_angle_ki = 0;
    // 位置环 D：实测世界角速度为负误差变化率，产生反向角速度指令。
    prepare();
    p.yaw_angle_kd = .5f;
    x.gyro_rad_s = 10 * rad;
    step(); assert(c.error == 0 && c.rate < 0 && c.torque < 0);
    p.yaw_angle_kd = 0;
    // 速度环 D 使用实测角加速度的低通微分，目标阶跃无冲击。
    prepare();
    p.yaw_rate_kd = 1;
    x.gyro_rad_s = 5 * rad;
    step(); assert(c.gyro_accel > 1 && c.rate_d_nm == -c.gyro_accel && c.torque == -2.f);
    prepare();
    assert(c.request(C::Kind::relative, 30));
    step();
    assert(c.rate_d_nm==0);
    p.yaw_rate_kd=.008f; p.yaw_angle_kp=4.5f; p.yaw_angle_ki=.2f; p.yaw_angle_kd=.2f;
    p.follow_kp=1.2f; p.follow_ki=.0004f; p.follow_kd=25; p.follow_max_iout=.04f;
    p.yaw_rate_limit=360;
    // Replay the 00:18:19 crossing and its mirror image. Multi-turn error
    // remains signed through both half turns, even after releasing the stick.
    for (float sign : {-1.f, 1.f}) {
        Chassis::InfantryTunnelFollow follow;
        auto drive = [&](float degrees, float relative_speed, float target) {
            return sign * follow.step(p, sign * degrees * rad, sign * relative_speed * rad,
                                      sign * target, .002f, -1, false);
        };
        for (float deg : {179.19f,180.f,180.51f,181.96f,200.f,300.f,360.f,450.f,539.99f,540.58f})
            assert(drive(deg, 140, 360)==.85f && !follow.ff_mps);
        for (float deg : {541.77f,540.42f,539.43f,450.f,360.f,270.f,181.f,180.f,179.f})
            assert(drive(deg, -100, 0)==.85f && follow.ff_mps==0);
        // A Hold resets PID state without reselecting the nearest revolution.
        follow.reset();
        assert(drive(200, 0, 0)==.85f);
        assert(drive(110, -60, -90)==.85f && !follow.ff_mps);
        follow.reset();
        assert(drive(0, 0, 0)==0);
        assert(drive(-10, -30, -60)<0 && !follow.ff_mps);
        // At 2 ms, the 20 ms rotor low-pass takes 1/11 of the new sample.
        assert(std::abs(follow.speed+sign*30*rad/11)<1e-5f);
    }
    for (float sign : {-1.f, 1.f}) {
        Chassis::InfantryTunnelFollow follow;
        auto wheel = [&](float rel, float rotor=0) {
            return follow.step(p,rel,rotor,0,.002f,-1,false);
        };
        for(int j=0;j<1400;++j) wheel(sign*.1f);
        assert(std::abs(wheel(sign*.1f)-sign*.12f)<1e-6f);
        assert(wheel(0)==0);
        assert(wheel(-sign*.001f)*sign<0);
        assert(wheel(sign,sign)==sign*.85f);
        for(float turn : {2.f,30.f,90.f,170.f}) {
            prepare();
            x.dt=.001f;
            assert(c.request(C::Kind::relative, sign*turn));
            step();
            WorldRate sensor;
            float w=0;
            bool reached = false;
            for(int j=0;j<12000;++j) {
                w+=x.dt*(c.torque-.035f*w)/.062f;
                // Integrate the simulated plant only. The controller reads the IMU angle.
                x.angle=wrap(x.angle+w*x.dt/rad);
                sensor.update(w,x.dt);
                x.gyro_rad_s=sensor.filtered;
                step();
                assert(std::isfinite(c.rate_d_nm) && std::abs(c.torque)<=2);
                if (j<5000 && c.phase==C::settled) reached=true;
                if (reached) assert(std::abs(c.error)<.55f);
            }
            assert(reached && c.phase==C::settled && std::abs(c.error)<.5f);
        }
    }
}
