// Linux offline test. No init(), enable(), task threads, socket or serial access.
#include <cassert>
#include <cmath>
#include <cstdio>
#include <limits>
#include <string_view>
#include "gimbal/gimbal_temp.hpp"
#include "robot_type_config.hpp"

using G = Gimbal::GimbalT;
using Neck = G::NeckState;
using namespace Gimbal::BubinPitch;
constexpr float dt = 0.005f;
constexpr float rad = 0.01745329252f;

namespace {
void feedback(Hardware::DMMotor& motor, float angle, float torque = 0) {
    can_frame f{};
    f.can_id = motor.can_info.master_id_;
    f.len = 8;
    f.data[0] = 0x10 | motor.can_info.can_id_;
    motor.unpack(f);  // Only in-memory feedback. No motor is registered.
    motor.data_ = {angle * rad, 0, torque};
}

struct Rig {
    G g{Config::gimbal_config};
    float neck, head, torque = 2.5f, neck_speed = 0.f, head_speed = 0.f;

    explicit Rig(float start) : neck(start), head(start + Config::Bubin::encoder_rel_zero_deg) {
        g.robot_set = std::make_shared<Robot::Robot_set>();
        g.armed = true;
        g.sample.has_quat = g.sample.has_gyro = true;
        g.neck_cmd_deg = neck;
        g.neck_recovering = neck < Config::Bubin::neck_min_deg;
    }

    void step(int sw, float pitch, float stick = 0, float rate = 0, float gap = 0,
              int s1 = S1_MIDDLE, float interval = dt) {
        feedback(g.neck_motor, neck, torque);
        g.neck_motor.data_.velocity = neck_speed * rad;
        feedback(g.head_motor, head);
        g.head_motor.data_.velocity = head_speed * rad;
        feedback(g.yaw_motor, Config::Bubin::yaw_zero_deg);
        g.sample.pitch = (pitch + gap) * rad;
        g.pitch_filt_valid = true;
        g.pitch_filt_rad = pitch * rad;
        g.pitch_rate_deg_s = rate;
        g.now_s += interval;
        g.bubin_apply_controls(0, stick, 0, 0, s1, sw, interval);
        g.bubin_demo_tick(interval);
        assert(!g.neck_motor.registered() && !g.head_motor.registered());
    }

    // Ideal velocity tracking for the angle and guard tests. The separate
    // dynamics fixture models inertia, actuator damping and sensor lag.
    void follow_head() {
        head_speed = g.head_mit_vel_rad_s / rad;
        head += head_speed * dt;
        assert(std::abs(g.head_plan_deg_s - head_speed) < .001f);
    }

    void contact() {
        neck = -67.3f;
        torque = 3.5f;
        for (int i = 0; i < 60; ++i) step(S2_MIDDLE, 0);
        assert(g.armed && g.mode == 'B' && g.neck_state == Neck::Hold);
    }
};
}

static void test_head_kd() {
    using namespace Config::Bubin;
    Rig r(-67.3f);
    r.contact();
    auto& g = r.g;
    auto& kd = g.robot_set->bubin_tune.head_motor_kd;
    for (float gain : {2.5f, 5.f, 0.f, .0001f, 1.05f}) {
        kd = gain;
        r.step(S2_MIDDLE, -2);
        assert(std::abs(g.head_command_kd - gain) < .00062f);
        assert(std::abs(g.head_tau_est_nm - (g.head_tff_log +
                        g.head_command_kd*g.head_mit_vel_rad_s)) < .001f);
        if (gain < .0002f) {
            const float target = g.pitch_target.deg;
            r.step(S2_MIDDLE, -2, 660);
            assert(g.head_command_kd == 0 && g.pitch_target.deg == target);
            assert(!g.head_mit_vel_rad_s && !g.pitch_target.integral_deg_s);
        } else {
            const float cap = head_max_torque_nm/g.head_command_kd/rad;
            assert(std::abs(g.head_plan_deg_s + std::min(cap, 2.f*head_imu_kp)) < .01f);
        }
    }
    kd = 5.f;
    r.step(S2_MIDDLE, 0, 660);
    assert(std::abs(g.pitch_target.rate - head_jog_speed_deg_s) < .01f);
    assert(std::abs(g.head_plan_deg_s + 1.f/rad) < .01f);
    assert(std::abs(g.head_tau_est_nm) <= head_max_torque_nm + .001f);
}

int main(int argc, char** argv) {
    using namespace Config::Bubin;
    test_head_kd();
    if (argc == 2 && std::string_view(argv[1]) == "--head-kd") return 0;
    {
        static_assert(vel_limit_deg_s == 360.f && yaw_vel_limit_deg_s == 420.f);
        static_assert(head_motor_kd == 1.5f && head_jog_speed_deg_s == 230.f);
        static_assert(neck_speed_deg_s == 300.f && neck_down_speed_deg_s == 300.f);
        static_assert(neck_accel_deg_s2 == 400.f && neck_down_accel_deg_s2 == 400.f);
        const Robot::Robot_set::Bubin_tune defaults{};
        assert(defaults.head_motor_kd == head_motor_kd);
        assert(defaults.head_imu_ki == head_imu_ki && head_imu_ki > 0.f);
        assert(defaults.neck_speed_deg_s == neck_speed_deg_s &&
               defaults.neck_down_speed_deg_s == neck_down_speed_deg_s &&
               defaults.neck_accel_deg_s2 == neck_accel_deg_s2 &&
               defaults.neck_down_accel_deg_s2 == neck_down_accel_deg_s2);
        for(float sign : {-1.f, 1.f}) {
            for (bool head_axis : {false, true}) {
                Rig r(-100.f);
                r.step(S2_UP,0.f);
                auto& motor = head_axis ? r.g.head_motor : r.g.neck_motor;
                for (float velocity : {151.f, 359.f, 360.f, 361.f}) {
                    motor.data_.velocity = sign * velocity * rad;
                    r.g.now_s += dt;
                    r.g.bubin_demo_tick(dt);
                    assert(r.g.armed == (velocity <= 360.f));
                }
                assert(r.g.rearm.blocked);
            }
            Rig yaw(-100.f);
            yaw.step(S2_UP,0);
            yaw.g.yaw_motor.data_.velocity = sign * (yaw_vel_limit_deg_s - 1.f) * rad;
            yaw.g.bubin_demo_tick(dt);
            assert(yaw.g.armed && !yaw.g.rearm.blocked);
            yaw.g.yaw_motor.data_.velocity = sign * (yaw_vel_limit_deg_s + 1.f) * rad;
            yaw.g.bubin_demo_tick(dt);
            assert(!yaw.g.armed && yaw.g.rearm.blocked);
            // 理想跟随时，验证两向自由升降均能越过原来的 90°/s 硬截断。
            Rig r(sign > 0 ? -132.f : -75.f);
            auto& tune = r.g.robot_set->bubin_tune;
            tune.neck_speed_deg_s = 110.f;
            tune.neck_down_speed_deg_s = 105.f;
            tune.neck_accel_deg_s2 = 5500.f;
            tune.neck_down_accel_deg_s2 = 950.f;
            float peak=0.f, peak_accel=0.f;
            for(int j=0; j<45; ++j) {
                r.head += r.g.neck_cmd_deg - r.neck;
                r.neck = r.g.neck_cmd_deg;
                r.neck_speed = r.g.neck_plan_deg_s;
                r.step(sign>0 ? S2_MIDDLE : S2_DOWN,0);
                peak = std::max(peak,sign * r.g.neck_plan_deg_s);
                peak_accel = std::max(peak_accel,sign * r.g.neck_ramp.accel);
            }
            assert(r.g.armed && std::abs(peak - (sign>0 ? 110.f : 105.f)) < .2f);
            assert(peak_accel > 700.f);
            NeckRamp ramp;
            constexpr float large = std::numeric_limits<float>::max();
            const float step = ramp.advance(0.f,sign * large,50.f,5.f,20.f,
                                            large,neck_jerk_deg_s3,dt);
            assert(std::isfinite(step) && sign*step > 0 && std::abs(step) <= neck_jerk_deg_s3*dt*dt);
            assert(std::isfinite(brake_room(10.f,60.f,step,large)));
        }
    }
    {
        BottomTrim trim;
        assert(trim.update(.6f, -8.f, 0.f, dt) == -.30f);
        assert(std::abs(trim.update(.15f, -8.f, 0.f, dt) + .15f) < .001f);
        assert(trim.update(.6f, -5.f, -6.f, dt) > 0.f);
        assert(trim.update(.6f, -20.f, -30.f, dt) == .30f);
        assert(trim.update(.6f, 0.f, 0.f, dt) == 0.f && !trim.valid);
        assert(trim.update(.6f, 5.f, 0.f, dt) == 0.f);
        assert(trim.update(2.f, -5.f, 0.f, dt) == 0.f);
        assert(trim.update(0.f, -5.f, 0.f, dt) == 0.f);
        assert(trim.update(-.1f, -5.f, 0.f, dt) == 0.f);
        assert(trim.update(.5f, -5.f, 0.f, .025f) == 0.f && !trim.valid);
    }
    {
        Gimbal::BubinCsv logger;
        assert(logger.open("build/pitch_checks/async_test.csv"));
        for (int i=0; i<120; ++i) logger.push(std::to_string(i) + "\n");
        assert(!logger.dropped());
    }
    {
        std::ifstream rows("build/pitch_checks/async_test.csv");
        int value;
        for (int i=0; i<120; ++i) assert((rows >> value) && value==i);
    }
    for (int dir : {-1,1}) {
        for (float interval : {.005f, .006f, .010f}) {
            NeckRamp ramp;
            float pos = dir > 0 ? neck_min_deg : -67.4f;
            float speed = 0, peak = 0, time = 0;
            // 旧的 85°/s 档仍应在不同控制周期下达到原有峰值。
            const float a = dir > 0 ? 450.f : 400.f;
            while (time < 2.f) {
                const float room = dir > 0 ? neck_slow_zone_deg - pos : pos - neck_min_deg;
                if (room <= (dir > 0 ? .05f : .1f)) break;
                speed = ramp.advance(speed, dir * 85.f, room,
                    dir > 0 ? neck_approach_deg_s : neck_bottom_speed_deg_s,
                    dir > 0 ? 14.f : neck_bottom_zone_deg, a, neck_jerk_deg_s3, interval);
                assert(std::abs(ramp.accel) <= a);
                peak = std::max(peak, std::abs(speed));
                pos += speed * interval;
                time += interval;
            }
            assert(peak > 84 && peak < 86 && time < (dir > 0 ? 1.10f : 1.30f));
            assert(std::abs(speed) < (dir > 0 ? neck_approach_deg_s + 1.f : 6.f));
            std::printf("dir %d dt %.3f travel %.3f s peak %.2f final %.2f deg/s\n",
                        dir,interval,time,peak,speed);
        }
    }
    {
        Rig r(-67.3f);
        r.contact();
        const auto& target = r.g.pitch_target;
        r.step(S2_MIDDLE,0,660);
        const float before = target.deg;
        assert(before > 0.f);
        r.step(S2_MIDDLE,0,660,0,3.1f);
        assert(target.suspended && target.rate == 0);
        assert(target.deg == before && r.g.head_mit_vel_rad_s == 0);
        r.step(S2_MIDDLE,0,660,0,2.f);
        assert(target.suspended && target.deg == before);
        r.step(S2_MIDDLE,before);
        assert(!target.suspended && target.deg == before);
    }
    {
        Rig r(-134);
        r.neck = -135;
        r.step(S2_DOWN, 0);
        assert(r.g.armed && r.g.neck_vel_deg_s == 0);
        r.neck = -137.2f;
        r.step(S2_DOWN, 0);
        assert(!r.g.armed && r.g.rearm.blocked);
    }
    float cmd = -137;
    assert(travel(cmd, -1, neck_min_deg, neck_max_deg) == cmd);
    for (int i = 0; i < 50; ++i)
        cmd = travel(cmd, 0.1f, neck_min_deg, neck_max_deg);
    assert(travel(cmd, -10, neck_min_deg, neck_max_deg) == neck_min_deg);

    for (float dir : {-1.f, 1.f}) {
        Rig r(-67.3f);
        r.contact();
        const float center = r.head;
        const auto& g = r.g;
        assert(g.head_motor.kd_ == head_motor_kd);
        for (int i=0;i<300;++i) {
            r.step(S2_MIDDLE,center-r.head,dir*660.f,-r.head_speed);
            assert(g.armed && std::abs(g.pitch_target.deg)<=imu_pitch_max_deg);
            assert(std::abs(g.pitch_target.rate)<=230.001f);
            assert(std::abs(g.head_tau_est_nm)<=5.001f && std::abs(g.head_tff_log)<=5.001f);
            r.follow_head();
            assert(std::abs(center-r.head)<=encoder_rel_limit_deg-encoder_rel_margin_deg+.001f);
        }
        assert(std::abs(g.pitch_target.deg-dir*(encoder_rel_limit_deg-encoder_rel_margin_deg))<.01f);
        // At a world limit the motor may only stop or recover inwards,
        // even with the stick still held outwards.
        r.step(S2_MIDDLE,dir*(imu_pitch_max_deg+.1f),dir*660.f);
        assert(dir*g.head_mit_vel_rad_s>=0.f && dir*g.head_tff_log>=0.f);
        r.step(S2_MIDDLE,dir*(imu_pitch_max_deg+1.f),-dir*660.f);
        assert(dir*g.head_mit_vel_rad_s>0.f);
    }
    {
        Rig r(-137);
        r.step(S2_MIDDLE, -10);
        assert(r.g.neck_cmd_deg == -137);
        r.step(S2_MIDDLE, 0);
        assert(r.g.neck_cmd_deg > -137 && r.g.neck_cmd_deg < -136.9f);
        for (int i=0; i<30; ++i) r.step(S2_MIDDLE,0);
        assert(std::abs(r.g.neck_plan_deg_s - 12.f) < .1f);
        r.neck = -134.05f;
        r.step(S2_UP, 0);
        r.step(S2_DOWN, 0);
        assert(r.g.neck_cmd_deg >= -134.05f);
    }
    {
        Rig r(-67.3f);
        r.contact();
        auto& g = r.g;
        r.step(S2_MIDDLE, -2);
        assert(std::abs(g.head_mit_vel_rad_s/rad + 2.f*head_imu_kp) < .01f);
        assert(std::abs(g.head_tff_log - head_gravity(r.neck*rad)) < .001f);
        assert(std::abs(g.head_tau_est_nm - (g.head_tff_log + head_motor_kd*g.head_mit_vel_rad_s)) < .001f);
        for (int i = 0; i < 18; ++i) r.step(S2_MIDDLE, 0, 660);
        const float target = g.pitch_target.deg;
        assert(target > 0);
        r.step(S2_MIDDLE, 0);
        assert(g.pitch_target.deg == target && g.pitch_target.rate == 0);
        r.step(S2_MIDDLE, -10.55f, 660, 0, 5.78f);
        assert(g.pitch_target.suspended && g.pitch_target.deg == target);
        r.step(S2_MIDDLE, -2, 0, 0, 2);
        assert(g.pitch_target.suspended);
        r.step(S2_MIDDLE, 0);
        assert(!g.pitch_target.suspended);
        for (int i = 0; i < 130; ++i) r.step(S2_DOWN, 8);
        assert(g.neck_state == Neck::Hold && g.mode == 'A' && g.preload_nm > 0);
        for (int i = 0; i < 30; ++i) r.step(S2_DOWN, 0);
        r.step(S2_DOWN, 0, 0, 12);
        for (int i = 0; i < 30; ++i) r.step(S2_DOWN, 0);
        assert(g.neck_state == Neck::Hold);
        r.step(S2_MIDDLE, 0);
        assert(g.mode == 'B' && g.neck_state == Neck::Hold);
        for (int i = 0; i < 55; ++i) r.step(S2_DOWN, 0);
        assert(g.neck_state == Neck::Release);
        r.step(S2_DOWN, 4);
        assert(g.neck_state == Neck::Hold);
        for (int i = 0; i < 55; ++i) r.step(S2_DOWN, 0);
        r.step(S2_MIDDLE, 0);
        assert(g.neck_state == Neck::Hold && g.mode == 'B');
        for (int i = 0; i < 150; ++i) r.step(S2_DOWN, 0);
        assert(g.armed && g.neck_state == Neck::Free && g.neck_cmd_deg < r.neck);
        for (int i = 0; i < 350; ++i) {
            r.head += g.neck_cmd_deg - r.neck;
            r.neck = g.neck_cmd_deg;
            r.step(S2_DOWN, 0);
            assert(g.neck_cmd_deg >= neck_min_deg);
        }
        assert(g.armed && std::abs(g.neck_cmd_deg - (neck_min_deg + bottom_margin_deg)) < .10f);
    }
    {
        Rig r(-67.3f);
        r.contact();
        // Individually both angles fall within the level tolerance, but they disagree.
        for (int i = 0; i < 80; ++i) r.step(S2_DOWN, -2, 0, 0, 4);
        assert(r.g.neck_state == Neck::Hold && r.g.pitch_target.suspended);
        for (int i = 0; i < 45; ++i) r.step(S2_DOWN, 0);
        assert(r.g.neck_state == Neck::Release);
        for (int i = 0; i < 110; ++i) r.step(S2_DOWN, 0, 0, 12);
        assert(r.g.neck_state == Neck::Hold);
    }
    {
        Rig r(-67.3f);
        r.contact();
        const float initial_head = r.head;
        // Ideal encoder response to a base tilt, then a constant stick request.
        for (int i = 0; i < 750; ++i) {
            float measured = -3.6f - (r.head - initial_head);
            r.step(S2_MIDDLE, measured, i >= 250 && i < 450 ? 660 : 0,-r.head_speed);
            r.follow_head();
            assert(std::abs(measured) <= imu_pitch_max_deg);
            if (i == 249) assert(std::abs(measured) < .05f);
        }
        const float reachable = encoder_rel_limit_deg - encoder_rel_margin_deg - 3.6f;
        assert(std::abs(r.g.pitch_target.deg - reachable) < .01f);
        assert(std::abs(-3.6f - (r.head - initial_head) - reachable) < .05f);
        r.step(S2_MIDDLE, imu_pitch_max_deg+.4f, 660);
        assert(r.g.head_mit_vel_rad_s >= 0.f && r.g.head_tff_log >= 0.f);
    }
    for (float stuck : {-95.f, -70.f}) {
        Rig r(stuck);
        r.g.homing = true;
        r.g.homing_step = G::HomingStep::Raise;
        for (int i = 0; i < 850 && r.g.armed; ++i) r.step(S2_MIDDLE, 0);
        assert(!r.g.armed && r.g.rearm.blocked);
        assert(stuck == -95 ? r.g.now_s < 1.2 : r.g.now_s >= 4);
    }
    {
        Rig r(-105); // 反转后仍有匀速区，避开上方提前制动段
        auto& g = r.g;
        auto& tune = g.robot_set->bubin_tune;
        tune.neck_down_speed_deg_s = 25.f;
        tune.neck_down_accel_deg_s2 = 200.f;
        tune.neck_speed_deg_s = 55.f;
        for (int i = 0; i < 60; ++i) {
            r.head += g.neck_cmd_deg - r.neck;
            r.neck = g.neck_cmd_deg;
            r.step(S2_DOWN, 0);
            assert(std::abs(g.neck_ramp.accel) <= 200.f);
        }
        assert(std::abs(g.neck_plan_deg_s + 25.f) < .15f);
        for (int i = 0; i < 60; ++i) {
            r.head += g.neck_cmd_deg - r.neck;
            r.neck = g.neck_cmd_deg;
            r.step(S2_MIDDLE, 0);
        }
        assert(std::abs(g.neck_plan_deg_s - 55.f) < .15f);
    }
    {
        Rig normal(-110), early(-110);
        // 用能实际达到巡航速度的旧档比较减速区，短行程高速档受制动距离约束。
        for (Rig* r : {&normal, &early}) r->g.robot_set->bubin_tune.neck_down_speed_deg_s = 85.f;
        early.g.robot_set->bubin_tune.neck_bottom_zone_deg = 30.f;
        for (int i = 0; i < 42; ++i) {
            for (Rig* r : {&normal, &early}) {
                r->head += r->g.neck_cmd_deg - r->neck;
                r->neck = r->g.neck_cmd_deg;
                r->step(S2_DOWN, 0);
            }
        }
        assert(early.g.neck_plan_deg_s > normal.g.neck_plan_deg_s + 5.f);
    }
    {
        Rig r(-95);
        auto& g = r.g;
        auto& rs = *g.robot_set;
        rs.bubin_tune.neck_head_ff = .75f;
        rs.bubin_tune.neck_damp_nm_s_per_rad = .5f;
        r.neck -= .4f;
        r.step(S2_UP, 0);
        assert(std::abs(g.head_mit_vel_rad_s) < .001f); // position change alone is not a velocity
        r.neck_speed = -80.f;
        r.step(S2_UP, 0);
        assert(std::abs(g.head_plan_deg_s + 60.f) < .01f);
        assert(std::abs(g.head_mit_vel_rad_s/rad + 60.f) < .01f);
        g.neck_motor.data_.velocity = -.8f;
        g.head_motor.data_.velocity = -.4f;
        g.bubin_publish_telemetry();
        assert(std::abs(rs.neck_velocity_deg_s + .8f / rad) < .001f);
        assert(std::abs(rs.head_velocity_deg_s + .4f / rad) < .001f);
        assert(rs.head_plan_deg_s == g.head_plan_deg_s && rs.neck_plan_deg_s == g.neck_plan_deg_s);
        assert(rs.head_tff_nm == g.head_tff_log && rs.neck_tff_nm == g.neck_tff_log);
        g.bubin_demo_tick(dt);
        float p = rs.bubin_tune.neck_pos_kp * (g.neck_cmd_deg - r.neck) * rad;
        assert(std::abs(g.neck_tff_log - (g.neck_model_nm + p + g.neck_integral + .4f)) < .001f);
        g.bubin_lock("test");
        g.bubin_publish_telemetry();
        assert(!rs.neck_plan_deg_s && !rs.head_plan_deg_s && !rs.neck_tff_nm && !rs.head_tff_nm);
    }
    {
        // 合力矩约束同时包含驱动器 Kd。边界处禁止继续向外增加指令。
        for (float sign : {-1.f, 1.f}) {
            float i = 0.f;
            auto out = mit_command(sign*1.4f, -sign*1.8f, 1.5f, sign*4.2f, 5.f, i, sign*.1f);
            assert(i == 0.f && std::abs(out.tff) < .21f);
            assert(std::abs(out.estimated - sign*5.f) < 1.e-5f);
            auto edge = mit_command(sign, 0, 1.5f, sign, 5.f, i, 0, sign < 0, sign > 0);
            assert(edge.velocity == 0.f && edge.tff == 0.f);
            auto off = mit_command(sign, sign*2.f, 1.5f, sign, 0.f, i, 0);
            assert(off.velocity == 0.f && off.tff == 0.f);
        }
        assert(brake_room(12,100,35,400) < brake_room(12,35,35,400));
        assert(neck_gravity(-134*rad) > neck_gravity(-70*rad));
    }
    {
        Rig r(-95);
        auto& g = r.g;
        for (int j=0;j<48;++j) {
            r.head += g.neck_cmd_deg - r.neck;
            r.neck = g.neck_cmd_deg;
            r.neck_speed=g.neck_plan_deg_s;
            r.step(S2_DOWN,0);
        }
        assert(g.neck_mit_vel_rad_s < -1.f && g.head_mit_vel_rad_s < 0.f);
        g.neck_motor.data_.velocity = -80*rad;
        g.now_s += dt;
        g.bubin_apply_controls(0,0,0,0,S1_MIDDLE,S2_MIDDLE,dt);
        g.bubin_demo_tick(dt);
        assert(g.neck_reversing && !g.neck_mit_vel_rad_s && !g.neck_plan_deg_s);
        assert(std::abs(g.neck_cmd_deg - r.neck) < .01f);
        r.neck_speed=0;
        r.step(S2_MIDDLE,0);
        assert(!g.neck_reversing && g.neck_plan_deg_s > 0.f);
        r.step(S2_MIDDLE,0,0,0,5);
        assert(g.level_paused && g.pitch_target.suspended);
        assert(!g.neck_mit_vel_rad_s && !g.head_mit_vel_rad_s);
    }
    {
        Rig r(neck_slow_zone_deg - 1.f);
        auto& g = r.g;
        g.neck_cmd_deg = neck_slow_zone_deg;
        r.step(S2_UP,0);
        g.neck_cmd_deg = neck_slow_zone_deg;
        g.neck_motor.data_.velocity = 19.f*rad;
        g.now_s += dt;
        g.bubin_apply_controls(0,0,0,0,S1_MIDDLE,S2_MIDDLE,dt);
        g.bubin_demo_tick(dt);
        assert(g.neck_state == Neck::Free && !g.neck_mit_vel_rad_s);
        r.step(S2_MIDDLE,0);
        assert(g.neck_state == Neck::Approach && g.neck_mit_vel_rad_s > 0.f);
        assert(g.neck_cmd_deg == neck_slow_zone_deg); // No extra position step on entry.
        r.neck_speed = 11.f;
        r.torque = 2.36f;
        r.step(S2_MIDDLE,0);
        assert(g.neck_baseline_valid && g.neck_baseline_torque == r.torque);
        assert(g.neck_cmd_deg > neck_slow_zone_deg && g.neck_plan_deg_s <= neck_approach_deg_s);
        r.step(S2_UP,0);
        assert(g.neck_state == Neck::Free && !g.neck_baseline_valid && !g.neck_mit_vel_rad_s);
    }
    {
        // 正常衔接保持速度前馈，接近顶位时渐退。姿态暂停不积分，恢复时从低速起步。
        Rig r(neck_slow_zone_deg - .08f);
        auto& g = r.g;
        g.neck_plan_deg_s = g.neck_vel_deg_s = neck_approach_deg_s;
        r.neck_speed = 17.f;
        r.step(S2_MIDDLE,0);
        assert(g.neck_state == Neck::Approach && g.neck_mit_vel_rad_s > 14.f*rad);
        assert(g.head_mit_vel_rad_s > 0.f);
        assert(g.neck_cmd_deg - r.neck < .091f);
        const float pos = g.neck_cmd_deg, integral = g.neck_integral;
        r.step(S2_MIDDLE,4);
        assert(g.level_paused && !g.neck_plan_deg_s && !g.neck_mit_vel_rad_s);
        assert(g.head_mit_vel_rad_s>0.f); // level the head while the neck waits
        assert(g.neck_cmd_deg == pos && g.neck_integral == integral);
        g.robot_set->bubin_tune.neck_speed_deg_s = 0.f;
        r.step(S2_MIDDLE,0);
        assert(!g.neck_plan_deg_s && !g.neck_mit_vel_rad_s && g.neck_cmd_deg == pos);
        g.robot_set->bubin_tune.neck_speed_deg_s = neck_speed_deg_s;
        r.step(S2_MIDDLE,0);
        assert(g.neck_plan_deg_s > 0 && g.neck_plan_deg_s < 3.f);
        float prev = 100.f;
        for(int i=0; i<90; ++i) {
            r.head += g.neck_cmd_deg - r.neck;
            r.neck = g.neck_cmd_deg;
            r.neck_speed = g.neck_plan_deg_s;
            r.step(S2_MIDDLE,0);
            if (i>10) assert(g.neck_mit_vel_rad_s <= prev + 1.e-5f);
            prev = g.neck_mit_vel_rad_s;
            if(r.neck >= neck_max_deg) break;
        }
        assert(r.neck >= neck_max_deg && !g.neck_mit_vel_rad_s && g.neck_plan_deg_s == neck_probe_deg_s);
        r.step(S2_DOWN,0);
        assert(g.neck_state == Neck::Free && g.contact_since_s < 0.);
    }
    {
        // 17:43 日志中接近起点颈速约 13°/s，头部 MIT 速度原先会从 11.6 突降到零。
        Rig r(neck_slow_zone_deg - .06f);
        auto& g = r.g;
        g.neck_plan_deg_s = g.neck_vel_deg_s = 16.5f;
        r.neck_speed = 13.f;
        r.step(S2_MIDDLE,0);
        assert(g.neck_state == Neck::Approach && g.head_mit_vel_rad_s > 10.f*rad);
        assert(g.neck_plan_deg_s == 16.5f); // 切换当拍不跳到新上限
        r.step(S2_MIDDLE,0);
        assert(g.neck_plan_deg_s == neck_approach_deg_s);
        r.neck_speed = 0.f;
        r.step(S2_MIDDLE,0);
        assert(g.neck_plan_deg_s > 0.f && !g.head_mit_vel_rad_s);
        r.neck_speed = 12.f;
        r.head = r.neck + encoder_rel_zero_deg + encoder_rel_limit_deg + .1f;
        r.step(S2_MIDDLE,0);
        assert(g.level_paused && g.head_mit_vel_rad_s<=0.f && !g.neck_mit_vel_rad_s);
    }
    {
        // 实测或指令任一先到最后 1° 都要减速，标称顶位处不再给 MIT 速度。
        for (bool ahead : {false, true}) {
            for (float room : {1.5f, 1.f, .5f, 0.f}) {
                const float leading = neck_max_deg - room;
                Rig r(leading - (ahead ? .25f : 0.f));
                auto& g = r.g;
                g.neck_state = Neck::Approach;
                g.neck_plan_deg_s = 18.f;
                g.neck_cmd_deg = leading - (ahead ? 0.f : .25f);
                r.neck_speed = 12.f;
                r.step(S2_MIDDLE,0);
                const float expected = room >= 1.f ? 18.f : (room == .5f ? 14.25f : 10.5f);
                assert(g.neck_state == Neck::Approach && std::abs(g.neck_plan_deg_s-expected)<.001f);
                if (room == 0.f) assert(!g.neck_mit_vel_rad_s);
                else assert(g.neck_mit_vel_rad_s > 0.f && g.neck_mit_vel_rad_s < expected*rad);
                g.robot_set->bubin_tune.neck_speed_deg_s = 7.f;
                r.step(S2_MIDDLE,0);
                assert(g.neck_plan_deg_s == 7.f);
            }
        }
    }
    {
        // 日志中 −67.88° 仅停约 40 ms，又以 4.6°/s 继续上行。
        Rig r(-67.88f);
        auto& g = r.g;
        r.torque = 3.1f;
        for(int i=0;i<9;++i) r.step(S2_MIDDLE,0);
        assert(g.neck_state == Neck::Approach && g.contact_since_s >= 0.);
        assert(!g.neck_mit_vel_rad_s && !g.neck_plan_deg_s);
        const float pos = g.neck_cmd_deg;
        r.neck_speed = 4.6f;
        r.step(S2_MIDDLE,0);
        assert(g.contact_since_s < 0. && g.neck_cmd_deg > pos);
        r.neck_speed = 0.f;
        r.neck = -67.09f;
        g.neck_cmd_deg = r.neck + 3.f;
        g.neck_integral = 1.5f;
        const float frozen = g.neck_cmd_deg;
        const float cap = neck_default_gravity_nm + contact_torque_margin_nm + contact_cap_margin_nm;
        for(int interruption=0;interruption<3;++interruption) {
            r.torque = 4.9f;
            for(int i=0;i<50;++i) {
                r.step(S2_MIDDLE,0);
                assert(g.neck_state == Neck::Approach && g.contact_since_s >= 0.);
                assert(g.neck_cmd_deg == frozen && g.neck_integral == 1.5f);
                assert(!g.neck_mit_vel_rad_s && !g.neck_plan_deg_s && g.neck_tff_log <= cap);
            }
            if(interruption == 0) r.step(S2_MIDDLE,4.f);
            if(interruption == 1) {
                r.torque = neck_default_gravity_nm + contact_torque_margin_nm;
                r.step(S2_MIDDLE,0);
            }
            if(interruption == 2) break;
            assert(g.contact_since_s < 0. && g.neck_tff_log <= cap);
            g.neck_cmd_deg = frozen;
        }
        const double since = g.contact_since_s;
        for(int i=0; i<2; ++i) r.step(S2_MIDDLE,0);
        assert(g.now_s - since >= contact_confirm_s && g.neck_state == Neck::Hold && g.mode == 'B');
        assert(!g.neck_integral && !g.neck_mit_vel_rad_s);
    }
    {
        // A delayed tick cannot complete a contact based on missing samples or raise the torque limit.
        Rig r(-67.3f);
        r.torque = 3.4f;
        r.g.neck_integral = 2.f;
        r.g.robot_set->bubin_tune.neck_max_torque_nm = 2.7f;
        for(int i=0; i<48; ++i) r.step(S2_MIDDLE,0);
        assert(r.g.contact_since_s >= 0. && r.g.neck_tff_log <= 2.7f);
        r.g.now_s += .030;
        r.g.bubin_demo_tick(.030f);
        assert(r.g.neck_state == Neck::Approach && r.g.contact_since_s < 0.);
        assert(!r.g.neck_plan_deg_s && !r.g.neck_mit_vel_rad_s && r.g.neck_tff_log <= 2.7f);
    }
    {
        Rig r(-70.f);
        for (int j=0; j<850 && r.g.armed; ++j) {
            r.torque = j%40 ? 3.6f : 2.4f;
            r.step(S2_MIDDLE,0);
        }
        assert(!r.g.armed && r.g.rearm.blocked && r.g.now_s >= 4. && r.g.now_s < 4.1);
    }
    {
        Rig r(-67.3f);
        r.contact();
        auto& g = r.g;
        assert(!g.neck_mit_vel_rad_s);
        const float base = g.gravity_hold_nm;
        for (int j=0;j<160 && g.neck_state!=Neck::Free;++j) r.step(S2_DOWN,0);
        assert(g.neck_state == Neck::Free);
        assert(std::abs(g.neck_tff_log-base)<.001f && std::abs(g.neck_integral)<.001f);
        r.step(S2_DOWN,0);
        assert(g.neck_mit_vel_rad_s < 0.f);
        g.bubin_lock("test ff");
        g.bubin_publish_telemetry();
        assert(!g.neck_mit_vel_rad_s && !g.head_mit_vel_rad_s);
        assert(!g.robot_set->neck_tau_est_nm && !g.robot_set->head_tau_est_nm);
    }
    {
        // 冻结一个周期后，反向请求仍须等待惯性滑行结束。
        Rig r(-95);
        auto& g = r.g;
        r.step(S2_DOWN,0);
        r.step(S2_UP,0);
        g.neck_integral = -.3f;
        g.neck_motor.data_.velocity = -60.f * rad;
        g.now_s += dt;
        g.bubin_apply_controls(0,0,0,0,S1_MIDDLE,S2_MIDDLE,dt);
        g.bubin_demo_tick(dt);
        assert(g.neck_reversing && !g.neck_mit_vel_rad_s);
        assert(g.head_mit_vel_rad_s < 0.f); // measured coast, not requested direction
        assert(std::abs(g.neck_integral) < 1e-5f);
        r.step(S2_MIDDLE,0);
        assert(g.neck_mit_vel_rad_s > 0.f);
    }
    {
        // The manual command must expire before the chassis-wide RC watchdog.
        Robot::Robot_set::Bubin_rc_snapshot rc{};
        rc.ch1 = 660;
        rc.stamp(1000,true,true,rc_deadband,rc_timeout_ms);
        const auto end = rc.rx_ms + head_manual_rc_timeout_ms;
        assert(rc.fresh(end-1,head_manual_rc_timeout_ms));
        assert(!rc.fresh(end,head_manual_rc_timeout_ms) && rc.fresh(end,rc_timeout_ms));
    }
    for (float dir : {-1.f,1.f}) {
        Rig r(-67.3f);
        r.contact();
        const auto& g = r.g;
        const auto& target = g.pitch_target;
        r.step(S2_MIDDLE,0.f,dir*660.f);
        const float speed = std::min(head_jog_speed_deg_s,head_max_torque_nm/g.head_command_kd/rad);
        assert(std::abs(dir*target.rate-head_jog_speed_deg_s)<.001f);
        assert(std::abs(dir*g.head_plan_deg_s+speed)<.001f);
        assert(std::abs(target.deg-target.rate*dt)<.001f);
        const float held = target.deg;
        r.step(S2_MIDDLE,held,0,dir*90.f);
        assert(target.rate==0 && target.deg==held && std::abs(g.head_mit_vel_rad_s)<1.e-5f);
        r.step(S2_MIDDLE,held,dir*660.f);
        const float turn = target.deg;
        // A reversed stick must not continue pushing in the original direction.
        r.head_speed = -dir*90.f;
        r.step(S2_MIDDLE,turn,-dir*660.f,dir*90.f);
        assert(dir*(target.deg-turn)<0 && dir*target.rate<0 && dir*g.head_mit_vel_rad_s>0);
        r.head_speed = 0.f;
        for(int i=0;i<3;++i) r.step(S2_MIDDLE,target.deg,-dir*660.f);
        assert(dir*target.rate<0 && dir*g.head_mit_vel_rad_s>0);
        // No catch-up step after a control overrun or a stale IMU sample.
        const float before=target.deg;
        // Above the 10 ms Pitch gate but below the independent 25 ms yaw trip.
        r.step(S2_MIDDLE,before,-dir*660.f,0,0,S1_MIDDLE,.015f);
        assert(g.armed && target.rate==0 && target.deg==before && !g.head_mit_vel_rad_s);
        r.g.sample.age_s=.030f;
        r.step(S2_MIDDLE,before,-dir*660.f);
        assert(g.armed && target.rate==0 && target.deg==before && !g.head_mit_vel_rad_s);
        r.g.sample.age_s=0.f;
        r.step(S2_MIDDLE,before,-dir*660.f);
        assert(dir*target.rate<0);
    }
    for (float dir : {-1.f,1.f}) {
        Rig r(-67.3f);
        r.contact();
        auto& g = r.g;
        auto& target = g.pitch_target;
        auto& tune = g.robot_set->bubin_tune;
        const float end = dir * imu_pitch_max_deg;
        target.deg = end;
        // 满杆不变，复现末端回弹。旧逻辑把反向的实测速度当成打反杆。
        r.step(S2_MIDDLE,end,dir*660);
        r.head_speed = dir*15.f;
        for (int i=0;i<30;++i) {
            r.step(S2_MIDDLE,end-dir*(.5f+.05f*i),dir*660,-dir*15.f);
            assert(target.deg == end && !target.rate && !target.integral_deg_s);
            assert(dir*g.head_plan_deg_s < -5.f);
        }
        r.head_speed = 0.f;
        const auto hold = [&](float stick=0.f) { r.step(S2_MIDDLE,end-dir*2.f,stick); };
        hold(dir*660.f);
        assert(std::abs(target.integral_deg_s-dir*head_imu_ki*2*dt)<.001f);
        for (int i=0;i<600;++i) hold(dir*660.f);
        assert(dir*target.integral_deg_s == head_imu_i_max_deg_s);
        hold();
        assert(dir*target.integral_deg_s == head_imu_i_max_deg_s);
        assert(std::abs(g.head_plan_deg_s+dir*(head_imu_kp*2.f+head_imu_i_max_deg_s))<.01f);
        r.step(S2_MIDDLE,end+dir*.3f);
        assert(!target.integral_deg_s && dir*g.head_plan_deg_s>0.f);
        hold();
        // 四元数角还没赶上，保护参考已越过目标，不能继续按原方向累加。
        r.step(S2_MIDDLE,end+dir*.3f,0,0,-dir*.4f);
        assert(!target.integral_deg_s);

        // 速度受限、MIT 合成力矩受限和大误差时，不增加同向积分。
        tune.head_jog_speed_deg_s=10.f;
        hold();
        assert(!target.integral_deg_s);
        tune.head_jog_speed_deg_s=head_jog_speed_deg_s;
        tune.head_gravity_scale=0.f;
        tune.head_max_torque_nm=.2f;
        hold();
        assert(!target.integral_deg_s);
        tune.head_max_torque_nm=head_max_torque_nm;
        r.step(S2_MIDDLE,0.f);
        assert(!target.integral_deg_s);
        hold();
        assert(dir*target.integral_deg_s>0.f);
        tune.head_imu_ki=0.f;
        hold();
        assert(!target.integral_deg_s && std::abs(g.head_plan_deg_s+dir*head_imu_kp*2.f)<.01f);
        tune.head_imu_ki=head_imu_ki;
        hold();
        assert(dir*target.integral_deg_s>0.f);
        g.sample.age_s=.02f;
        hold();
        assert(!target.integral_deg_s && !g.head_plan_deg_s);
        g.sample.age_s=0.f;
        hold();
        assert(dir*target.integral_deg_s>0.f);
        // 反打立即给反向指令，清除旧方向积分。
        r.head_speed=-dir*90.f;
        for (int i=0;i<3;++i) {
            r.step(S2_MIDDLE,end-dir*2.f,-dir*660.f,dir*90.f);
            assert(!target.integral_deg_s && dir*target.rate<0 && dir*g.head_plan_deg_s>0);
        }
        r.head_speed=0.f;
        r.step(S2_MIDDLE,end,-dir*660.f);
        assert(dir*target.rate<0.f && dir*g.head_plan_deg_s>0.f);
    }
    for (int scenario=0; scenario<6; ++scenario) {
        Rig r(-67.3f);
        r.contact();
        auto& g = r.g;
        for (int j=0;j<50;++j) r.step(S2_MIDDLE,-2.f);
        assert(g.pitch_target.integral_deg_s>0.f);
        switch (scenario) {
        case 0: r.step(S2_MIDDLE,-2.f,0,0,3.2f); break;
        case 1: r.head -= encoder_rel_limit_deg; r.step(S2_MIDDLE,-2.f); break;
        case 2: r.step(S2_MIDDLE,imu_pitch_max_deg+.1f); break;
        case 3: r.step(S2_DOWN,-2.f); break;
        case 4: g.pitch_target_delta_pending=1.f; r.step(S2_MIDDLE,-2.f); break;
        case 5: g.bubin_lock("test"); break;
        }
        assert(!g.pitch_target.integral_deg_s);
    }
    for (float dir : {-1.f,1.f}) for (bool use_encoder : {false,true}) {
        // 即便满杆，角度目标也只能落在可达区间；限位前不再按停车距离规划速度。
        Rig r(-67.3f);
        r.contact();
        constexpr float room = 1.5f;
        const float angle = use_encoder ? 0.f : dir * (imu_pitch_max_deg-room);
        if (use_encoder) r.head -= dir*(encoder_rel_limit_deg-encoder_rel_margin_deg-room);
        r.g.pitch_target.deg = angle;
        r.step(S2_MIDDLE, angle, dir*660.f);
        assert(std::abs(dir*r.g.pitch_target.rate - head_jog_speed_deg_s)<.01f);
        assert(std::abs(-dir*r.g.head_plan_deg_s - head_imu_kp*room)<.01f);
        for (int j=0; j<3; ++j) r.step(S2_MIDDLE, angle, dir*660.f);
        assert(std::abs(r.g.pitch_target.deg - angle - dir*room)<.001f);
        assert(!r.g.pitch_target.rate && std::abs(-dir*r.g.head_plan_deg_s - head_imu_kp*room)<1.f);
    }
    {
        // 00:50:43 日志：目标先到上限，实际只有 11.58°，相对角 13.12°。
        Rig r(-67.3f);
        r.contact();
        r.g.pitch_target.deg = 20.f;
        r.head -= 13.12f;
        r.step(S2_MIDDLE, 11.58f, 660.f, 150.f);
        assert(-r.g.head_plan_deg_s > 180.f);
        // 启动时卡在回平阈值外，回平速度饱和时不积累，未饱和时可以补静差。
        Rig home(-78.89f);
        home.g.homing = true;
        home.g.homing_step = G::HomingStep::Raise;
        for(int j=0; j<60; ++j) home.step(S2_MIDDLE,-3.7f);
        assert(home.g.level_paused && home.g.head_plan_deg_s < -49.f);
        assert(!home.g.pitch_target.integral_deg_s);
        home.step(S2_MIDDLE, -1.f);
        home.step(S2_MIDDLE, -1.f);
        assert(home.g.pitch_target.integral_deg_s > 0.f);
    }
    for (float dir : {-1.f,1.f}) for (bool firing : {true,false}) {
        // Check both the switch and the post-fire filtering interval.
        Rig r(-67.3f);
        r.contact();
        r.g.fire_quiet_s=firing ? 0.f : .5f;
        float peak=0.f;
        for (int i=0;i<25;++i) {
            r.step(S2_MIDDLE,r.g.pitch_target.deg,dir*660.f,0,0,firing ? S1_UP : S1_MIDDLE);
            const float rate=dir*r.g.pitch_target.rate;
            assert(r.g.armed && rate>=0.f && rate<=60.001f);
            assert(std::abs(r.g.head_plan_deg_s)<=60.001f);
            peak=std::max(peak,rate);
        }
        assert(peak>59.f);
    }
    {
        Rig r(-95);
        auto& g = r.g;
        g.robot_set->bubin_tune.neck_down_speed_deg_s = 0.f;
        for (int j=0;j<80;++j) r.step(S2_DOWN,0);
        assert(!g.neck_mit_vel_rad_s && !g.neck_plan_deg_s && g.neck_cmd_deg == -95.f);
        r.neck = -135.f;
        r.step(S2_DOWN,0);
        assert(g.neck_mit_vel_rad_s >= 0.f && g.neck_tff_log >= 0.f);
    }
    {
        // 真实启动低头约 34.7°。只允许平滑回正，即使 IMU 误报水平也不能低头更深。
        Rig r(-96.53f);
        auto& g = r.g;
        g.homing = true;
        g.homing_step = G::HomingStep::Raise;
        r.head = 147.90f;
        r.step(S2_MIDDLE,0.f);
        assert(g.armed && g.neck_cmd_deg == r.neck && g.level_paused);
        assert(g.head_mit_vel_rad_s <= 0.f && g.head_tff_log <= 0.f);
        r.step(S2_MIDDLE,-34.39f);
        assert(g.head_mit_vel_rad_s < 0.f && -g.head_mit_vel_rad_s*dt/rad < .26f);
        assert(g.head_tff_log <= 0.f);
        r.head = r.neck + encoder_rel_zero_deg + 19.f;
        r.step(S2_MIDDLE,-19.f);
        assert(g.head_plan_deg_s < 0.f && g.head_plan_deg_s >= -50.001f);
    }
    {
        Rig r(-95);
        for (int i=0; i<12; ++i) r.step(S2_MIDDLE,0.f);
        assert(r.g.neck_plan_deg_s > 0.f);
        r.g.neck_integral = 1.f;
        r.g.sample.age_s = .02f;
        r.step(S2_MIDDLE,0.f);
        assert(r.g.level_paused && !r.g.neck_plan_deg_s && !r.g.neck_integral);
        assert(std::abs(r.g.neck_cmd_deg-r.neck)<.001f);
    }
    {
        Rig r(-67.3f);
        r.contact();
        auto& g = r.g;
        auto& tune = g.robot_set->bubin_tune;
        tune.head_jog_speed_deg_s = 40.f;
        r.step(S2_MIDDLE,-3.f,660.f);
        assert(std::abs(g.pitch_target.rate-40.f)<.001f && std::abs(g.head_plan_deg_s)<=40.001f);
        tune.head_max_torque_nm = 0.f;
        r.step(S2_MIDDLE,0.f,660.f);
        assert(!g.pitch_target.rate && !g.head_plan_deg_s);
        tune.head_max_torque_nm = 5.f;
        g.pitch_target_delta_pending = 6.f;
        r.g.sample.age_s = .02f;
        const auto held = g.pitch_target.deg;
        r.step(S2_MIDDLE,0.f);
        r.g.sample.age_s = 0.f;
        r.step(S2_MIDDLE,0.f);
        assert(g.pitch_target.deg == held);
    }
    for (float sign : {-1.f,1.f}) {
        // 已有一拍向外纠偏；编码器到界后必须立即撤掉主动向外指令。
        Rig r(-67.3f);
        r.contact();
        auto& g = r.g;
        const float center = r.neck + encoder_rel_zero_deg;
        r.step(S2_MIDDLE,-sign * 2.f);
        assert(sign * g.head_mit_vel_rad_s < 0.f);
        r.head = center - sign * (encoder_rel_limit_deg + .1f);
        r.step(S2_MIDDLE,-sign * 2.f);
        assert(g.armed && g.neck_state == Neck::Hold && g.neck_tff_log > 0.f);
        assert(sign * g.head_mit_vel_rad_s >= 0.f && sign * g.head_tff_log >= 0.f);
        r.step(S2_MIDDLE,sign * 2.f);
        assert(sign * g.head_mit_vel_rad_s > 0.f);
        // IMU 和编码器要求相反时，两侧均不得主动向外驱动。
        r.step(S2_MIDDLE,-sign * (imu_pitch_max_deg+1.f));
        assert(g.head_mit_vel_rad_s == 0.f && g.head_tff_log == 0.f);
        assert(g.head_plan_deg_s == 0.f);
    }
    for (float sign : {-1.f,1.f}) {
        Rig r(-67.3f);
        r.contact();
        auto& g = r.g;
        const float center = encoder_rel_zero_deg + r.neck;
        // 回中状态下 IMU 持续偏低或偏高，编码器限位须单独起效。
        for (int j=0;j<1800;++j) {
            r.step(S2_MIDDLE,-sign * 2.f);
            r.follow_head();
            assert(g.armed && g.pitch_target.deg == 0.f);
            assert(std::abs(center - r.head) <= encoder_rel_limit_deg - encoder_rel_margin_deg + .001f);
        }
        assert(sign * (center - r.head) > encoder_rel_limit_deg - 1.f);
        assert(std::abs(g.head_mit_vel_rad_s) < .001f);
    }
    // Yaw homing follows neck contact. Exercise the actual gate without enabling any motor.
    for (float sign : {-1.f, 1.f}) {
        Rig r(-67.3f);
        auto& g = r.g;
        g.homing = true;
        g.homing_step = G::HomingStep::YawZero;
        g.yaw_home_start_s = 0;
        auto tick = [&](double t, float rel, float v, float target = 0.f) {
            feedback(g.yaw_motor, yaw_zero_deg + sign * rel);
            g.yaw_motor.data_.velocity = sign * v * rad;
            g.yaw_target_deg = sign * target;
            g.now_s = t;
            g.bubin_homing_step(dt);
        };
        tick(0, .530f, 0);
        tick(.09, .530f, 0);
        assert(g.homing);
        tick(.095, 1.01f, 0);
        assert(g.yaw_settled_s < 0);
        tick(.10, .53f, 0);
        tick(.18, .53f, 5.1f);
        assert(g.yaw_settled_s < 0);
        tick(.19, .53f, 0, .40f);
        assert(g.yaw_settled_s < 0);
        for (int i=0; i<20; ++i) tick(.20 + i * .005, .689f, .420f);
        assert(g.homing);
        tick(.305, .689f, .420f);
        assert(g.armed && !g.homing);
        g.homing = true;
        g.homing_step = G::HomingStep::YawZero;
        g.yaw_settled_s = -1;
        tick(3.01, 1.03f, 0);
        assert(!g.armed && g.rearm.blocked);
        assert(g.robot_set->last_lock_reason.find("1.030") != std::string::npos);
    }
    std::puts("Bubin pitch offline checks passed");
}
