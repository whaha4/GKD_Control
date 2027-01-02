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
using namespace Gimbal::InfantryTunnelPitch;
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
    float neck, head, torque = 2.5f, neck_speed = 0.f, head_speed = 0.f, yaw = 0.f;

    // Nominal mounting offset for the simulated joint only.
    explicit Rig(float start) : neck(start), head(Config::InfantryTunnel::head_zero_deg + (start + 67.3f)) {
        g.robot_set = std::make_shared<Robot::Robot_set>();
        g.yaw_rela = &g.robot_set->gimbalT_1_yaw_reletive;
        g.armed = true;
        g.sample.has_euler = g.sample.has_gyro = true;
        g.neck_cmd_deg = neck;
    }

    void step(int sw, float pitch, float stick = 0, float rate = 0, float gap = 0,
              int s1 = S1_MIDDLE, float interval = dt) {
        feedback(g.neck_motor, neck, torque);
        g.neck_motor.data_.velocity = neck_speed * rad;
        feedback(g.head_motor, head);
        g.head_motor.data_.velocity = head_speed * rad;
        feedback(g.yaw_motor, Config::InfantryTunnel::yaw_zero_deg + yaw);
        g.sample.pitch = (pitch + gap) * rad;
        g.pitch_rate_deg_s = rate;
        g.now_s += interval;
        g.infantry_tunnel_apply_controls(0, stick, s1, sw, interval, g.robot_set->infantry_tunnel_tune);
        g.infantry_tunnel_pitch_tick(interval, g.robot_set->infantry_tunnel_tune);
        assert(!g.neck_motor.registered() && !g.head_motor.registered());
    }

    void contact() {
        neck = -67.3f;
        torque = 3.5f;
        for (int i = 0; i < 60; ++i) step(S2_MIDDLE, 0);
        assert(g.armed && g.mode == 'B' && g.neck_state == Neck::Hold);
    }
};
}

static void test_parking() {
    using namespace Config::InfantryTunnel;
    Rig rig(-67.3f);
    rig.contact();
    assert(rig.g.last_position == G::HeadPosition::Up);
    rig.yaw = 25.f;
    rig.step(S2_MIDDLE, 5.f);
    auto &gimbal = rig.g;
    gimbal.infantry_tunnel_park();
    assert(gimbal.homing && std::abs(gimbal.yaw_cmd_deg - rig.yaw) < .01f);
    for (int tick = 0; tick < 50; ++tick) rig.step(S2_DOWN, 0);
    assert(gimbal.neck_state == Neck::Hold && gimbal.mode == 'B');
    rig.yaw = 0;
    gimbal.yaw_target_deg = gimbal.yaw_cmd_deg = 0;
    for (int tick = 0; tick < 40; ++tick) rig.step(S2_MIDDLE, 7.f);
    assert(gimbal.neck_state == Neck::Hold && gimbal.homing);
    for (int tick = 0; tick < 105; ++tick) rig.step(S2_MIDDLE, 0);
    assert(gimbal.armed && gimbal.neck_cmd_deg < rig.neck && gimbal.homing);
    rig.neck = neck_min_deg + bottom_margin_deg;
    rig.neck_speed = -12.f;
    for (int tick = 0; tick < 30; ++tick) rig.step(S2_MIDDLE, 0);
    assert(gimbal.armed);
    rig.neck_speed = 0;
    for (int tick = 0; tick < 30 && gimbal.armed; ++tick) rig.step(S2_MIDDLE, 0);
    assert(!gimbal.armed);

    Rig low(-115.f);
    low.yaw = 30.f;
    low.step(S2_DOWN, 0);
    low.g.infantry_tunnel_park();
    assert(!low.g.armed);

    Rig stalled(-115.f);
    stalled.step(S2_DOWN, 0);
    stalled.g.infantry_tunnel_park();
    stalled.step(S2_MIDDLE, 0);
    assert(stalled.g.armed && stalled.g.neck_key_dir < 0);
    stalled.g.now_s += 10;
    stalled.step(S2_MIDDLE, 0);
    assert(!stalled.g.armed);
}

static void test_b_pitch_integral() {
    using namespace Config::InfantryTunnel;
    for (float dir : {-1.f, 1.f}) {
        Rig r(-67.3f);
        r.contact();
        auto &g = r.g;
        auto &tune = g.robot_set->infantry_tunnel_tune;
        auto &i = g.pitch_target.integral_deg_s;
        // 大误差、高转速和速度指令限幅时仍逐拍积分。
        r.head_speed = 30.f * dir;
        tune.head_jog_speed_deg_s = 50.f;
        r.step(S2_MIDDLE, dir * 8.f);
        const float delta = dir * 8.f * tune.head_pos_ki * dt;
        assert(std::abs(i - delta) < .0001f && g.head_plan_deg_s == dir * 50.f);
        for (int k = 0; k < 100; ++k) r.step(S2_MIDDLE, dir * 8.f);
        assert(i == dir * head_pos_i_max_deg_s);
        tune.head_jog_speed_deg_s = head_jog_speed_deg_s;
        r.step(S2_MIDDLE, -dir * 8.f);
        assert(std::abs(i - (dir * head_pos_i_max_deg_s - delta)) < .0001f);
        assert(std::abs(g.head_plan_deg_s - (i - dir * 8.f * head_pos_kp)) < .001f);
        tune.head_pos_ki = 0.f;
        r.step(S2_MIDDLE, dir * 2.f);
        assert(i == 0.f && std::abs(g.head_plan_deg_s - dir * 2.f * head_pos_kp) < .001f);
        tune.head_pos_ki = head_pos_ki;
        r.step(S2_MIDDLE, dir * 8.f);
        assert(dir * i > 0.f);
        r.step(S2_DOWN, dir * 8.f);
        assert(g.mode == 'A' && i == 0.f);
    }
}

static void test_head_kd() {
    using namespace Config::InfantryTunnel;
    Rig r(-67.3f);
    r.contact();
    auto& g = r.g;
    auto& kd = g.robot_set->infantry_tunnel_tune.head_motor_kd;
    r.head += 2.f;
    for (float gain : {2.5f, 5.f, 0.f, .0001f, 1.05f}) {
        kd = gain;
        const float before = g.pitch_target.integral_deg_s;
        r.step(S2_MIDDLE, -2);
        assert(std::abs(g.pitch_target.integral_deg_s - (before - 2.f * head_pos_ki * dt)) < .0001f);
        assert(std::abs(g.head_command_kd - gain) < .00062f);
        assert(std::abs(g.head_tau_est_nm - (g.head_tff_log +
                        g.head_command_kd*g.head_mit_vel_rad_s)) < .001f);
        if (gain < .0002f) {
            r.step(S2_MIDDLE, -2, 660);
            assert(g.head_command_kd == 0 && !g.head_mit_vel_rad_s);
            assert(g.pitch_target.deg == imu_pitch_max_deg);
        } else {
            assert(std::abs(g.head_plan_deg_s + 2.f*head_pos_kp - g.pitch_target.integral_deg_s) < .01f);
        }
    }
    kd = head_motor_kd;
    r.step(S2_MIDDLE,0,660);
    assert(g.pitch_target.deg == imu_pitch_max_deg && !g.pitch_target.rate);
    assert(g.head_plan_deg_s == -imu_pitch_max_deg * head_pos_kp + g.pitch_target.integral_deg_s);
    assert(std::abs(g.head_tau_est_nm - (g.head_tff_log + g.head_command_kd*g.head_mit_vel_rad_s)) < .001f);
}

static void test_yaw_bias_during_fire() {
    // 同样的 B 模式输入下，触发、停射延时和普通状态使用相同的 Yaw 校偏。
    Rig normal(-100.f), firing(-100.f);
    for (G *g : {&normal.g, &firing.g}) {
        g->mode = 'B';
        g->neck_state = Neck::Hold;
        feedback(g->head_motor, normal.head);
        feedback(g->neck_motor, normal.neck);
        feedback(g->yaw_motor, 0.f);
        g->sample.gyro[1] = .001f;
        g->sample.gyro[2] = .002f;
        for (int i = 0; i < 10; ++i) g->infantry_tunnel_collect_bias();
        g->infantry_tunnel_finish_bias();
        g->sample.gyro[0] = .003f;
        g->sample.gyro[1] = .005f;
        g->sample.gyro[2] = .008f;
    }
    auto &g = firing.g;
    const float initial_y = g.pitch_bias_y, initial_z = g.pitch_bias_z;
    assert(initial_y == g.gyro_bias[1] && initial_z == g.gyro_bias[2]);
    for (int i = 0; i < 403; ++i) { // 5 拍触发，随后覆盖停射后的 1.99 s。
        g.robot_set->infantry_tunnel_shoot.trigger = i < 5;
        normal.g.infantry_tunnel_update_pitch_rate(dt);
        g.infantry_tunnel_update_pitch_rate(dt);
        assert(g.fire_filter_active && !normal.g.fire_filter_active);
        for (int axis = 0; axis < 3; ++axis)
            assert(g.gyro_bias[axis] == normal.g.gyro_bias[axis]);
        assert(g.pitch_bias_y == initial_y && g.pitch_bias_z == initial_z);
    }
    assert(g.gyro_bias[2] > initial_z);
    const float before_motion = g.gyro_bias[2];
    g.yaw_motor.data_.velocity = .1f;
    g.infantry_tunnel_update_pitch_rate(dt);
    assert(g.gyro_bias[2] == before_motion);
    g.yaw_motor.data_.velocity = 0.f;
    for (int i = 0; i < 2; ++i) g.infantry_tunnel_update_pitch_rate(dt);
    assert(!g.fire_filter_active && g.pitch_bias_y > initial_y && g.pitch_bias_z > initial_z);
}

int main(int argc, char** argv) {
    using namespace Config::InfantryTunnel;
    if (argc == 2 && std::string_view(argv[1]) == "--positions") {
        Rig rig(-67.3f);
        rig.contact();
        for (int tick = 0; tick < 90; ++tick) rig.step(S2_DOWN, 0);
        assert(rig.g.last_position == G::HeadPosition::Up);
        rig.neck = neck_min_deg + bottom_margin_deg;
        rig.neck_speed = -10.f;
        for (int tick = 0; tick < 30; ++tick) rig.step(S2_DOWN, 0);
        assert(rig.g.last_position == G::HeadPosition::Up);
        rig.neck_speed = 0;
        for (int tick = 0; tick < 60; ++tick) rig.step(S2_DOWN, 0);
        assert(rig.g.last_position == G::HeadPosition::Down);
        return 0;
    }
    test_yaw_bias_during_fire();
    if (argc == 2 && std::string_view(argv[1]) == "--yaw-bias") return 0;
    test_b_pitch_integral();
    test_head_kd();
    if (argc == 2 && std::string_view(argv[1]) == "--pitch-pi") return 0;
    test_parking();
    for (float direction : {-1.f, 1.f}) {
        Rig rig(-67.3f);
        rig.contact();
        rig.step(S2_MIDDLE, 0.f, direction * 330.f);
        assert(std::abs(rig.g.pitch_target.deg - direction * 8.59437f) < .001f);
        for (int tick = 0; tick < 100; ++tick) rig.step(S2_MIDDLE, direction * 8.f, direction * 330.f);
        assert(std::abs(rig.g.pitch_target.deg - direction * 8.59437f) < .001f);
        rig.step(S2_MIDDLE, direction * 8.f);
        assert(rig.g.pitch_target.deg == 0.f && direction * rig.g.head_plan_deg_s > 0.f);
        rig.step(S2_UP, 0.f, direction * 660.f);
        const float limit = direction > 0.f ? 15.f : -11.45916f;
        assert(std::abs(rig.g.pitch_target.deg - limit) < .001f);
        rig.step(S2_UP, limit, -direction * 330.f);
        assert(std::abs(rig.g.pitch_target.deg + direction * 8.59437f) < .001f);
        rig.step(S2_UP, limit, direction * 3.f);
        assert(rig.g.pitch_target.deg == 0.f);
    }
    if (argc == 2 && std::string_view(argv[1]) == "--head-kd") return 0;
    {
        static_assert(head_motor_kd == 1.05f && head_pos_kp == 12.f && head_jog_speed_deg_s == 230.f);
        static_assert(neck_speed_deg_s == 120.f && neck_accel_deg_s2 == 1400.f);
        static_assert(neck_approach_deg_s == 14.f && neck_slow_zone_deg == neck_max_deg - 5.5f);
        static_assert(contact_confirm_s == .20f && pitch_settle_s == .015f && release_time_s == .30f);
        const Robot::Robot_set::InfantryTunnel_tune defaults{};
        static_assert(neck_max_torque_nm == 10.f);
        assert(defaults.neck_max_torque_nm == neck_max_torque_nm);
        assert(defaults.head_motor_kd == head_motor_kd && defaults.head_pos_kp == head_pos_kp);
        assert(defaults.head_pos_ki == head_pos_ki && head_pos_ki > 0.f);
        assert(defaults.neck_speed_deg_s == neck_speed_deg_s && defaults.neck_accel_deg_s2 == neck_accel_deg_s2);
        for (float sign : {-1.f,1.f}) {
            Rig r(-100);
            r.step(S2_UP,0);
            r.g.head_motor.data_.velocity = sign * 361.f * rad;
            r.g.head_motor.data_.torque = sign * 10.f;
            r.g.infantry_tunnel_pitch_tick(dt, r.g.robot_set->infantry_tunnel_tune);
            assert(r.g.armed && !r.g.rearm.blocked);
        }
    }
    {
        Rig r(-100.f);
        feedback(r.g.neck_motor,r.neck);
        r.g.infantry_tunnel_pitch_tick(dt, r.g.robot_set->infantry_tunnel_tune);
        assert(!r.g.armed && r.g.rearm.blocked);
        assert(r.g.robot_set->last_lock_reason.find("4310") != std::string::npos);
    }
    {
        // First sample fills the window. A step replaces one sample per tick, including wraparound.
        Rig r(-100.f);
        auto &g = r.g;
        feedback(g.head_motor, r.head);
        g.fire_quiet_s = .5f;
        g.sample.gyro[1] = 9.f * rad;
        g.infantry_tunnel_update_pitch_rate(dt);
        assert(std::abs(g.pitch_rate_deg_s - 9.f) < 1e-5f);
        g.sample.gyro[1] = 0.f;
        for (int i = 1; i <= 9; ++i) {
            g.infantry_tunnel_update_pitch_rate(dt);
            assert(std::abs(g.pitch_rate_deg_s - (9 - i)) < 1e-5f);
        }
        g.sample.gyro[1] = -9.f * rad;
        g.infantry_tunnel_update_pitch_rate(dt);
        assert(std::abs(g.pitch_rate_deg_s + 1.f) < 1e-5f);
        g.infantry_tunnel_lock("filter reset");
        g.fire_quiet_s = .5f;
        g.infantry_tunnel_update_pitch_rate(dt);
        assert(std::abs(g.pitch_rate_deg_s + 9.f) < 1e-5f);
    }
    // No feedback, invalid IMU and stale RC must independently revoke drive authorization.
    {
        Rig r(-100.f);
        r.g.infantry_tunnel_pitch_tick(dt, r.g.robot_set->infantry_tunnel_tune);
        assert(!r.g.armed && r.g.rearm.blocked);
        assert(r.g.robot_set->last_lock_reason.find("4340") != std::string::npos);
    }
    for (int fault : {0,1,2}) {
        Rig r(-100.f);
        auto& g = r.g;
        g.infantry_tunnel_state = G::InfantryTunnelState::Drive;
        Types::ReceivePacket_DmImu pkt{};
        if (fault != 0) {
            pkt.frame_type = 0x02;
            g.imu.unpack_dm(pkt);
            pkt.frame_type = 0x03;
            if (fault == 1) pkt.euler_deg[1] = std::numeric_limits<float>::quiet_NaN();
            g.imu.unpack_dm(pkt);
        }
        g.robot_set->infantry_tunnel_rc.stamp(1,true,true,rc_deadband,rc_timeout_ms);
        g.infantry_tunnel_tick(dt,dt);
        assert(!g.armed && g.rearm.blocked);
        assert(g.robot_set->last_lock_reason.find(fault == 2 ? "RC" : "IMU") != std::string::npos);
    }
    {
        Rig r(-100.f);
        r.step(S2_MIDDLE,0.f);
        r.g.sample.pitch = .8f; // 相邻两帧直接上报的 Pitch 跳变超过 0.7 rad。
        r.g.infantry_tunnel_update_pitch_rate(dt);
        r.g.infantry_tunnel_pitch_tick(dt, r.g.robot_set->infantry_tunnel_tune);
        assert(!r.g.armed && r.g.rearm.blocked);
        assert(r.g.robot_set->last_lock_reason.find("IMU") != std::string::npos);
    }
    {
        Gimbal::InfantryTunnelCsv logger;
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
            Rig r(dir > 0 ? neck_min_deg : -67.4f);
            float peak = 0.f;
            for (int j=0; j<800; ++j) {
                r.neck = r.g.neck_cmd_deg;
                r.neck_speed = r.g.neck_plan_deg_s;
                r.step(dir > 0 ? S2_MIDDLE : S2_DOWN,0,0,0,0,S1_MIDDLE,interval);
                assert(r.g.armed && !r.g.neck_mit_vel_rad_s);
                assert(std::abs(r.g.neck_tff_log) <= neck_max_torque_nm);
                peak = std::max(peak,dir*r.g.neck_plan_deg_s);
                if (r.g.neck_state == Neck::Approach) {
                    assert(r.g.neck_plan_deg_s > 0.f && r.g.neck_plan_deg_s <= neck_approach_deg_s);
                    assert(std::abs(r.g.neck_cmd_deg - r.neck - interval*r.g.neck_plan_deg_s) < .0001f);
                    break;
                }
            }
            assert(std::abs(peak - neck_speed_deg_s) < .01f);
            if (dir>0) assert(r.g.neck_state == Neck::Approach);
            else assert(std::abs(r.g.neck_cmd_deg-neck_min_deg-bottom_margin_deg)<.01f);
        }
    }
    static_assert(imu_pitch_min_deg == -15.f && imu_pitch_max_deg == 15.f);
    static_assert(head_min_deg == 126.58f && head_max_deg == 156.58f);
    for (float dir : {-1.f, 1.f}) {
        Rig r(-67.3f);
        r.contact();
        auto& g = r.g;
        auto& target = g.pitch_target;
        g.robot_set->cascade_test = true;
        assert(target.manual && target.deg == 0.f);
        // Encoder displacement alone does not change the world-angle error.
        r.head += dir*2.f;
        r.step(S2_MIDDLE,0);
        assert(std::abs(g.head_plan_deg_s)<.01f);
        r.step(S2_MIDDLE,dir*2.f);
        assert(std::abs(g.head_plan_deg_s-dir*2.f*(head_pos_kp + head_pos_ki*dt))<.01f);
        for (int j=0;j<200;++j) r.step(S2_MIDDLE,0,dir*660.f);
        assert(g.armed && target.deg == dir*15.f && !target.rate);
        r.step(S2_MIDDLE,dir*15.f);
        assert(target.deg == dir*15.f && !target.rate && target.integral_deg_s == -dir*head_pos_i_max_deg_s);
        assert(std::abs(g.head_plan_deg_s - target.integral_deg_s)<.01f);
        r.step(S2_MIDDLE,dir*13.f);
        assert(std::abs(g.head_plan_deg_s + dir*2.f*head_pos_kp - target.integral_deg_s) < .01f);
        assert(dir*target.integral_deg_s < 0.f);
        r.step(S2_MIDDLE,dir*13.f,-dir*660);
        assert(std::abs(target.deg-dir*(13.f-230.f*dt))<.001f);
        assert(std::abs(target.integral_deg_s + dir*(head_pos_i_max_deg_s - 230.f*dt*head_pos_ki*dt))<.001f);
        const float held = target.deg;
        g.pitch_target_delta_pending = dir*3.f;
        r.step(S2_MIDDLE,1.f);
        r.step(S2_MIDDLE,2.f);
        assert(std::abs(target.deg-held-dir*3.f)<.001f && !g.pitch_target_delta_pending);
        g.infantry_tunnel_publish_telemetry();
        assert(g.robot_set->pitch_target_deg==target.deg);
        g.pitch_target_delta_pending = dir*30.f;
        r.step(S2_MIDDLE,0);
        assert(target.deg == dir*15.f);
        r.head = head_zero_deg-dir*15.2f;
        r.step(S2_MIDDLE,dir*13.f,dir*660);
        assert(!target.rate && !g.head_plan_deg_s && !target.integral_deg_s);
        assert(std::abs(g.head_tff_log - head_gravity(r.neck*rad)) < .001f);
        r.step(S2_MIDDLE,dir*13.f,-dir*660);
        assert(dir*g.head_plan_deg_s>0.f && dir*target.rate<0.f);
        r.step(S2_DOWN,dir*8.f);
        assert(!target.manual && g.mode=='A' && dir*g.head_plan_deg_s > 49.f);
        r.head = head_zero_deg+dir*3.f;
        r.step(S2_MIDDLE,dir*6.f);
        assert(target.manual && std::abs(target.deg-dir*6.f)<.001f && !g.head_plan_deg_s);
        r.step(S2_MIDDLE,dir*6.f,-dir*660.f);
        assert(std::abs(target.deg-dir*(6.f-230.f*dt))<.001f);
        r.step(S2_MIDDLE,0);
        assert(std::abs(target.deg-dir*(6.f-230.f*dt))<.001f);
    }
    {
        Rig r(-134);
        r.neck = -135;
        r.step(S2_DOWN, 0);
        assert(r.g.armed && r.g.neck_vel_deg_s == 0);
        r.neck = -137.2f;
        r.step(S2_DOWN, 0);
        assert(r.g.armed && r.g.neck_tff_log >= 0.f);
    }
    float cmd = -137;
    assert(travel(cmd, -1, neck_min_deg, neck_max_deg) == cmd);
    for (int i = 0; i < 50; ++i)
        cmd = travel(cmd, 0.1f, neck_min_deg, neck_max_deg);
    assert(travel(cmd, -10, neck_min_deg, neck_max_deg) == neck_min_deg);

    {
        Rig r(-137);
        r.step(S2_MIDDLE, -10);
        assert(r.g.neck_cmd_deg == -137);
        r.step(S2_MIDDLE, 0);
        assert(r.g.neck_cmd_deg > -137 && r.g.neck_cmd_deg < -136.9f);
        for (int i=0; i<30; ++i) r.step(S2_MIDDLE,0);
        assert(std::abs(r.g.neck_plan_deg_s - 12.f) < .1f);
        r.neck = -134.05f;
        r.step(S2_MIDDLE, 0, 0, 0, 0, S1_UP);
        r.step(S2_DOWN, 0);
        assert(r.g.neck_cmd_deg >= -134.05f);
    }
    {
        Rig r(-67.3f);
        r.contact();
        auto& g = r.g;
        assert(std::abs(g.head_tff_log - head_gravity(r.neck*rad)) < .001f);
        assert(std::abs(g.head_tau_est_nm - (g.head_tff_log + head_motor_kd*g.head_mit_vel_rad_s)) < .001f);
        for (int i = 0; i < 130; ++i) r.step(S2_DOWN, 8);
        assert(g.neck_state == Neck::Hold && g.mode == 'A' && g.preload_nm > 0);
        // 3 帧覆盖 10 ms。速度、角度、过期反馈各自打断计时。
        for (int fault : {0, 1, 2}) {
            for (int i = 0; i < 3; ++i) r.step(S2_DOWN, 0);
            assert(g.neck_state == Neck::Hold);
            g.sample.age_s = fault == 2 ? .016f : 0.f;
            r.step(S2_DOWN, fault == 1 ? 4.f : 0.f, 0, fault == 0 ? 12.f : 0.f);
            g.sample.age_s = 0.f;
            assert(g.neck_state == Neck::Hold && g.level_dwell.start < 0.);
        }
        for (int i = 0; i < 3; ++i) r.step(S2_DOWN, 0);
        assert(g.neck_state == Neck::Hold);
        r.step(S2_DOWN, 0);
        assert(g.neck_state == Neck::Release);
        r.step(S2_MIDDLE, 0);
        assert(g.mode == 'B' && g.neck_state == Neck::Hold);
        for (int i = 0; i < 3; ++i) r.step(S2_DOWN, 0);
        assert(g.neck_state == Neck::Hold);
        r.step(S2_DOWN, 0);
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
        // A raw reading of +2 degrees is inside the level tolerance.
        for (int i = 0; i < 50; ++i) r.step(S2_DOWN, -2, 0, 0, 4);
        assert(r.g.neck_state == Neck::Release);
        for (int i = 0; i < 110; ++i) r.step(S2_DOWN, 0, 0, 12);
        assert(r.g.neck_state == Neck::Hold);
    }
    for (float stuck : {-95.f, -70.f}) {
        Rig r(stuck);
        r.g.homing = true;
        r.g.homing_step = G::HomingStep::Raise;
        for (int i = 0; i < 850 && r.g.armed; ++i) r.step(S2_MIDDLE, 0);
        assert(r.g.armed && r.g.mode == 'A' && r.g.neck_state != Neck::Hold);
        assert(r.g.neck_cmd_deg <= neck_approach_target_deg && std::abs(r.g.neck_tff_log) <= neck_max_torque_nm);
        assert(r.g.neck_cmd_deg <= stuck + rise_lead_deg + .001f);
        if (stuck == -95.f) assert(r.g.neck_tff_log == neck_max_torque_nm);
        std::printf("Fixed feedback %.1f deg at %.2f s, command %.3f Nm\n",stuck,r.g.now_s,r.g.neck_tff_log);
    }
    {
        Rig r(-105);
        auto& g = r.g;
        auto& tune = g.robot_set->infantry_tunnel_tune;
        tune.neck_speed_deg_s = 25.f;
        tune.neck_accel_deg_s2 = 200.f;
        for (int sw : {S2_DOWN, S2_MIDDLE}) {
            for (int i=0; i<60; ++i) {
                r.neck = g.neck_cmd_deg;
                r.step(sw, 0);
                assert(!g.neck_mit_vel_rad_s);
                if (i) assert(std::abs(g.neck_plan_accel) <= 200.01f);
            }
            assert(std::abs(g.neck_plan_deg_s - (sw == S2_DOWN ? -25.f : 25.f)) < .01f);
        }
    }
    {
        Rig r(-95);
        auto& g = r.g;
        auto& rs = *g.robot_set;
        rs.infantry_tunnel_tune.neck_head_ff = .75f;
        r.neck -= .4f;
        r.step(S2_MIDDLE, 0, 0, 0, 0, S1_UP);
        assert(std::abs(g.head_mit_vel_rad_s) < .001f); // position change alone is not a velocity
        r.neck_speed = -80.f;
        r.step(S2_MIDDLE, 0, 0, 0, 0, S1_UP);
        assert(std::abs(g.head_plan_deg_s + 60.f) < .01f);
        assert(std::abs(g.head_mit_vel_rad_s/rad + 60.f) < .01f);
        g.neck_motor.data_.velocity = -.8f;
        g.head_motor.data_.velocity = -.4f;
        g.infantry_tunnel_publish_telemetry();
        assert(std::abs(rs.neck_velocity_deg_s + .8f / rad) < .001f);
        assert(std::abs(rs.head_velocity_deg_s + .4f / rad) < .001f);
        assert(rs.head_plan_deg_s == g.head_plan_deg_s && rs.neck_plan_deg_s == g.neck_plan_deg_s);
        assert(rs.head_tff_nm == g.head_tff_log && rs.neck_tff_nm == g.neck_tff_log);
        g.infantry_tunnel_pitch_tick(dt, g.robot_set->infantry_tunnel_tune);
        float p = rs.infantry_tunnel_tune.neck_pos_kp * (g.neck_cmd_deg - r.neck) * rad;
        assert(std::abs(g.neck_tff_log - (g.neck_model_nm + p + g.neck_integral)) < .001f);
        g.infantry_tunnel_lock("test");
        g.infantry_tunnel_publish_telemetry();
        assert(!rs.neck_plan_deg_s && !rs.head_plan_deg_s && !rs.neck_tff_nm && !rs.head_tff_nm);
    }
    {
        // 合力矩约束同时包含驱动器 Kd。边界处禁止继续向外增加指令。
        for (float sign : {-1.f, 1.f}) {
            float i = 0.f;
            auto capped = mit_command(0.f, 0.f, 1.5f, sign*15.f, 12.f, i, 0.f);
            assert(capped.tff == sign*10.f && capped.estimated == sign*10.f);
            auto out = mit_command(sign*1.4f, -sign*1.8f, 1.5f, sign*4.2f, 5.f, i, sign*.1f);
            assert(i == 0.f && std::abs(out.tff) < .21f);
            assert(std::abs(out.estimated - sign*5.f) < 1.e-5f);
            auto edge = mit_command(sign, 0, 1.5f, sign, 5.f, i, 0, sign < 0, sign > 0);
            assert(edge.velocity == 0.f && edge.tff == 0.f);
            auto off = mit_command(sign, sign*2.f, 1.5f, sign, 0.f, i, 0);
            assert(off.velocity == 0.f && off.tff == 0.f);
        }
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
        assert(!g.neck_mit_vel_rad_s && g.neck_plan_deg_s < 0.f && g.head_mit_vel_rad_s < 0.f);
        g.neck_motor.data_.velocity = -80*rad;
        g.now_s += dt;
        g.infantry_tunnel_apply_controls(0, 0, S1_MIDDLE, S2_MIDDLE, dt, g.robot_set->infantry_tunnel_tune);
        g.infantry_tunnel_pitch_tick(dt, g.robot_set->infantry_tunnel_tune);
        assert(g.neck_reversing && !g.neck_mit_vel_rad_s && !g.neck_plan_deg_s);
        assert(std::abs(g.neck_cmd_deg - r.neck) < .01f);
        r.neck_speed=0;
        r.step(S2_MIDDLE,0);
        assert(!g.neck_reversing && g.neck_plan_deg_s > 0.f);
        r.step(S2_MIDDLE,0,0,0,5);
        assert(g.level_paused && !g.neck_mit_vel_rad_s && g.head_mit_vel_rad_s > 0.f);
    }
    {
        Rig r(neck_slow_zone_deg - 1.f);
        auto& g = r.g;
        g.neck_cmd_deg = neck_slow_zone_deg;
        r.step(S2_MIDDLE,0,0,0,0,S1_UP);
        g.neck_cmd_deg = neck_slow_zone_deg;
        g.neck_motor.data_.velocity = 19.f*rad;
        g.now_s += dt;
        g.infantry_tunnel_apply_controls(0, 0, S1_MIDDLE, S2_MIDDLE, dt, g.robot_set->infantry_tunnel_tune);
        g.infantry_tunnel_pitch_tick(dt, g.robot_set->infantry_tunnel_tune);
        assert(g.neck_state == Neck::Free && !g.neck_mit_vel_rad_s);
        r.step(S2_MIDDLE,0);
        assert(g.neck_state == Neck::Approach && !g.neck_mit_vel_rad_s);
        assert(g.neck_cmd_deg > neck_slow_zone_deg &&
               g.neck_cmd_deg <= neck_slow_zone_deg + neck_approach_deg_s * dt);
        r.neck_speed = 11.f;
        r.torque = 2.36f;
        r.step(S2_MIDDLE,0);
        assert(g.neck_baseline_valid && g.neck_baseline_torque == r.torque);
        assert(g.neck_cmd_deg > neck_slow_zone_deg && g.neck_plan_deg_s <= neck_approach_deg_s);
        r.step(S2_MIDDLE,0,0,0,0,S1_UP);
        assert(g.neck_state == Neck::Free && !g.neck_baseline_valid && !g.neck_mit_vel_rad_s);
    }
    {
        // 接近段从暂停恢复，末端降速。头部继续跟随实测颈速。
        Rig r(neck_slow_zone_deg);
        auto& g = r.g;
        r.step(S2_MIDDLE,0);
        assert(g.neck_state == Neck::Approach);
        const float pos = g.neck_cmd_deg;
        r.step(S2_MIDDLE,5.f); // 回平速度饱和，不产生积分残留。
        assert(g.level_paused && !g.neck_plan_deg_s && g.neck_cmd_deg == pos);
        g.robot_set->infantry_tunnel_tune.neck_speed_deg_s = 0.f;
        r.step(S2_MIDDLE,0);
        assert(!g.neck_plan_deg_s && g.neck_cmd_deg == pos);
        g.robot_set->infantry_tunnel_tune.neck_speed_deg_s = neck_speed_deg_s;
        for (int i=0; i<220 && g.neck_cmd_deg < neck_approach_target_deg; ++i) {
            r.neck = g.neck_cmd_deg;
            r.neck_speed = g.neck_plan_deg_s;
            r.step(S2_MIDDLE,0);
            assert(g.neck_state == Neck::Approach && g.neck_plan_deg_s > 0.f &&
                   g.neck_plan_deg_s <= neck_approach_deg_s);
            assert(std::abs(g.head_mit_vel_rad_s - r.neck_speed*rad) < .001f && !g.neck_mit_vel_rad_s);
            if (r.neck > neck_max_deg + 1.f)
                assert(std::abs(g.neck_plan_deg_s - approach_final_deg_s) < .1f);
        }
        assert(r.neck > neck_max_deg && g.neck_cmd_deg == neck_approach_target_deg);
        r.step(S2_MIDDLE,0);
        assert(!g.neck_plan_deg_s && g.neck_cmd_deg == neck_approach_target_deg);
        r.step(S2_DOWN,0);
        assert(g.neck_state == Neck::Free && g.contact_since_s < 0.);
    }
    {
        // 顶位上电，无窗前采样。模拟刚性止挡，反馈跟随上一拍力矩。
        Rig r(-67.3f);
        r.torque = neck_gravity(r.neck * rad);
        for (int i=0; i<400 && r.g.neck_state != Neck::Hold; ++i) {
            r.step(S2_MIDDLE,0);
            assert(r.g.neck_cmd_deg <= neck_approach_target_deg);
            r.torque = r.g.neck_tff_log;
        }
        assert(r.g.armed && r.g.neck_state == Neck::Hold && r.g.mode == 'B');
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
            for(int i=0;i<std::lround(contact_confirm_s/dt);++i) {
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
        r.g.robot_set->infantry_tunnel_tune.neck_max_torque_nm = 2.7f;
        for(int i=0; i<std::lround(contact_confirm_s/dt)-2; ++i) r.step(S2_MIDDLE,0);
        assert(r.g.contact_since_s >= 0. && r.g.neck_tff_log <= 2.7f);
        r.g.now_s += .030;
        r.g.infantry_tunnel_pitch_tick(.030f, r.g.robot_set->infantry_tunnel_tune);
        assert(r.g.neck_state == Neck::Approach && r.g.contact_since_s < 0.);
        assert(!r.g.neck_plan_deg_s && !r.g.neck_mit_vel_rad_s && r.g.neck_tff_log <= 2.7f);
    }
    {
        Rig r(-70.f);
        for (int j=0; j<850 && r.g.armed; ++j) {
            r.torque = j%40 ? 3.6f : 2.4f;
            r.step(S2_MIDDLE,0);
        }
        assert(r.g.armed && r.g.neck_state == Neck::Approach && r.g.neck_cmd_deg <= neck_approach_target_deg);
    }
    {
        Rig r(-67.3f);
        r.contact();
        auto& g = r.g;
        assert(!g.neck_mit_vel_rad_s);
        const float base = g.gravity_hold_nm;
        r.neck -= 5.f;
        r.step(S2_MIDDLE,0);
        assert(g.armed && g.neck_state == Neck::Hold);
        assert(std::abs(g.neck_tff_log-base-preload_torque_nm)<.001f);
        r.neck += 5.f;
        for (int j=0;j<160 && g.neck_state!=Neck::Free;++j) r.step(S2_DOWN,0);
        assert(g.neck_state == Neck::Free);
        assert(std::abs(g.neck_tff_log-base)<.001f && std::abs(g.neck_integral)<.001f);
        r.step(S2_DOWN,0);
        assert(!g.neck_mit_vel_rad_s && g.neck_plan_deg_s < 0.f);
        g.infantry_tunnel_lock("test ff");
        g.infantry_tunnel_publish_telemetry();
        assert(!g.neck_mit_vel_rad_s && !g.head_mit_vel_rad_s);
        assert(!g.robot_set->neck_tau_est_nm && !g.robot_set->head_tau_est_nm);
    }
    {
        // 冻结一个周期后，反向请求仍须等待惯性滑行结束。
        Rig r(-95);
        auto& g = r.g;
        r.step(S2_DOWN,0);
        r.step(S2_MIDDLE,0,0,0,0,S1_UP);
        g.neck_integral = -.3f;
        g.neck_motor.data_.velocity = -60.f * rad;
        g.now_s += dt;
        g.infantry_tunnel_apply_controls(0, 0, S1_MIDDLE, S2_MIDDLE, dt, g.robot_set->infantry_tunnel_tune);
        g.infantry_tunnel_pitch_tick(dt, g.robot_set->infantry_tunnel_tune);
        assert(g.neck_reversing && !g.neck_mit_vel_rad_s);
        assert(g.head_mit_vel_rad_s < 0.f); // measured coast, not requested direction
        assert(std::abs(g.neck_integral) < 1e-5f);
        r.step(S2_MIDDLE,0);
        assert(!g.neck_mit_vel_rad_s && g.neck_plan_deg_s > 0.f);
    }
    {
        Rig r(-67.3f);
        r.contact();
        auto& g = r.g;
        for (int i=0; i<400; ++i) r.step(S2_MIDDLE,2.f);
        assert(g.pitch_target.integral_deg_s == head_pos_i_max_deg_s);
        g.robot_set->infantry_tunnel_tune.head_pos_ki = 0.f;
        r.step(S2_MIDDLE,0);
        assert(!g.pitch_target.integral_deg_s);
        r.step(S2_MIDDLE,0,660.f);
        r.step(S2_UP,0,660.f);
        assert(g.pitch_target.deg == imu_pitch_max_deg && !g.pitch_target.rate);
        r.step(S2_UP,0,660.f,0,0,S1_UP);
        assert(g.pitch_target.deg == imu_pitch_max_deg && g.head_plan_deg_s == -head_filtered_speed_deg_s);
        g.infantry_tunnel_lock("reset");
        assert(!g.pitch_target.manual && !g.pitch_target.integral_deg_s && !g.pitch_target.deg);
    }
    {
        // 启动时卡在回平阈值外，回平速度饱和时不积累，未饱和时可以补静差。
        Rig home(-78.89f);
        home.g.homing = true;
        home.g.homing_step = G::HomingStep::Raise;
        for(int j=0; j<60; ++j) home.step(S2_MIDDLE,-5.f);
        assert(home.g.level_paused && home.g.head_plan_deg_s < -49.f);
        assert(!home.g.pitch_target.integral_deg_s);
        home.step(S2_MIDDLE, -1.f);
        home.step(S2_MIDDLE, -1.f);
        assert(home.g.pitch_target.integral_deg_s < 0.f);
    }
    for (float dir : {-1.f,1.f}) for (bool firing : {true,false}) {
        // Check both the switch and the post-fire filtering interval.
        Rig r(-67.3f);
        r.contact();
        r.g.fire_quiet_s=firing ? 0.f : .5f;
        float peak=0.f;
        for (int i=0;i<25;++i) {
            r.step(S2_MIDDLE,0.f,dir*660.f,0,0,firing ? S1_UP : S1_MIDDLE);
            const float rate=-dir*r.g.head_plan_deg_s;
            assert(r.g.armed && rate>=0.f && rate<=60.001f);
            assert(std::abs(r.g.head_plan_deg_s)<=60.001f);
            peak=std::max(peak,rate);
        }
        assert(peak>59.f);
    }
    {
        Rig r(-95);
        auto& g = r.g;
        g.robot_set->infantry_tunnel_tune.neck_speed_deg_s = 0.f;
        for (int j=0;j<80;++j) r.step(S2_DOWN,0);
        assert(!g.neck_mit_vel_rad_s && !g.neck_plan_deg_s && g.neck_cmd_deg == -95.f);
        r.neck = -135.f;
        r.step(S2_DOWN,0);
        assert(g.neck_mit_vel_rad_s >= 0.f && g.neck_tff_log >= 0.f);
    }
    {
        // 启动时依赖 IMU 回平。头轴偏置本身不触发暂停。
        Rig r(-96.53f);
        auto& g = r.g;
        g.homing = true;
        g.homing_step = G::HomingStep::Raise;
        r.head = 147.90f;
        r.step(S2_MIDDLE,0.f);
        assert(g.armed && !g.level_paused);
        assert(g.head_mit_vel_rad_s <= 0.f && g.head_tff_log <= 0.f);
        r.step(S2_MIDDLE,-34.39f);
        assert(g.head_mit_vel_rad_s < 0.f && -g.head_mit_vel_rad_s*dt/rad < .26f);
        assert(g.head_tff_log <= 0.f);
        r.head -= 15.f;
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
    // Yaw homing follows neck contact. Exercise the actual gate without enabling any motor.
    for (float sign : {-1.f, 1.f}) {
        Rig r(-67.3f);
        auto& g = r.g;
        g.homing = true;
        g.homing_step = G::HomingStep::YawZero;
        auto tick = [&](double t, float rel, float v, float target = 0.f) {
            feedback(g.yaw_motor, yaw_zero_deg + sign * rel);
            g.yaw_motor.data_.velocity = sign * v * rad;
            g.yaw_target_deg = sign * target;
            g.now_s = t;
            g.infantry_tunnel_homing_step(dt);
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
        tick(60.0, 1.03f, 0);
        assert(g.armed && g.homing && !g.rearm.blocked && g.yaw_settled_s < 0);
        tick(60.01, .53f, 0, .2f);
        assert(g.yaw_settled_s < 0);
        tick(60.02, .53f, 0, .19f);
        tick(60.11, .53f, 0);
        assert(g.homing);
        tick(60.125, .53f, 0);
        assert(g.armed && !g.homing && !g.rearm.blocked);
    }
    std::puts("InfantryTunnel pitch offline checks passed");
}
