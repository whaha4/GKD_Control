// Link without src/io/can.cc and src/io/scope_server.cc. No real CAN or network.
#include "io.hpp"
#include "referee_runtime.hpp"
#include "chassis/chassis.hpp"
#include "device/rc_controller.hpp"
#include "chassis/infantry_tunnel_follow.hpp"
#include "user_lib.hpp"
#include "gimbal/gimbal_temp.hpp"
#include "robot_type_config.hpp"
#include "../src/io/scope_server.cc"
#include <cassert>
#include <vector>

static std::vector<can_frame> frames;
namespace IO {
Can_interface::Can_interface(const std::string &s) : name(s) {}
Can_interface::~Can_interface() = default;
bool Can_interface::send(const can_frame &f) { frames.push_back(f); return true; }
bool Can_interface::task() { return false; }
}

static void chassis_test() {
    using namespace Config::InfantryTunnel;
    auto robot = std::make_shared<Robot::Robot_set>();
    auto &rs = *robot;
    Device::Rc_Controller receiver(Config::rc_controller_serial);
    receiver.init(robot);
    const auto &cfg = Config::chassis_config;
    auto &t = rs.infantry_tunnel_tune;
    Types::ReceivePacket_RC_CTRL rc{};
    rc.s1 = S1_MIDDLE;
    rc.s2 = S2_MIDDLE;
    const float dt = cfg.ControlTime * .001f;
    assert(t.chassis_max_wheel_mps == 2.5f);
    assert(t.chassis_accel_mps2 == 0.f);
    assert(t.follow_kp == 2.f && t.follow_ki == 0.f && t.follow_kd == 10.f);
    float heading = 0.f;
    Pid::PidRad pid(cfg.chassis_follow_gimbal_pid_config, heading);
    auto mix = [&](float deg) {
        receiver.unpack(rc);
        return Chassis::infantry_tunnel_mix(deg * M_PIf / 180.f, rs.vx_set, rs.vy_set,
                                            rs.wz_set / yaw_rate_per_mps);
    };
    rc.key = KEY_W | KEY_D | KEY_R;
    receiver.unpack(rc);
    assert(rs.vx_set == 1.2f && rs.vy_set == 1.2f && rs.spin_state);
    receiver.unpack(rc);
    assert(rs.spin_state);
    rc.key = KEY_S | KEY_A;
    receiver.unpack(rc);
    assert(rs.vx_set == -1.2f && rs.vy_set == -1.2f && rs.spin_state);
    rc.key = KEY_R;
    receiver.unpack(rc);
    assert(!rs.spin_state && rs.wz_set == 0.f);
    rc.key = 0;

    std::array<float, 4> target{};
    auto tick = [&](float deg) {
        Chassis::infantry_tunnel_wheel_targets(mix(deg), t.chassis_max_wheel_mps, t.chassis_accel_mps2, dt, target);
    };
    for (int raw : {-660, -330, -36, -35, -3, -1, 0, 1, 20, 35, 36, 330, 660}) {
        const float speed = std::abs(raw) <= 35 ? 0.f : CHASSIS_SPEED_SCALE * (raw / 660.f);
        const float fraction = std::copysign(std::max(0, std::abs(raw) - 35) / 625.f, float(raw));
        rc.ch3 = raw;
        assert(std::abs(mix(0)[1] - speed) < 1e-6f);
        rc.ch3 = 0;
        rc.ch2 = raw;
        assert(std::abs(mix(0)[1] + speed) < 1e-6f);
        rc.ch2 = 0;
        rc.ch0 = raw;
        assert(std::abs(mix(0)[1] + fraction * M_PIf / 7.2f) < 1e-6f);
        rc.ch0 = 0;
    }
    rc.ch3 = 660;
    tick(0);
    assert((target == std::array<float,4>{-2.5f,2.5f,2.5f,-2.5f}));
    rc.ch3 = -660;
    tick(0);
    assert((target == std::array<float,4>{2.5f,-2.5f,-2.5f,2.5f}));
    rc.ch3 = 660;
    tick(90);
    const std::array<float,4> left{2.5f,2.5f,-2.5f,-2.5f};
    for (int index = 0; index < 4; ++index) assert(std::abs(target[index] - left[index]) < 1e-5f);
    rc.ch2 = 660;
    tick(0);
    assert((target == std::array<float,4>{-2.5f,0,2.5f,0}));
    rc.ch3 = 0;
    tick(0);
    assert((target == std::array<float,4>{-2.5f,-2.5f,2.5f,2.5f}));
    rc.ch2 = 0;
    tick(0);
    assert((target == std::array<float,4>{}));
    float measured = .4f;
    Pid::PidPosition wheel(cfg.wheel_speed_pid_config, measured);
    Chassis::infantry_tunnel_wheel_control(wheel, 0.f, true);
    assert(wheel.out < -6000.f);
    Chassis::infantry_tunnel_wheel_control(wheel, 0.f, false);
    assert(wheel.out == 0.f && wheel.Iout == 0.f);
    auto follow = [&](float deg, bool world = true) {
        heading = deg * M_PIf / 180.f;
        return Chassis::infantry_tunnel_follow(pid, t, world, cfg.follow_dir);
    };
    assert(std::abs(follow(1) - 12.f * M_PIf / 180.f) < 1e-5f);
    assert(std::abs(follow(1) - 2.f * M_PIf / 180.f) < 1e-5f);
    assert(follow(179) == 6.f && follow(181) == -6.f);
    assert(follow(90, false) == 0.f);
    assert(std::abs(follow(360)) < 1e-5f);
    std::string reply;
    auto set = [&](const char *cmd) {
        IO::handle_command(cmd, rs, reply, std::chrono::steady_clock::now());
        return reply.starts_with("OK SET");
    };
    assert(set("SET chassis_max_wheel_mps 2.50") && !set("SET chassis_max_wheel_mps 2.51"));
    rs.wheel_bench.enabled = rs.wheel_bench.ready = true;
    const auto now = std::chrono::steady_clock::now();
    IO::handle_command("WHEEL 0 1 0.71 500", rs, reply, now);
    assert(reply.starts_with("ERR") && rs.wheel_bench.wheel < 0);
    IO::handle_command("WHEEL 0 1 0.70 500", rs, reply, now);
    assert(reply.starts_with("OK WHEEL") && rs.wheel_bench.wheel == 1);
    rs.wheel_bench = {};
    assert(set("SET chassis_max_wheel_mps 0.5") && !set("SET follow_deadband_deg 2"));
    assert(set("SET follow_kp 0.6"));
    follow(30);
    assert(std::abs(follow(30) - .6f * M_PIf / 6.f) < 1e-5f);
    rc.ch3 = 660;
    tick(0);
    assert(target[1] == .5f);
    assert(set("SET chassis_accel_mps2 2.5"));
    rc.ch3 = 0;
    tick(0);
    assert(std::abs(target[1] - .495f) < 1e-6f);
}

static void chassis_gain_test() {
    Robot::Robot_set rs{};
    const auto &t = rs.infantry_tunnel_tune;
    std::string reply;
    auto set = [&](const char *cmd) {
        IO::handle_command(cmd, rs, reply, std::chrono::steady_clock::now());
        return reply.starts_with("OK SET");
    };
    for (int i = 0; i < 4; ++i) {
        assert(t.wheel_kp[i] == Chassis::infantry_wheel_pid.kp);
        assert(t.wheel_ki[i] == Chassis::infantry_wheel_pid.ki);
    }
    assert(set("SET chassis_kp 100000") && t.chassis_kp == 100000.f);
    assert(set("SET chassis_ki 10000") && t.chassis_ki == 10000.f);
    const int ids[] = {4, 1, 2, 3};
    for (int i = 0; i < 4; ++i) {
        assert(t.wheel_kp[i] == 100000.f && t.wheel_ki[i] == 10000.f);
        const auto id = std::to_string(ids[i]);
        assert(set(("SET chassis_kp_id" + id + " " + std::to_string(20 + i)).c_str()));
        assert(set(("SET chassis_ki_id" + id + " " + std::to_string(-i)).c_str()));
    }
    IO::handle_command("GET", rs, reply, std::chrono::steady_clock::now());
    for (int i = 0; i < 4; ++i) {
        assert(t.wheel_kp[i] == 20 + i && t.wheel_ki[i] == -i);
        const auto id = std::to_string(ids[i]);
        assert(reply.find("chassis_kp_id" + id + "=" + std::to_string(20 + i)) != std::string::npos);
        assert(reply.find("chassis_ki_id" + id + "=" + std::to_string(-i)) != std::string::npos);
    }
    assert(t.chassis_kd == 0.f);
    assert(set("SET chassis_kd 1e20") && t.chassis_kd == 1e20f);
    assert(set("SET chassis_kd -12.5") && t.chassis_kd == -12.5f);
    assert(!set("SET chassis_kd -1e39") && !set("SET chassis_kd nan"));
    assert(set("SET chassis_ff_id4 -25000") && set("SET chassis_ff_id1 0"));
    assert(set("SET chassis_ff_id2 123.25") && set("SET chassis_ff_id3 50000"));
    assert(t.chassis_ff[0] == -25000.f && t.chassis_ff[1] == 0.f &&
           t.chassis_ff[2] == 123.25f && t.chassis_ff[3] == 50000.f);
    IO::handle_command("GET", rs, reply, std::chrono::steady_clock::now());
    assert(reply.find("chassis_ff_id2=123.25") != std::string::npos);
    assert(reply.find("chassis_kd=-12.5") != std::string::npos);
    float measured = 0.f;
    Pid::PidPosition wheel({1000.f, 0.f, 0.f, 1000.f, 500.f}, measured);
    auto drive = [&](float target, float friction, bool enabled = true) {
        Chassis::infantry_tunnel_wheel_control(wheel, target, enabled, friction);
        return wheel.out;
    };
    const float expected = 200.f + 640.f * std::tanh(2.f);
    assert(std::abs(drive(.2f, 640.f) - expected) < .001f);
    assert(std::abs(drive(-.2f, 640.f) + expected) < .001f);
    assert(drive(.2f, 0.f) == 200.f && drive(0.f, 730.f) == 0.f);
    assert(drive(1.5f, -750.f) == 750.f && drive(.2f, 50000.f) == 1000.f);
    assert(drive(.2f, 640.f, false) == 0.f && wheel.Iout == 0.f);
    wheel.kd = t.chassis_kd;
    assert(drive(.5f, 0.f) == 493.75f && wheel.Dout == -6.25f);
    assert(drive(.5f, 0.f) == 500.f && wheel.Dout == 0.f);
    assert(set("SET follow_kp 10000") && t.follow_kp == 10000.f);
    assert(set("SET follow_ki 10000") && t.follow_ki == 10000.f);
    assert(set("SET follow_kd 10000") && t.follow_kd == 10000.f);
    assert(set("SET chassis_kp -1") && set("SET chassis_ki -2"));
    for (int i = 0; i < 4; ++i) assert(t.wheel_kp[i] == -1 && t.wheel_ki[i] == -2);
    assert(!set("SET follow_ki -1"));
    assert(!set("SET chassis_ki 1e39") && !set("SET follow_kd inf"));
    assert(!set("SET chassis_max_out 16385") && !set("SET chassis_max_iout 16385"));
}

static void mode_a_gain_test() {
    using namespace Config::InfantryTunnel;
    using Gimbal::InfantryTunnelYaw::rad;
    Gimbal::GimbalT g{Config::gimbal_config};
    g.robot_set = std::make_shared<Robot::Robot_set>();
    auto &rs = *g.robot_set;
    g.yaw_rela = &rs.gimbalT_1_yaw_reletive;
    auto &c = rs.yaw_cascade;
    rs.cascade_test = true;
    const auto &t = rs.infantry_tunnel_tune;
    assert(t.yaw_mode_a_mit_kp == 4.5f && yaw_mode_a_mit_kp == 4.5f);
    assert(t.yaw_mode_a_mit_kd == 1.2f && yaw_mode_a_mit_kd == 1.2f);
    assert(t.yaw_angle_kp == yaw_angle_kp && t.yaw_rate_kp == yaw_rate_kp);
    assert(chassis_heading_kp == 4.5f);
    std::string reply;
    auto command = [&](const std::string &line) {
        IO::handle_command(line, rs, reply, std::chrono::steady_clock::now());
    };
    command("SET yaw_mode_a_mit_kp 6");
    assert(reply.starts_with("OK SET"));
    command("SET yaw_mode_a_mit_kd 1.5");
    assert(reply.starts_with("OK SET"));
    command("GET");
    assert(reply.find("yaw_mode_a_mit_kp=6,") != std::string::npos);
    assert(reply.find("yaw_mode_a_mit_kd=1.5,") != std::string::npos);
    g.mode = 'A';
    g.yaw_motor.data_.position = (yaw_zero_deg + 1.f) * rad;
    auto tick = [&] { g.infantry_tunnel_yaw_tick(.001f, rs.infantry_tunnel_rc); };
    tick();
    assert(c.mode_a_mit && !c.active && c.rate == 0 && c.torque == 0);
    assert(std::abs(c.error - (g.yaw_cmd_deg - 1.f)) < 1e-5f);
    assert(t.yaw_mode_a_mit_kp == 6.f && t.yaw_mode_a_mit_kd == 1.5f);
    assert(t.yaw_angle_kp == 6.5f && t.yaw_angle_ki == .2f && t.yaw_angle_kd == .2f);
    assert(t.yaw_rate_kp == 2.0f && t.yaw_rate_ki == .6f && t.yaw_rate_kd == .008f);
    assert(t.yaw_rel_limit_nm == 1.2f && t.yaw_tau_limit == 10.f);
    g.homing = true;
    g.homing_step = Gimbal::GimbalT::HomingStep::Raise;
    tick();
    assert(!c.mode_a_mit && c.output_limit == 1.2f);
    g.homing_step = Gimbal::GimbalT::HomingStep::YawZero;
    tick();
    assert(c.output_limit == 5.f);
    g.homing = false;
    g.mode = 'B';
    g.neck_state = Gimbal::GimbalT::NeckState::Hold;
    g.yaw_world_valid = true;
    tick();
    assert(c.active && !c.mode_a_mit && c.output_limit == 10.f);
}

static void schedule_test() {
    using namespace std::chrono;
    using namespace Config::InfantryTunnel;
    using Schedule = Gimbal::InfantryTunnelYaw::ControlSchedule;
    const Schedule::Time start{1s};
    Schedule schedule(start, yaw_period, state_period);
    int states = 0, ticks = 0;
    while (schedule.next < start + 1s) {
        if (schedule.advance(schedule.next)) {
            assert(schedule.state_dt == .005f && ticks % 5 == 0);
            ++states;
        }
        assert(schedule.gimbal_dt == .001f);
        ++ticks;
    }
    assert(ticks == 1000 && states == 200);
    assert(schedule.advance(start + 1012ms));
    assert(schedule.next == start + 1013ms && schedule.next_state == start + 1015ms);
    assert(schedule.gimbal_dt == .013f && schedule.state_dt == .017f);
    assert(!schedule.advance(start + 1013ms));
    Schedule bench(start, state_period, state_period);
    assert(bench.advance(start) && bench.next == start + 5ms);
}

static void command_damping(CAN &bus) {
    using namespace Hardware;
    using namespace std::chrono;
    // A nonzero configured Kp makes it possible to detect a stale position loop.
    DMMotor head(DMMotorConfig(DMMotorType::DM4310, "mock", 5, 0x15, 6.f, 1.5f));
    head.enable();
    assert(head.registered());
    can_frame fb{};
    fb.can_id = 0x15;
    fb.len = 8;
    fb.data[0] = 0x15;
    head.unpack(fb);
    const auto deadline = head.feedback().received + 16ms;
    auto expect = [&](steady_clock::time_point at, float pos, float vel, float kp, float kd, float ff) {
        const auto count = frames.size();
        head.send_frame(bus, at);
        assert(frames.size() > count);
        const auto &frame = frames.back();
        const auto expected = DMProtocol::encode_mit(pos, vel, kp, kd, ff, 5, head.ranges_);
        assert(frame.can_id == 5 && frame.len == 8 && !std::memcmp(frame.data, expected.data, 8));
    };

    head.set_pos_vel(.25f, -3.8f, .45f, .75f);
    expect(deadline - 1ms, .25f, -3.8f, 6.f, .75f, .45f);
    for (float kd : {0.f, 2.5f, 5.f}) {
        head.set_pos_vel(.25f, -1.f, .45f, kd);
        expect(deadline - 1ms, .25f, -1.f, 6.f, kd, .45f);
    }
    // Feedback remains online. The old 16 ms deadline no longer changes the MIT frame.
    head.unpack(fb);
    expect(deadline + 20ms, .25f, -1.f, 6.f, 5.f, .45f);
    assert(!head.faulted());
    head.set_pos_vel(-.1f, 1.2f, -.3f);
    expect(deadline + 21ms, -.1f, 1.2f, 6.f, 1.5f, -.3f);
}

// Exercise the actual B-mode path between the Scope command and outgoing frame.
// This binary only links the fake CAN methods above. No robot threads or ports.
static void startup_without_rc(bool park) {
    using namespace Config::InfantryTunnel;
    using GimbalType = Gimbal::GimbalT;
    GimbalType gimbal{Config::gimbal_config};
    gimbal.robot_set = std::make_shared<Robot::Robot_set>();
    auto &robot = *gimbal.robot_set;
    gimbal.yaw_rela = &robot.gimbalT_1_yaw_reletive;
    robot.infantry_tunnel_chassis_ok = true;
    const auto feedback = [](Hardware::DMMotor &motor, float degrees) {
        can_frame frame{};
        frame.can_id = motor.can_info.master_id_;
        frame.len = 8;
        frame.data[0] = 0x10 | motor.can_info.can_id_;
        motor.unpack(frame);
        motor.data_ = {degrees * Gimbal::InfantryTunnelYaw::rad, 0.f, 0.f};
    };
    const auto tick = [&] {
        Types::ReceivePacket_DmImu packet{};
        packet.frame_type = 0x02;
        gimbal.imu.unpack_dm(packet);
        packet.frame_type = 0x03;
        gimbal.imu.unpack_dm(packet);
        feedback(gimbal.neck_motor, -67.3f);
        feedback(gimbal.head_motor, head_zero_deg);
        feedback(gimbal.yaw_motor, yaw_zero_deg);
        gimbal.now_s += .005;
        gimbal.infantry_tunnel_tick(.005f, .001f);
    };
    for (int index = 0; index < 120 && !gimbal.armed; ++index) tick();
    assert(gimbal.armed && gimbal.homing && gimbal.gyro_bias_ready);
    assert(!robot.infantry_tunnel_drive && !robot.infantry_tunnel_shoot_allowed);
    gimbal.neck_state = GimbalType::NeckState::Hold;
    gimbal.mode = 'B';
    gimbal.contact_angle_deg = gimbal.neck_cmd_deg = -67.3f;
    for (int index = 0; index < 30; ++index) tick();
    assert(gimbal.armed && !gimbal.homing && !gimbal.rearm.blocked);
    assert(!robot.infantry_tunnel_drive && !robot.infantry_tunnel_shoot_allowed);
    if (park) {
        InfantryTunnelSafety::stop_requested.store(true);
        tick();
        InfantryTunnelSafety::stop_requested.store(false);
        assert(gimbal.armed && gimbal.homing && gimbal.park_deadline_s >= 0.);
        assert(!robot.infantry_tunnel_drive && !robot.infantry_tunnel_shoot_allowed);
        return;
    }
    auto &remote = robot.infantry_tunnel_rc;
    remote.s1 = S1_MIDDLE;
    remote.s2 = S2_DOWN;
    remote.ch0 = remote.ch1 = 660;
    remote.stamp(RefereeRuntime::now_ms(), true, true, rc_deadband, rc_timeout_ms);
    tick();
    assert(gimbal.mode == 'B' && gimbal.pitch_target.deg == 0.f);
    assert(!robot.infantry_tunnel_drive && !robot.infantry_tunnel_shoot_allowed);
    remote.ch0 = remote.ch1 = 0;
    remote.s2 = S2_MIDDLE;
    remote.stamp(RefereeRuntime::now_ms(), true, true, rc_deadband, rc_timeout_ms);
    tick();
    assert(!robot.infantry_tunnel_drive);
    gimbal.neutral_hold.first_ms -= neutral_hold_ms;
    remote.stamp(RefereeRuntime::now_ms(), true, true, rc_deadband, rc_timeout_ms);
    tick();
    assert(robot.infantry_tunnel_drive && !gimbal.homing);
    remote.valid = false;
    tick();
    assert(!gimbal.armed && gimbal.rearm.blocked && !robot.infantry_tunnel_drive);
    for (int index = 0; index < 120; ++index) tick();
    assert(!gimbal.armed && gimbal.rearm.blocked);
}

static void follow_position() {
    using namespace std::chrono;
    using namespace Config::InfantryTunnel;
    using namespace Hardware;
    using G = Gimbal::GimbalT;
    using Trial = Gimbal::InfantryTunnelYaw::Cascade;
    constexpr float rad = Gimbal::InfantryTunnelYaw::rad;
    CAN mock(Config::InfantryTunnel::chassis_can);
    IO::io<CAN>.insert(mock);
    CAN gimbal_bus(Config::InfantryTunnel::gimbal_can);
    IO::io<CAN>.insert(gimbal_bus);
    startup_without_rc(true);
    startup_without_rc(false);
    G g{Config::gimbal_config};
    g.robot_set = std::make_shared<Robot::Robot_set>();
    g.yaw_rela = &g.robot_set->gimbalT_1_yaw_reletive;
    auto &rs = *g.robot_set;
    auto &m = rs.yaw_cascade;
    rs.infantry_tunnel_chassis_ok = true;
    g.armed = g.sample.has_euler = g.sample.has_gyro = true;
    g.yaw_world_valid = true;
    g.mode = 'B';
    g.neck_state = G::NeckState::Hold;
    g.contact_angle_deg = g.neck_cmd_deg = -67.3f;
    g.yaw_world_deg = 179;
    assert(g.csv_log.open("build/cascade_checks/feedback_test.csv"));
    g.yaw_motor.enable();
    assert(g.yaw_motor.registered());
    auto tick = [&](int s2, float encoder, float expected_rate) {
        const auto feedback = [](DMMotor &motor, float deg) {
            can_frame f{};
            f.can_id = motor.can_info.master_id_;
            f.len = 8;
            f.data[0] = 0x10 | motor.can_info.can_id_;
            motor.unpack(f);
            motor.data_ = {deg * rad, 0, 0};
        };
        feedback(g.neck_motor, g.contact_angle_deg);
        feedback(g.head_motor, head_zero_deg); // 顶位水平，避免引入俯仰位置误差
        feedback(g.yaw_motor, encoder);
        auto &rc = rs.infantry_tunnel_rc;
        rc.s1 = S1_MIDDLE;
        rc.s2 = s2;
        g.infantry_tunnel_state = G::InfantryTunnelState::Drive;
        rc.valid = true;
        rc.rx_ms = duration_cast<milliseconds>(steady_clock::now().time_since_epoch()).count();
        g.now_s += .005;
        g.infantry_tunnel_apply_controls(0, 0, rc.s1, s2, .005f, rs.infantry_tunnel_tune);
        g.infantry_tunnel_yaw_tick(.001f,rc);
        g.infantry_tunnel_pitch_tick(.005f, rs.infantry_tunnel_tune);
        assert(g.armed && m.active);
        g.infantry_tunnel_publish_shared();
        g.infantry_tunnel_publish_telemetry();
        assert(rs.infantry_tunnel_rc_ok && rs.infantry_tunnel_rc_s1 == rc.s1 && rs.infantry_tunnel_rc_s2 == rc.s2);
        g.infantry_tunnel_write_csv();
        assert(!rs.infantry_tunnel_shoot.trigger);
        assert(rs.infantry_tunnel_drive && rs.infantry_tunnel_shoot_allowed);
        assert(rs.yaw_tff_nm == m.torque && rs.yaw_rate_ff_nm == 0);
        g.yaw_motor.send_frame(mock,steady_clock::now());
        assert(std::abs(m.rate-expected_rate)<.001f);
        const auto expected = DMProtocol::encode_mit(0,0,0,0,m.torque,7,g.yaw_motor.ranges_);
        assert(frames.back().can_id == 7 && !std::memcmp(frames.back().data,expected.data,8));
    };
    tick(S2_UP, yaw_zero_deg, 0);
    assert(!m.ready);
    tick(S2_MIDDLE, yaw_zero_deg, 0);
    assert(m.ready);
    std::string reply;
    IO::handle_command("YGO ABS -179 0",rs,reply,steady_clock::now());
    assert(reply == "OK YGO\n" && m.phase == Trial::turning);
    tick(S2_MIDDLE, yaw_zero_deg, 5.f);
    assert(m.angle_integral == 0);
    assert(m.torque>0);
    assert(rs.yaw_error_deg == 2 && rs.infantry_tunnel_yaw_world_target_deg == -179);
    // Chassis motion changes the encoder while the IMU still reports 0.5° error.
    g.yaw_world_deg = -179.5f;
    tick(S2_MIDDLE, yaw_zero_deg - .3f, .5f * yaw_angle_kp + .5f * yaw_angle_ki * .001f);
    tick(S2_UP, yaw_zero_deg - .3f, 0);
    assert(m.phase == Trial::cancelled && rs.yaw_error_deg == 0);
    // Five independent 1 ms updates, each with a new torque command.
    auto &rc = rs.infantry_tunnel_rc;
    rc.s2 = S2_UP; // 上位时摇杆仍可控制 Yaw，且不接受新的 TCP 测试目标。
    rc.ch0 = 660;
    const float start = m.goal;
    for (int i=1;i<=5;++i) {
        g.infantry_tunnel_yaw_tick(.001f, rc);
        assert(m.phase == Trial::manual && std::abs(m.error + .42f*i) < .001f);
        assert(std::abs(m.rate + 5.f*i) < .001f);
        const auto count = frames.size();
        g.yaw_motor.send_frame(mock,steady_clock::now());
        assert(frames.size() > count);
        const auto expected = DMProtocol::encode_mit(0,0,0,0,m.torque,7,g.yaw_motor.ranges_);
        assert(!std::memcmp(frames.back().data,expected.data,8));
    }
    rc.ch0=0;
    g.yaw_motor.data_.velocity = 551.f*rad;
    g.yaw_motor.data_.torque = 9.6f;
    g.yaw_motor.motor_measure_.tmos = 85;
    g.infantry_tunnel_yaw_tick(.001f,rc);
    g.infantry_tunnel_pitch_tick(.005f, rs.infantry_tunnel_tune);
    assert(g.armed && !rs.rearm_blocked && m.phase==Trial::holding);
    assert(std::abs(m.rate + 20.f) < .001f);
    assert(std::abs(Gimbal::InfantryTunnelYaw::wrap(m.goal-start)+2.1f)<.001f);
    g.infantry_tunnel_write_csv();
    g.mode='A';
    g.yaw_motor.data_.position=(yaw_zero_deg+12)*rad;
    g.yaw_motor.data_.velocity=0;
    g.infantry_tunnel_yaw_tick(.001f,rc);
    auto expect_yaw_frame = [&](float kd, float torque, float pos = 0.f, float kp = 0.f) {
        const auto count = frames.size();
        g.yaw_motor.send_frame(mock, steady_clock::now());
        const auto frame = DMProtocol::encode_mit(pos,0,kp,kd,torque,7,g.yaw_motor.ranges_);
        assert(frames.size() == count+1 && frames.back().can_id == 7);
        assert(!std::memcmp(frames.back().data,frame.data,8));
    };
    assert(!m.active && m.mode_a_mit && std::abs(m.error+.03f)<.001f);
    assert(!m.rate && !m.torque && !m.integral && !m.output_limit);
    expect_yaw_frame(1.2f, 0, (yaw_zero_deg + 11.97f)*rad, 4.5f);
    // ID7 applies both gains internally, including after an online change.
    IO::handle_command("SET yaw_mode_a_mit_kp 6", rs, reply, steady_clock::now());
    IO::handle_command("SET yaw_mode_a_mit_kd 0.8", rs, reply, steady_clock::now());
    g.yaw_motor.data_.velocity = 13.f*rad;
    g.infantry_tunnel_yaw_tick(.002f, rc);
    assert(!m.rate && !m.torque && rs.follow_rotor_rad_s == 13.f*rad);
    expect_yaw_frame(.8f, 0, (yaw_zero_deg + 11.91f)*rad, 6.f);
    // At zero relative angle the MIT position must still include the encoder offset.
    g.yaw_cmd_deg = -.02f;
    g.infantry_tunnel_yaw_tick(.001f, rc);
    assert(g.yaw_cmd_deg == 0);
    expect_yaw_frame(.8f, 0, yaw_zero_deg*rad, 6.f);
    g.mode = 'B';
    g.infantry_tunnel_yaw_tick(.001f, rc);
    assert(m.active && !m.mode_a_mit && m.rate_error == 0.f);
    expect_yaw_frame(0, m.torque);
    g.mode = 'A';
    g.yaw_motor.data_.velocity = -3.f*rad;
    g.infantry_tunnel_yaw_tick(.001f, rc);
    expect_yaw_frame(.8f, 0, (yaw_zero_deg + 11.97f)*rad, 6.f);
    g.homing = true;
    g.homing_step = G::HomingStep::Raise;
    g.yaw_motor.data_.velocity = 2.f*rad;
    g.infantry_tunnel_yaw_tick(.001f, rc);
    assert(!m.mode_a_mit && std::abs(m.rate - m.rate_error - 2.f) < .0001f);
    assert(std::abs(m.torque - (1.5f * m.rate_error * rad + m.rate_d_nm + m.integral)) < 1e-6f);
    expect_yaw_frame(0, m.torque);
    g.yaw_motor.data_.velocity = 0;
    g.homing_step=G::HomingStep::YawZero;
    g.yaw_target_deg=g.yaw_cmd_deg=12;
    g.mode='B'; // Neck is already in Hold, but Yaw still owns the homing command.
    for (int j=1;j<=5;++j) {
        g.infantry_tunnel_yaw_tick(.001f,rc);
        assert(std::abs(g.yaw_cmd_deg-(12-.12f*j))<.0001f);
        assert(!m.active && !m.rate_deriv_valid && !m.integral && !m.rate);
        assert(std::abs(g.yaw_loop.tff + .12f*j*rad*12.f)<.00001f);
        expect_yaw_frame(1.5f, g.yaw_loop.tff);
    }
    // A short final step must land on zero, even after a late or early tick.
    for (float dir : {-1.f, 1.f}) {
        g.yaw_target_deg = g.yaw_cmd_deg = dir * .300f;
        g.infantry_tunnel_yaw_tick(.0005f, rc);
        assert(std::abs(g.yaw_cmd_deg - dir * .240f) < .00001f);
        g.infantry_tunnel_yaw_tick(.0015f, rc);
        assert(std::abs(g.yaw_cmd_deg - dir * .060f) < .00001f);
        g.infantry_tunnel_yaw_tick(.001f, rc);
        assert(g.yaw_cmd_deg == 0 && g.yaw_target_deg == 0);
    }
    for (float dir : {-1.f, 1.f}) {
        g.yaw_motor.data_.position=(yaw_zero_deg+dir*25.f)*rad;
        g.yaw_motor.data_.velocity=-dir*60.f*rad;
        g.infantry_tunnel_yaw_tick(.001f,rc);
        assert(m.saturated && m.output_limit == 5.f && g.yaw_loop.tff == -dir*5.f);
        expect_yaw_frame(1.5f, -dir*5.f);
    }
    for (bool sweep : {false, true}) {
        rs.yaw_sweep.enabled = sweep;
        rs.wheel_bench.enabled = !sweep;
        g.yaw_target_deg = g.yaw_cmd_deg = .75f;
        g.infantry_tunnel_homing_step(.005f);
        g.infantry_tunnel_pitch_tick(.005f, rs.infantry_tunnel_tune);
        assert(g.armed && g.yaw_cmd_deg == .75f);
        g.infantry_tunnel_yaw_tick(.005f, rc, &rs.infantry_tunnel_tune);
        assert(std::abs(g.yaw_target_deg - .15f) < .00001f);
        assert(std::abs(g.yaw_cmd_deg - .15f) < .00001f);
        assert(g.yaw_loop.tff == -5.f && rs.infantry_tunnel_tune.yaw_rel_limit_nm == 1.2f);
        expect_yaw_frame(1.5f, -5.f);
        rs.yaw_sweep.enabled = rs.wheel_bench.enabled = false;
        g.yaw_target_deg = g.yaw_cmd_deg = 0.f;
    }
    // A full bench tick advances Yaw once, using the Pitch period.
    rs.wheel_bench.enabled = true;
    Types::ReceivePacket_DmImu imu{};
    imu.frame_type = 0x02;
    g.imu.unpack_dm(imu);
    imu.frame_type = 0x03;
    g.imu.unpack_dm(imu);
    rc.s2 = S2_MIDDLE;
    rc.rx_ms = duration_cast<milliseconds>(steady_clock::now().time_since_epoch()).count();
    g.yaw_target_deg = g.yaw_cmd_deg = .75f;
    g.infantry_tunnel_tick(.005f, .001f);
    assert(g.armed && std::abs(g.yaw_cmd_deg - .15f) < .00001f);
    assert(rs.infantry_tunnel_tune.yaw_rel_limit_nm == 1.2f);
    expect_yaw_frame(1.5f, -5.f);
    rs.wheel_bench.enabled = false;
    g.yaw_target_deg = g.yaw_cmd_deg = 0.f;
    g.yaw_motor.data_.position=yaw_zero_deg*rad;
    g.infantry_tunnel_homing_step(.005f);
    assert(g.homing && g.yaw_settled_s < 0);
    g.yaw_motor.data_.velocity=0;
    g.infantry_tunnel_homing_step(.005f);
    g.now_s+=.095;
    g.infantry_tunnel_homing_step(.005f);
    assert(g.homing);
    g.now_s+=.010;
    g.infantry_tunnel_homing_step(.005f);
    assert(!g.homing);
    g.infantry_tunnel_yaw_tick(.001f,rc);
    assert(m.active && !m.error && !m.integral && !m.torque);
    expect_yaw_frame(0.f, 0.f);

    // The fast loop, shared publication and lock must all use the selected slot.
    g.yaw_rela = &rs.gimbalT_2_yaw_reletive;
    rs.gimbalT_1_yaw_reletive = .25f;
    g.yaw_motor.data_.position = (yaw_zero_deg + 370.f) * rad;
    g.infantry_tunnel_yaw_tick(.001f, rc);
    assert(std::abs(rs.gimbalT_2_yaw_reletive - 370.f * rad) < 1e-5f);
    g.yaw_motor.data_.position = (yaw_zero_deg - 370.f) * rad;
    g.infantry_tunnel_publish_shared();
    assert(std::abs(rs.gimbalT_2_yaw_reletive + 370.f * rad) < 1e-5f);
    g.infantry_tunnel_lock("yaw slot reset");
    assert(rs.gimbalT_2_yaw_reletive == 0.f && rs.gimbalT_1_yaw_reletive == .25f);
}

int main() {
    using namespace Hardware;
    using Trial = Gimbal::InfantryTunnelYaw::Cascade;
    using Clock = Trial::Clock;
    CAN bus("mock");
    IO::io<CAN>.insert(bus);
    chassis_gain_test();
    mode_a_gain_test();
    chassis_test();
    schedule_test();
    command_damping(bus);
    DMMotor motor(DMMotorConfig(DMMotorType::DM4310, "mock", 7, 0x17, 0.f, 1.5f));
    motor.enable();
    can_frame fb{};
    fb.can_id = 0x17;
    fb.len = 8;
    fb.data[0] = 0x17;
    fb.data[1] = 0x75;
    fb.data[3] = 0x80;
    fb.data[4] = 8;
    motor.unpack(fb);
    const float p = .37f;
    motor.set_mit_torque(p);
    motor.send_frame(bus,Clock::now());
    auto check = [&](float kd, float ff) {
        const auto f = DMProtocol::encode_mit(0,0,0,kd,ff,7,motor.ranges_);
        assert(frames.back().can_id == 7 && !std::memcmp(frames.back().data,f.data,8));
    };
    check(0,p);
    motor.set_pos_vel(0,0,.5f);
    motor.send_frame(bus,Clock::now());
    check(1.5f,.5f);
    motor.set_mit_torque(p);
    motor.send_frame(bus,Clock::now());
    check(0,p);
    const auto sent = frames.size();
    motor.send_frame(bus,Clock::now());
    assert(frames.size()==sent && !motor.faulted());

    Robot::Robot_set rs;
    std::string reply;
    auto now = Clock::now();
    IO::handle_command("YGO REL 1 0",rs,reply,now);
    assert(reply.starts_with("ERR"));
    rs.wheel_bench.enabled = true;
    IO::handle_command("YGO REL 1 0",rs,reply,now);
    assert(reply.starts_with("ERR"));
    rs.wheel_bench.enabled = false;
    static_assert(Config::InfantryTunnel::yaw_rate_limit == 420.f);
    static_assert(Config::InfantryTunnel::yaw_period == std::chrono::milliseconds(1));
    static_assert(Config::InfantryTunnel::pitch_period == std::chrono::milliseconds(1));
    static_assert(Config::InfantryTunnel::state_period == std::chrono::milliseconds(5));
    static_assert(Config::InfantryTunnel::yaw_accel_deg_s2 == 5000);
    static_assert(Config::InfantryTunnel::yaw_bench_accel_deg_s2 == 350);
    assert(rs.infantry_tunnel_tune.yaw_accel_deg_s2 == Config::InfantryTunnel::yaw_accel_deg_s2);
    const auto &gains=rs.infantry_tunnel_tune;
    using namespace Config::InfantryTunnel;
    assert(gains.neck_max_torque_nm == 10.f);
    IO::handle_command("SET neck_max_torque_nm 10",rs,reply,now);
    assert(reply.starts_with("OK SET") && gains.neck_max_torque_nm == 10.f);
    for (const auto *cmd : {"SET neck_max_torque_nm 10.01", "SET neck_speed_deg_s 121", "SET neck_accel_deg_s2 1401",
                            "SET neck_down_speed_deg_s 30", "SET neck_down_accel_deg_s2 100",
                            "SET neck_vel_ff 0.5", "SET neck_hold_kp_nm_per_deg 1"}) {
        IO::handle_command(cmd,rs,reply,now);
        assert(reply.starts_with("ERR"));
    }
    assert(gains.neck_speed_deg_s == neck_speed_deg_s && gains.neck_accel_deg_s2 == neck_accel_deg_s2);
    IO::handle_command("SET head_max_torque_nm 5",rs,reply,now);
    assert(reply.starts_with("ERR"));
    assert(gains.head_pos_ki == head_pos_ki);
    assert(gains.head_motor_kd == head_motor_kd);
    for (auto kd : {0.f, 2.5f, 5.f}) {
        IO::handle_command("SET head_motor_kd " + std::to_string(kd),rs,reply,now);
        assert(reply.starts_with("OK SET") && gains.head_motor_kd == kd);
    }
    for (auto invalid : {"5.001", "-1", "nan", "inf"}) {
        IO::handle_command(std::string("SET head_motor_kd ") + invalid,rs,reply,now);
        assert(reply.starts_with("ERR") && gains.head_motor_kd == 5.f);
    }
    IO::handle_command("SET head_motor_kd " + std::to_string(head_motor_kd),rs,reply,now);
    assert(gains.head_motor_kd == head_motor_kd);
    IO::handle_command("SET head_pos_ki 0",rs,reply,now);
    assert(reply.starts_with("OK SET") && gains.head_pos_ki == 0.f);
    IO::handle_command("SET head_pos_ki 30",rs,reply,now);
    assert(reply.starts_with("OK SET") && gains.head_pos_ki == 30.f);
    IO::handle_command("SET head_pos_ki 30.1",rs,reply,now);
    assert(reply.starts_with("ERR") && gains.head_pos_ki == 30.f);
    assert(gains.yaw_angle_kp==yaw_angle_kp && gains.yaw_angle_ki==yaw_angle_ki && gains.yaw_angle_kd==yaw_angle_kd);
    assert(gains.yaw_rate_kp==yaw_rate_kp && gains.yaw_rate_ki==yaw_rate_ki && gains.yaw_rate_kd==yaw_rate_kd);
    assert(gains.follow_kp==2.f && gains.follow_ki==0.f && gains.follow_kd==10.f);
    assert(rs.infantry_tunnel_tune.yaw_rate_limit==420);
    IO::handle_command("SET yaw_rate_limit 90",rs,reply,now);
    assert(rs.infantry_tunnel_tune.yaw_rate_limit==90);
    IO::handle_command("SET yaw_rate_limit 360",rs,reply,now);
    assert(reply.starts_with("OK SET") && rs.infantry_tunnel_tune.yaw_rate_limit==360);
    IO::handle_command("SET yaw_rate_limit 2000",rs,reply,now);
    assert(reply.starts_with("OK SET") && gains.yaw_rate_limit==2000);
    IO::handle_command("SET yaw_rate_limit 2000.01",rs,reply,now);
    assert(reply.starts_with("ERR") && gains.yaw_rate_limit==2000);
    IO::handle_command("SET yaw_rate_limit 360",rs,reply,now);
    static_assert(yaw_tau_limit == 10 && yaw_max_torque_nm == 10);
    assert(gains.yaw_tau_limit == 10 && gains.yaw_max_torque_nm == 10 && gains.yaw_rel_limit_nm == 1.2f);
    for (const std::string key : {"yaw_tau_limit","yaw_max_torque_nm","yaw_rel_limit_nm"}) {
        IO::handle_command("SET "+key+" 10",rs,reply,now);
        assert(reply.starts_with("OK SET"));
        for (const char *bad : {"10.0000001","12","nan","inf","-1"}) {
            IO::handle_command("SET "+key+" "+bad,rs,reply,now);
            assert(reply.starts_with("ERR"));
        }
    }
    assert(gains.yaw_tau_limit==10 && gains.yaw_max_torque_nm==10 && gains.yaw_rel_limit_nm==10);
    IO::handle_command("SET yaw_tau_limit 0.1",rs,reply,now);
    assert(reply.starts_with("OK SET") && gains.yaw_tau_limit==.1f);
    IO::handle_command("SET yaw_tau_limit 10",rs,reply,now);
    IO::handle_command("SET yaw_rel_limit_nm 1.2",rs,reply,now);
    IO::handle_command("SET yaw_accel_deg_s2 5000",rs,reply,now);
    assert(reply.starts_with("OK SET") && gains.yaw_accel_deg_s2==5000);
    IO::handle_command("SET yaw_accel_deg_s2 5000.01",rs,reply,now);
    assert(reply.starts_with("ERR") && gains.yaw_accel_deg_s2==5000);
    IO::handle_command("SET yaw_accel_deg_s2 350",rs,reply,now);
    for (const std::string key : {"yaw_angle_kp", "yaw_angle_ki", "yaw_angle_kd",
                                  "yaw_rate_kp", "yaw_rate_ki", "yaw_rate_kd",
                                  "yaw_pos_kp", "yaw_ki", "yaw_rel_kp"}) {
        for (const std::string value : {"0", "-10000", "10000"}) {
            IO::handle_command("SET " + key + " " + value, rs, reply, now);
            assert(reply.starts_with("OK SET"));
            IO::handle_command("GET", rs, reply, now);
            assert(reply.find(key + "=" + value + ",") != std::string::npos);
        }
        for (const auto *bad : {"nan", "inf", "-inf", "1e39", "-1e39"}) {
            IO::handle_command("SET " + key + " " + bad, rs, reply, now);
            assert(reply.starts_with("ERR"));
        }
    }
    now = Clock::now();
    rs.yaw_cascade.active = rs.yaw_cascade.ready = true;
    IO::handle_command("YGO REL 1 0",rs,reply,now);
    assert(reply == "OK YGO\n" && rs.yaw_cascade.phase == Trial::turning);
    int locks = 0;
    std::string ch = IO::build_channels_line();
    std::string data = IO::build_data_line(rs,0,locks);
    assert(ch.find("yc_rate_error_deg_s") != std::string::npos);
    assert(ch.find("yaw_angle_ki") != std::string::npos);
    assert(ch.find("yaw_angle_kd") != std::string::npos);
    assert(ch.find("yaw_rate_kd") != std::string::npos);
    assert(std::count(ch.begin(),ch.end(),',') + 2 == std::count(data.begin(),data.end(),' '));
    IO::handle_command("YHOLD",rs,reply,now);
    assert(reply == "OK YHOLD\n" && rs.yaw_cascade.stop);
    rs.yaw_cascade.reset();
    rs.yaw_cascade.active = rs.yaw_cascade.ready = true;
    IO::handle_command("YOSC 30 4 0",rs,reply,now);
    assert(reply == "OK YOSC\n" && rs.yaw_cascade.phase == Trial::oscillating &&
           rs.yaw_cascade.osc_amp == 30 &&
           rs.yaw_cascade.osc_period == 4);
    ch = IO::build_channels_line();
    data = IO::build_data_line(rs,0,locks);
    assert(ch.find("yc_osc_period") != std::string::npos);
    for (auto key : {"yaw_mode_a_mit_kp","yaw_mode_a_mit_kd",
                     "s2_friction_mode","friction_on","yc_simple","yc_continuous","yc_osc_center_deg", "yc_osc_ff_deg_s", "yc_rel_limited", "yc_id7_diff_deg_s",
                     "yc_id7_diff_valid", "yc_id7_pred_deg_s", "yc_rel_budget_deg_s", "yc_torque_scale",
                     "yc_output_limit_nm", "yc_reverse_brake", "yc_follow_scale", "lock_yaw_trip_deg_s",
                     "lock_yaw_world_deg_s","lock_yaw_pred_deg_s","lock_yaw_diff_deg_s","lock_yaw_diff_valid"})
        assert(ch.find(key) != std::string::npos);
    assert(std::count(ch.begin(),ch.end(),',') + 2 == std::count(data.begin(),data.end(),' '));
    follow_position();
}
