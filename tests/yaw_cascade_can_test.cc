// Link without src/io/can.cc. No real CAN or network.
#include "io.hpp"
#include "gimbal/gimbal_temp.hpp"
#include "robot_type_config.hpp"
#include <cassert>
#include <cstring>
#include <vector>

static std::vector<can_frame> frames;
namespace IO {
Can_interface::Can_interface(const std::string &s) : name(s) {}
Can_interface::~Can_interface() = default;
bool Can_interface::send(const can_frame &f) { frames.push_back(f); return true; }
bool Can_interface::task() { return false; }
}

static void schedule_test() {
    using namespace std::chrono;
    using namespace Config::Bubin;
    using Schedule = Gimbal::BubinYaw::ControlSchedule;
    const Schedule::Time start{1s};
    Schedule schedule(start, yaw_period, pitch_period);
    int pitch = 0, yaw = 0;
    while (schedule.next < start + 1s) {
        if (schedule.advance(schedule.next)) {
            assert(schedule.pitch_dt == .005f && yaw % 5 == 0);
            ++pitch;
        }
        assert(schedule.yaw_dt == .001f);
        ++yaw;
    }
    assert(yaw == 1000 && pitch == 200);
    assert(schedule.advance(start + 1012ms));
    assert(schedule.next == start + 1013ms && schedule.next_pitch == start + 1015ms);
    assert(schedule.yaw_dt == .013f && schedule.pitch_dt == .017f);
    assert(!schedule.advance(start + 1013ms));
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
static void follow_position() {
    using namespace std::chrono;
    using namespace Config::Bubin;
    using namespace Hardware;
    using G = Gimbal::GimbalT;
    constexpr float rad = Gimbal::BubinYaw::rad;
    CAN mock("can0");
    IO::io<CAN>.insert(mock);
    G g{Config::gimbal_config};
    g.robot_set = std::make_shared<Robot::Robot_set>();
    auto &rs = *g.robot_set;
    auto &m = g.yaw_cascade;
    rs.bubin_chassis_ok = true;
    g.armed = g.sample.has_quat = g.sample.has_gyro = true;
    g.pitch_filt_valid = g.yaw_world_valid = true;
    g.mode = 'B';
    g.neck_state = G::NeckState::Hold;
    g.contact_angle_deg = g.neck_cmd_deg = -67.3f;
    g.yaw_world_deg = 179;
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
        auto &rc = rs.bubin_rc;
        rc.s1 = S1_MIDDLE;
        rc.s2 = s2;
        g.bubin_state = s2 == S2_MIDDLE ? G::BubinState::Drive : G::BubinState::Hold;
        rc.valid = true;
        rc.rx_ms = duration_cast<milliseconds>(steady_clock::now().time_since_epoch()).count();
        g.now_s += .005;
        g.bubin_apply_controls(0,rc.s1,s2);
        g.bubin_yaw_tick(.001f,rc);
        g.bubin_pitch_tick(.005f, pitch_params);
        assert(g.armed && m.active);
        g.bubin_publish_shared();
        assert(!rs.bubin_fire);
        assert(rs.bubin_drive == (s2 == S2_MIDDLE));
        g.yaw_motor.send_frame(mock,steady_clock::now());
        assert(std::abs(m.rate-expected_rate)<.001f);
        const auto expected = DMProtocol::encode_mit(0,0,0,0,m.torque,7,g.yaw_motor.ranges_);
        assert(frames.back().can_id == 7 && !std::memcmp(frames.back().data,expected.data,8));
    };
    tick(S2_UP, yaw_zero_deg, 0);
    tick(S2_MIDDLE, yaw_zero_deg, 0);
    g.yaw_world_deg = 177.f;
    tick(S2_MIDDLE, yaw_zero_deg, 5.f);
    assert(m.angle_integral == 0);
    assert(m.torque>0);
    assert(m.error == 2 && m.goal == 179);
    // Chassis motion changes the encoder while the IMU still reports 0.5° error.
    g.yaw_world_deg = 178.5f;
    tick(S2_MIDDLE, yaw_zero_deg - .3f, .5f * yaw_angle_kp + .5f * yaw_angle_ki * .001f);
    tick(S2_UP, yaw_zero_deg - .3f, 0);
    assert(m.was_up && m.error == 0);
    // Five independent 1 ms updates, each with a new torque command.
    auto &rc = rs.bubin_rc;
    rc.s2 = S2_MIDDLE;
    rc.ch0 = 660;
    const float start = m.goal;
    for (int i=1;i<=5;++i) {
        g.bubin_yaw_tick(.001f, rc);
        assert(std::abs(m.error + .42f*i) < .001f);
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
    g.bubin_yaw_tick(.001f,rc);
    g.bubin_pitch_tick(.005f, pitch_params);
    assert(g.armed && !g.rearm.blocked && m.active);
    assert(std::abs(m.rate + 20.f) < .001f);
    assert(std::abs(Gimbal::BubinYaw::wrap(m.goal-start)+2.1f)<.001f);
    g.mode='A';
    g.yaw_motor.data_.position=(yaw_zero_deg+12)*rad;
    g.yaw_motor.data_.velocity=0;
    g.bubin_yaw_tick(.001f,rc);
    assert(!m.active && std::abs(m.error+.03f)<.001f && m.output_limit==1.2f);
    assert(std::abs(m.rate - (yaw_angle_kp + yaw_angle_ki*.001f)*m.error)<.0001f);
    g.yaw_motor.send_frame(mock,steady_clock::now());
    auto expected=DMProtocol::encode_mit(0,0,0,0,m.torque,7,g.yaw_motor.ranges_);
    assert(!std::memcmp(frames.back().data,expected.data,8));
    g.homing=true;
    g.homing_step=G::HomingStep::YawZero;
    g.yaw_target_deg=g.yaw_cmd_deg=12;
    g.mode='B'; // Neck is already in Hold, but Yaw still owns the homing command.
    auto expect_yaw_frame = [&](float kd, float torque) {
        const auto count = frames.size();
        g.yaw_motor.send_frame(mock, steady_clock::now());
        const auto frame = DMProtocol::encode_mit(0,0,0,kd,torque,7,g.yaw_motor.ranges_);
        assert(frames.size() == count+1 && frames.back().can_id == 7);
        assert(!std::memcmp(frames.back().data,frame.data,8));
    };
    for (int j=1;j<=5;++j) {
        g.bubin_yaw_tick(.001f,rc);
        assert(std::abs(g.yaw_cmd_deg-(12-.12f*j))<.0001f);
        assert(!m.active && !m.rate_deriv_valid && !m.integral && !m.rate);
        assert(std::abs(m.torque + .12f*j*rad*12.f)<.00001f);
        expect_yaw_frame(1.5f, m.torque);
    }
    // A short final step must land on zero, even after a late or early tick.
    for (float dir : {-1.f, 1.f}) {
        g.yaw_target_deg = g.yaw_cmd_deg = dir * .300f;
        g.bubin_yaw_tick(.0005f, rc);
        assert(std::abs(g.yaw_cmd_deg - dir * .240f) < .00001f);
        g.bubin_yaw_tick(.0015f, rc);
        assert(std::abs(g.yaw_cmd_deg - dir * .060f) < .00001f);
        g.bubin_yaw_tick(.001f, rc);
        assert(g.yaw_cmd_deg == 0 && g.yaw_target_deg == 0);
    }
    for (float dir : {-1.f, 1.f}) {
        g.yaw_motor.data_.position=(yaw_zero_deg+dir*25.f)*rad;
        g.yaw_motor.data_.velocity=-dir*60.f*rad;
        g.bubin_yaw_tick(.001f,rc);
        assert(m.saturated && m.output_limit == 5.f && m.torque == -dir*5.f);
        expect_yaw_frame(1.5f, -dir*5.f);
    }
    g.yaw_motor.data_.position=yaw_zero_deg*rad;
    g.bubin_homing_step();
    assert(g.homing && g.yaw_settled_s < 0);
    g.yaw_motor.data_.velocity=0;
    g.bubin_homing_step();
    g.now_s+=.095;
    g.bubin_homing_step();
    assert(g.homing);
    g.now_s+=.010;
    g.bubin_homing_step();
    assert(!g.homing);
    g.bubin_yaw_tick(.001f,rc);
    assert(m.active && !m.error && !m.integral && !m.torque);
    expect_yaw_frame(0.f, 0.f);
}

int main() {
    using namespace Hardware;
    using Clock = std::chrono::steady_clock;
    CAN bus("mock");
    IO::io<CAN>.insert(bus);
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

    static_assert(Config::Bubin::yaw_rate_limit == 420.f);
    static_assert(Config::Bubin::yaw_period == std::chrono::milliseconds(1));
    static_assert(Config::Bubin::pitch_period == std::chrono::milliseconds(5));
    static_assert(Config::Bubin::yaw_accel_deg_s2 == 5000);
    follow_position();
}
