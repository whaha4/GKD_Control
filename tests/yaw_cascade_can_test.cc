// Link without src/io/can.cc and src/io/scope_server.cc. No real CAN or network.
#include "io.hpp"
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

// Exercise the actual B-mode path between the Scope command and outgoing frame.
// This binary only links the fake CAN methods above. No robot threads or ports.
static void follow_position() {
    using namespace std::chrono;
    using namespace Config::Bubin;
    using namespace Hardware;
    using G = Gimbal::GimbalT;
    using Trial = Gimbal::BubinYaw::Cascade;
    constexpr float rad = Gimbal::BubinYaw::rad;
    CAN mock("can0");
    IO::io<CAN>.insert(mock);
    G g{Config::gimbal_config};
    g.robot_set = std::make_shared<Robot::Robot_set>();
    auto &rs = *g.robot_set;
    auto &m = rs.yaw_cascade;
    rs.bubin_chassis_ok = true;
    g.armed = g.sample.has_quat = g.sample.has_gyro = true;
    g.pitch_filt_valid = g.yaw_world_valid = true;
    g.mode = 'B';
    g.neck_state = G::NeckState::Hold;
    g.contact_angle_deg = g.prev_neck_actual_deg = g.neck_cmd_deg = -67.3f;
    g.head_cmd_deg = g.contact_angle_deg + encoder_rel_zero_deg;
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
        feedback(g.head_motor, g.contact_angle_deg + encoder_rel_zero_deg);
        feedback(g.yaw_motor, encoder);
        auto &rc = rs.bubin_rc;
        rc.s1 = S1_MIDDLE;
        rc.s2 = s2;
        g.bubin_state = s2 == S2_MIDDLE ? G::BubinState::Drive : G::BubinState::Hold;
        rc.valid = true;
        rc.rx_ms = duration_cast<milliseconds>(steady_clock::now().time_since_epoch()).count();
        g.now_s += .005;
        g.bubin_apply_controls(0,0,0,0,rc.s1,s2,.005f);
        g.bubin_demo_tick(.005f);
        assert(g.armed && m.active);
        g.bubin_publish_shared();
        g.bubin_publish_telemetry();
        g.bubin_write_csv();
        assert(!rs.bubin_fire);
        assert(rs.bubin_drive == (s2 == S2_MIDDLE));
        assert(rs.yaw_tff_nm == m.torque && rs.yaw_rate_ff_nm == 0);
        g.yaw_motor.send_frame(mock,steady_clock::now());
        assert(std::abs(m.rate-expected_rate)<.001f);
        const auto expected = DMProtocol::encode_mit(0,0,0,0,m.torque,7,g.yaw_motor.ranges_);
        assert(frames.back().can_id == 7 && !std::memcmp(frames.back().data,expected.data,8));
    };
    tick(S2_UP, yaw_zero_deg, 0);
    m.stationary -= 310ms;
    tick(S2_UP, yaw_zero_deg, 0);
    assert(m.ready);
    std::string reply;
    IO::handle_command("YGO ABS -179 0",rs,reply,steady_clock::now());
    assert(reply == "OK YGO\n");
    m.requested -= 110ms;
    tick(S2_UP, yaw_zero_deg, 0);
    tick(S2_MIDDLE, yaw_zero_deg, 1.75f);
    assert(m.torque>0);
    assert(rs.yaw_error_deg == 2 && rs.bubin_yaw_world_target_deg == -179);
    // Chassis motion changes the encoder while the IMU still reports 0.5° error.
    g.yaw_world_deg = -179.5f;
    tick(S2_MIDDLE, yaw_zero_deg - .3f, 2.5f);
    tick(S2_UP, yaw_zero_deg - .3f, 0);
    assert(m.phase == Trial::cancelled && rs.yaw_error_deg == 0);
    // Exercise the real GimbalT guard without a CAN device. Match the
    // measured release and then inject a hard trip within the same window.
    g.bubin_state = G::BubinState::Drive;
    g.yaw_rate_sensor.filtered = -340.803f * rad;
    g.yaw_motor.data_ = {(yaw_zero_deg-80.317f)*rad,-109.555f*rad,0};
    g.bubin_apply_controls(660,0,0,0,S1_MIDDLE,S2_MIDDLE,.005f);
    assert(m.phase == Trial::manual);
    g.bubin_apply_controls(0,0,0,0,S1_MIDDLE,S2_MIDDLE,.005f);
    g.bubin_demo_tick(.005f);
    assert(g.armed && m.release.active());
    m.release.started -= 182ms;
    g.yaw_motor.data_ = {(yaw_zero_deg-66.574f)*rad,222.047f*rad,0};
    g.bubin_demo_tick(.005f);
    assert(g.armed && m.release.closing);
    g.yaw_motor.data_.velocity = 301.f*rad;
    g.bubin_demo_tick(.005f);
    assert(!g.armed && !rs.bubin_drive && !m.release.active() && rs.rearm_blocked);
    assert(rs.lock_yaw_velocity_deg_s > 300 && rs.last_lock_reason.find("ID7") != std::string::npos);
}

int main() {
    using namespace Hardware;
    using Trial = Gimbal::BubinYaw::Cascade;
    using Clock = Trial::Clock;
    CAN bus("mock");
    IO::io<CAN>.insert(bus);
    DMMotor motor(DMMotorConfig(DMMotorType::DM4310, "mock", 7, 0x17, 0.f, 1.5f));
    motor.enable();
    assert(!motor.set_mit_torque(0,Clock::now()));
    can_frame fb{};
    fb.can_id = 0x17;
    fb.len = 8;
    fb.data[0] = 0x17;
    fb.data[1] = 0x75;
    fb.data[3] = 0x80;
    fb.data[4] = 8;
    motor.unpack(fb);
    const auto sample = motor.feedback();
    const float p = .37f;
    assert(!motor.set_mit_torque(p,sample.received - std::chrono::seconds(1)));
    assert(motor.set_mit_torque(p,sample.received));
    motor.send_frame(bus,Clock::now());
    auto check = [&](float kd, float ff) {
        const auto f = DMProtocol::encode_mit(0,0,0,kd,ff,7,motor.ranges_);
        assert(frames.back().can_id == 7 && !std::memcmp(frames.back().data,f.data,8));
    };
    check(0,p);
    motor.set_pos_vel(0,0,.5f);
    motor.send_frame(bus,Clock::now());
    check(1.5f,.5f);
    assert(!motor.set_mit_torque(NAN,sample.received));
    assert(motor.set_mit_torque(p,sample.received));
    std::this_thread::sleep_for(std::chrono::milliseconds(35));
    motor.send_frame(bus,Clock::now());
    assert(motor.faulted() && frames.back().data[7] == 0xfd);
    motor.unpack(fb);
    assert(!motor.set_mit_torque(p,motor.feedback().received));

    Robot::Robot_set rs;
    std::string reply;
    auto now = Clock::now();
    IO::handle_command("YGO REL 1 0",rs,reply,now);
    assert(reply.starts_with("ERR"));
    rs.wheel_bench.enabled = true;
    IO::handle_command("YGO REL 1 0",rs,reply,now);
    assert(reply.starts_with("ERR"));
    rs.wheel_bench.enabled = false;
    static_assert(Config::Bubin::yaw_rate_limit == 360.f);
    assert(rs.bubin_tune.yaw_rate_limit==360);
    IO::handle_command("SET yaw_rate_limit 90",rs,reply,now);
    assert(rs.bubin_tune.yaw_rate_limit==90);
    IO::handle_command("SET yaw_rate_limit 360",rs,reply,now);
    assert(reply.starts_with("OK SET") && rs.bubin_tune.yaw_rate_limit==360);
    IO::handle_command("SET yaw_rate_limit 360.01",rs,reply,now);
    assert(reply.starts_with("ERR") && rs.bubin_tune.yaw_rate_limit==360);
    IO::handle_command("SET yaw_tau_limit 15",rs,reply,now);
    assert(reply.starts_with("ERR"));
    now = Clock::now();
    IO::handle_command("SET yaw_rate_kp 12",rs,reply,now);
    assert(reply.starts_with("ERR") && rs.bubin_tune.yaw_rate_kp == 1.5f);
    rs.yaw_cascade.active = rs.yaw_cascade.ready = true;
    rs.yaw_cascade.last = now;
    IO::handle_command("YGO REL 1 0",rs,reply,now);
    assert(reply == "OK YGO\n" && rs.yaw_cascade.phase == Trial::waiting);
    int locks = 0;
    std::string ch = IO::build_channels_line();
    std::string data = IO::build_data_line(rs,0,locks);
    assert(ch.find("yc_rate_error_deg_s") != std::string::npos);
    assert(std::count(ch.begin(),ch.end(),',') + 2 == std::count(data.begin(),data.end(),' '));
    IO::handle_command("YHOLD",rs,reply,now);
    assert(reply == "OK YHOLD\n" && rs.yaw_cascade.stop);
    follow_position();
}
