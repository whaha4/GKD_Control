// In-memory RC and motor feedback. Link without can.cc. No robot threads.
#include <cassert>
#include <cstdio>
#include "io.hpp"
#include "device/rc_controller.hpp"
#include "gimbal/gimbal_temp.hpp"
#include "robot_type_config.hpp"

namespace IO {
Can_interface::Can_interface(const std::string &s) : name(s) {}
Can_interface::~Can_interface() = default;
// The motor destructor sends a disable frame to the fake bus.
bool Can_interface::send(const can_frame &) { return true; }
bool Can_interface::task() { return false; }
}

int main() {
    using namespace Config::InfantryTunnel;
    using G = Gimbal::GimbalT;
    CAN bus(Config::InfantryTunnel::gimbal_can);
    IO::io<CAN>.insert(bus);
    G g(Config::gimbal_config);
    g.robot_set = std::make_shared<Robot::Robot_set>();
    g.yaw_rela = &g.robot_set->gimbalT_1_yaw_reletive;
    auto &r = *g.robot_set;
    auto &shoot = g.shoot;
    shoot.robot_set = g.robot_set;
    Device::Rc_Controller rc(Config::rc_controller_serial);
    rc.init(g.robot_set); // No serial registered, feed unpack() directly.
    g.armed = true;
    g.infantry_tunnel_state = G::InfantryTunnelState::Drive;
    auto frame = [&](int s1, int s2) {
        Types::ReceivePacket_RC_CTRL p{};
        p.s1 = s1;
        p.s2 = s2;
        rc.unpack(p);
        g.infantry_tunnel_publish_shared();
    };
    auto step = [&](float left, float right, int temp = 30) {
        const float target = friction_speed_rad_s * friction_gear;
        can_frame f{};
        f.data[6] = temp;
        shoot.left_friction.unpack(f);
        shoot.right_friction.unpack(f);
        shoot.left_friction.data_.rotor_angular_velocity = left * target;
        shoot.right_friction.data_.rotor_angular_velocity = right * target;
        shoot.infantry_tunnel_step();
    };
    auto stopped = [&] {
        assert(!shoot.trigger_deadline_set && !shoot.trigger_ready && !r.infantry_tunnel_trigger_target);
    };
    g.homing = true;
    frame(S1_MIDDLE, S2_MIDDLE);
    frame(S1_MIDDLE, S2_UP);
    g.homing = false;
    frame(S1_MIDDLE, S2_UP);
    frame(S1_UP, S2_UP);
    step(0, 0);
    assert(r.infantry_tunnel_drive && !r.infantry_tunnel_shoot.friction && !r.infantry_tunnel_fric_cur[0]);
    stopped();

    // S1 first, or both switches up together: preheat only.
    for (int first : {S1_UP, S1_MIDDLE}) {
        frame(first, S2_MIDDLE);
        step(0, 0);
        assert(!r.infantry_tunnel_shoot.friction && !r.infantry_tunnel_shoot.trigger);
        frame(S1_UP, S2_UP);
        step(0, 0);
        assert(r.infantry_tunnel_drive && r.infantry_tunnel_fric_cur[0] > 0 && r.infantry_tunnel_fric_cur[1] < 0);
        step(1, -1);
        assert(r.infantry_tunnel_friction_ready && !r.infantry_tunnel_shoot.trigger);
        stopped();
    }

    frame(S1_MIDDLE, S2_UP);
    step(1, -1);
    assert(r.infantry_tunnel_friction_ready);
    stopped();
    frame(S1_UP, S2_UP);
    assert(r.infantry_tunnel_drive && r.infantry_tunnel_shoot.trigger);
    step(1, -1);
    stopped();
    const auto allow_vision = [&] {
        r.infantry_tunnel_auto_aim_active = true;
        r.is_aiming = true;
        r.vision_rx = std::chrono::steady_clock::now();
        r.cv_fire = true;
    };
    allow_vision();
    for (float low : {0.f, .94f, -1.f}) {
        step(low, -1);
        stopped();
        step(1, -low);
        stopped();
    }
    r.infantry_tunnel_tune.friction_speed_rad_s = 0;
    step(0, 0);
    stopped();
    r.infantry_tunnel_tune.friction_speed_rad_s = friction_speed_rad_s;
    step(.95f, -.95f);
    assert(r.infantry_tunnel_friction_ready && shoot.trigger_deadline_set);
    can_frame fb{};
    fb.len = 8;
    fb.can_id = 0x16;
    fb.data[0] = 0x16;
    fb.data[3] = 0x80;
    fb.data[4] = 8;
    shoot.dm_trigger.unpack(fb);
    step(1, -1);
    step(1, -1);
    assert(shoot.trigger_ready && r.infantry_tunnel_trigger_target == trigger_sign * trigger_speed_rad_s);
    frame(S1_MIDDLE, S2_UP);
    frame(S1_UP, S2_UP);
    allow_vision();
    step(.8f, -.8f);
    stopped();
    frame(S1_MIDDLE, S2_UP);
    step(.8f, -.8f);
    stopped();
    assert(r.infantry_tunnel_fric_cur[0] > 0 && r.infantry_tunnel_fric_cur[1] < 0);
    frame(S1_UP, S2_UP);
    allow_vision();
    step(.8f, -.8f);
    stopped();
    step(1, -1);
    assert(shoot.trigger_deadline_set);
    frame(S1_UP, S2_DOWN);
    step(0, 0);
    assert(!r.infantry_tunnel_shoot.friction && !r.infantry_tunnel_fric_cur[0] && !r.infantry_tunnel_fric_cur[1]);
    stopped();

    for (int bench : {0, 1, 2}) {
        r.wheel_bench.enabled = bench == 0;
        r.yaw_sweep.enabled = bench == 1;
        r.cascade_test = bench == 2;
        frame(S1_MIDDLE, S2_MIDDLE);
        frame(S1_MIDDLE, S2_UP);
        frame(S1_UP, S2_UP);
        step(1, -1);
        assert(!r.infantry_tunnel_drive && !r.infantry_tunnel_shoot_allowed && !r.infantry_tunnel_shoot.friction && !r.infantry_tunnel_fric_cur[0]);
        stopped();
    }
    r.cascade_test = false;
    frame(S1_MIDDLE, S2_MIDDLE);
    frame(S1_MIDDLE, S2_MIDDLE);
    frame(S1_MIDDLE, S2_UP);
    frame(S1_UP, S2_UP);
    step(1, -1);
    stopped();
    allow_vision();
    step(1, -1);
    assert(shoot.trigger_deadline_set);
    frame(S1_UP, S2_UP);
    assert(r.infantry_tunnel_shoot.trigger && r.infantry_tunnel_friction_ready);
    r.infantry_tunnel_auto_aim_active = true;
    r.cv_fire = false;
    step(1, -1);
    stopped();
    r.cv_fire = true;
    step(1, -1);
    assert(shoot.trigger_deadline_set);
    {
        can_frame fb{};
        fb.len = 8;
        fb.can_id = 0x16;
        fb.data[0] = 0x16;
        fb.data[3] = 0x80;
        fb.data[4] = 8;
        shoot.dm_trigger.unpack(fb);
    }
    step(1, -1);
    step(1, -1);
    assert(shoot.trigger_ready && r.infantry_tunnel_trigger_target == trigger_sign * trigger_speed_rad_s);
    r.vision_rx -= std::chrono::milliseconds(301);
    step(1, -1);
    stopped();
    assert(!r.infantry_tunnel_shoot.trigger && !r.auto_aim_status);
    frame(S1_UP, S2_UP);
    assert(!r.infantry_tunnel_shoot.trigger);
    r.infantry_tunnel_rc.rx_ms -= rc_timeout_ms;
    step(1, -1);
    stopped();
    assert(!r.infantry_tunnel_friction_ready && !r.infantry_tunnel_fric_cur[0]);
    frame(S1_UP, S2_UP);
    assert(r.infantry_tunnel_fault && !r.infantry_tunnel_shoot.friction && !r.infantry_tunnel_drive);
    r.infantry_tunnel_fault = false;
    frame(S1_MIDDLE, S2_MIDDLE);
    frame(S1_MIDDLE, S2_MIDDLE);
    frame(S1_MIDDLE, S2_UP);
    step(0, 0, friction_temp_limit + 1);
    assert(r.infantry_tunnel_fault && !r.infantry_tunnel_shoot.friction && !r.infantry_tunnel_fric_cur[0]);
    stopped();
    std::puts("PASS: InfantryTunnel S2 preheat, S1 sequence, speed gate, DM4310, bench, RC timeout and heat");
}
