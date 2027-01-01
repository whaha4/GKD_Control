// Linux/WSL loopback only. Link like infantry_tunnel_pitch_test.cc, without src/main.cc.
#include <arpa/inet.h>
#include <cassert>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <thread>

#include "robot_controller.hpp"
#include "io.hpp"

using namespace std::chrono_literals;

int main() {
    static_assert(sizeof(Robot::Auto_aim_control) == 14);
    static_assert(sizeof(Robot::SendAutoAimInfo) == 14);
    static_assert(offsetof(Robot::Auto_aim_control, fire) == 9);
    static_assert(offsetof(Robot::SendAutoAimInfo, red) == 13);
    constexpr float rad = M_PIf / 180.f;
    constexpr float kInfantryTunnelRad2Deg = 57.29577951308232f;
    const int client = socket(AF_INET, SOCK_DGRAM, 0);
    assert(client >= 0);
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    addr.sin_port = htons(11453);
    assert(bind(client, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) == 0);
    timeval timeout{1, 0};
    assert(setsockopt(client, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout)) == 0);

    using G = Gimbal::GimbalT;
    Gimbal::GimbalT g(Config::gimbal_config);
    auto robot = std::make_shared<Robot::Robot_set>();
    auto &r = *robot;
    Device::Rc_Controller rc(Config::rc_controller_serial);
    rc.init(robot); // No serial device registered. Inject frames via unpack().
    Types::ReceivePacket_RC_CTRL input{};
    input.s1 = S1_MIDDLE;
    input.s2 = S2_MIDDLE;
    for (const auto &name : Config::SocketInitList) IO::io<SOCKET>.insert(name);
    g.init(robot);
    assert(g.yaw_rela == &r.gimbalT_1_yaw_reletive);
    assert(g.yaw_set == &r.gimbalT_1_yaw_set && g.pitch_set == &r.gimbalT_1_pitch_set);
    addr.sin_port = htons(11451);
    socklen_t size = sizeof(addr);
    const auto send_frame = [&](const Robot::Auto_aim_control &p, size_t n = 14) {
        assert(sendto(client, &p, n, 0, reinterpret_cast<sockaddr*>(&addr), size) == ssize_t(n));
    };
    auto *socket = IO::io<SOCKET>["AUTO_AIM_CONTROL"];
    const auto wait_for_rx = [&](auto before) {
        for (int i = 0; i < 100; ++i) {
            socket->task(true); // 整车线程启动前，由测试模拟每拍的 UDP 轮询。
            {
                std::lock_guard lock(r.infantry_tunnel_mtx);
                if (r.vision_rx > before) return;
            }
            std::this_thread::sleep_for(1ms);
        }
        assert(false && "UDP callback timeout");
    };
    Robot::Auto_aim_control cmd{0x6a, .75f, -.125f, true};
    send_frame(cmd);
    socket->task(false);
    {
        std::lock_guard lock(r.infantry_tunnel_mtx);
        assert(r.vision_rx == std::chrono::steady_clock::time_point{});
    }
    assert(!r.is_aiming && !r.cv_fire && !r.auto_aim_status);

    // 普通驾驶使用 S2 上、S1 下请求自瞄。
    r.infantry_tunnel_shoot_allowed = true; // 正常驾驶时由云台线程发布。
    input.mouse_r = 1;
    rc.unpack(input);
    assert(!r.auto_aim_status);
    input.mouse_r = 0;
    rc.unpack(input); // 第二帧连续有效，S2 在中位只记录离开过上位。
    assert(!r.infantry_tunnel_shoot.friction && !r.auto_aim_status);
    r.infantry_tunnel_drive = true;
    input.s2 = S2_UP;
    input.s1 = S1_MIDDLE;
    rc.unpack(input);
    assert(r.infantry_tunnel_shoot.friction && !r.infantry_tunnel_shoot.trigger && !r.auto_aim_status);
    input.s1 = S1_DOWN;
    rc.unpack(input);
    assert(r.infantry_tunnel_shoot.friction && !r.infantry_tunnel_shoot.trigger && r.auto_aim_status);

    const auto first = r.vision_rx;
    send_frame(cmd);
    wait_for_rx(first);
    assert(r.is_aiming && r.cv_fire && r.gimbalT_1_yaw_set == cmd.yaw_set &&
           r.gimbalT_1_pitch_set == cmd.pitch_set);
    // 未使能时只记录视觉字段，不接管控制。
    g.infantry_tunnel_apply_controls(0, 0, S1_DOWN, S2_UP, 0.005f, r.infantry_tunnel_tune);
    assert(!g.auto_aim_active && !r.infantry_tunnel_auto_aim_active);

    const auto good = r.vision_rx;
    send_frame(cmd, 6);
    send_frame({0x37, 0, 0, false});
    send_frame({0x6a, NAN, 0, false});
    socket->task(true);
    {
        std::lock_guard lock(r.infantry_tunnel_mtx);
        assert(r.vision_rx == good && r.cv_fire);
    }

    // 使能并进入 B 模式 / 颈部 Hold，验证 Yaw 和 Pitch 目标接管。
    const auto feedback = [](Hardware::DMMotor &m, float angle_deg) {
        can_frame f{};
        f.can_id = m.can_info.master_id_;
        f.len = 8;
        f.data[0] = 0x10 | m.can_info.can_id_;
        m.unpack(f);
        m.data_ = {angle_deg * rad, 0.f, 0.f};
    };
    const auto refresh_feedback = [&] {
        feedback(g.neck_motor, Config::InfantryTunnel::neck_max_deg);
        feedback(g.head_motor, Config::InfantryTunnel::head_zero_deg);
        feedback(g.yaw_motor, Config::InfantryTunnel::yaw_zero_deg);
    };
    refresh_feedback();
    g.armed = true;
    g.infantry_tunnel_state = G::InfantryTunnelState::Drive;
    g.mode = 'B';
    g.neck_state = G::NeckState::Hold;
    g.homing = false;
    g.yaw_world_valid = true;
    g.yaw_world_deg = 0.f;
    g.sample.has_gyro = true;
    g.sample.has_euler = true;
    g.sample.pitch = 0.f;
    g.pitch_rate_deg_s = 0.f;

    g.infantry_tunnel_apply_controls(0, 0, S1_DOWN, S2_UP, 0.005f, r.infantry_tunnel_tune);
    assert(g.auto_aim_active && r.infantry_tunnel_auto_aim_active);
    assert(!g.pitch_slow);
    g.infantry_tunnel_yaw_tick(0.001f, g.infantry_tunnel_read_rc());
    const float expect_yaw = Gimbal::InfantryTunnelYaw::wrap(cmd.yaw_set * kInfantryTunnelRad2Deg);
    assert(std::abs(g.yaw_world_target_deg - expect_yaw) < 0.01f);
    assert(r.yaw_cascade.goal == g.yaw_world_target_deg);
    refresh_feedback();
    g.infantry_tunnel_pitch_tick(0.005f, r.infantry_tunnel_tune);
    assert(std::abs(g.pitch_target.deg - cmd.pitch_set * kInfantryTunnelRad2Deg) < 0.001f);

    // 两个 5 ms 整机周期之间，连续四个 1 ms 周期只更新 Yaw。
    const float last_pitch = g.pitch_request_deg;
    for (float yaw : {-.20f, .10f, -.15f, cmd.yaw_set}) {
        send_frame({0x6a, yaw, .1f, false});
        socket->task(true);
        g.infantry_tunnel_yaw_tick(.001f, g.infantry_tunnel_read_rc());
        assert(std::abs(g.yaw_world_target_deg - yaw * kInfantryTunnelRad2Deg) < .001f);
        assert(g.pitch_request_deg == last_pitch);
    }
    // 没有新包时继续使用最近的有效目标。
    g.infantry_tunnel_yaw_tick(.001f, g.infantry_tunnel_read_rc());
    assert(std::abs(g.yaw_world_target_deg - expect_yaw) < .001f);

    // 自瞄接管时摇杆无效。
    input.ch0 = 660;
    rc.unpack(input);
    g.infantry_tunnel_apply_controls(660, 660, S1_DOWN, S2_UP, 0.005f, r.infantry_tunnel_tune);
    assert(g.pitch_request_deg_s == 0.f && g.auto_aim_active);
    g.infantry_tunnel_yaw_tick(0.001f, g.infantry_tunnel_read_rc());
    assert(std::abs(g.yaw_world_target_deg - expect_yaw) < 0.001f);
    input.ch0 = 0;
    rc.unpack(input);

    // Pitch 目标夹到 ±15° 世界角。
    cmd.pitch_set = 0.5f;
    const auto before_clamp = r.vision_rx;
    send_frame(cmd);
    wait_for_rx(before_clamp);
    g.infantry_tunnel_apply_controls(0, 0, S1_DOWN, S2_UP, 0.005f, r.infantry_tunnel_tune);
    assert(std::abs(g.pitch_request_deg - Config::InfantryTunnel::imu_pitch_max_deg) < 1e-4f);
    refresh_feedback();
    g.infantry_tunnel_pitch_tick(0.005f, r.infantry_tunnel_tune);
    assert(g.pitch_target.deg == Config::InfantryTunnel::imu_pitch_max_deg);

    // 台架模式不接管。
    r.cascade_test = true;
    g.infantry_tunnel_apply_controls(0, 0, S1_DOWN, S2_UP, 0.005f, r.infantry_tunnel_tune);
    assert(!g.auto_aim_active && !r.infantry_tunnel_auto_aim_active);
    r.cascade_test = false;

    const float held_yaw = g.yaw_world_target_deg;
    input.s1 = S1_MIDDLE;
    rc.unpack(input);
    assert(!r.auto_aim_status && !r.cv_fire && !r.is_aiming);
    g.infantry_tunnel_apply_controls(0, 0, S1_MIDDLE, S2_UP, 0.005f, r.infantry_tunnel_tune);
    assert(!g.auto_aim_active && !r.infantry_tunnel_auto_aim_active);
    g.infantry_tunnel_yaw_tick(0.001f, g.infantry_tunnel_read_rc());
    assert(std::abs(g.yaw_world_target_deg - held_yaw) < 1e-3f);
    refresh_feedback();
    g.infantry_tunnel_pitch_tick(0.005f, r.infantry_tunnel_tune);
    assert(g.pitch_target.deg == 0.f);

    // 首包无需等待 Pitch 周期，超时也在 Yaw 快速周期内生效。
    input.s1 = S1_DOWN;
    rc.unpack(input);
    assert(r.auto_aim_status);
    g.infantry_tunnel_update_auto_aim(true);
    assert(!g.auto_aim_active && !r.infantry_tunnel_auto_aim_active);
    cmd.yaw_set = -.3f;
    const auto before_timeout = r.vision_rx;
    send_frame(cmd);
    wait_for_rx(before_timeout);
    g.infantry_tunnel_yaw_tick(.001f, g.infantry_tunnel_read_rc());
    assert(std::abs(g.yaw_world_target_deg - cmd.yaw_set * kInfantryTunnelRad2Deg) < .001f);
    assert(g.pitch_request_deg == 0.f);
    {
        std::lock_guard lock(r.infantry_tunnel_mtx);
        r.vision_rx -= 301ms;
        assert(r.is_aiming && r.cv_fire);
    }
    g.infantry_tunnel_yaw_tick(.001f, g.infantry_tunnel_read_rc());
    assert(!r.cv_fire && !r.is_aiming);
    g.infantry_tunnel_apply_controls(0, 0, S1_DOWN, S2_UP, 0.005f, r.infantry_tunnel_tune);
    assert(!g.auto_aim_active && !r.infantry_tunnel_auto_aim_active);
    assert(!r.cv_fire && !r.is_aiming);
    rc.unpack(input);
    assert(r.auto_aim_status && !r.infantry_tunnel_shoot.trigger);

    // 恢复为未使能状态，再验证回传姿态和超时清理。
    g.armed = false;
    g.infantry_tunnel_state = G::InfantryTunnelState::Locked;
    g.mode = 'A';
    g.neck_state = G::NeckState::Free;
    g.homing = false;
    g.auto_aim_active = false;
    {
        std::lock_guard lock(r.infantry_tunnel_mtx);
        r.infantry_tunnel_auto_aim_active = false;
        r.infantry_tunnel_drive = false;
        r.infantry_tunnel_shoot_allowed = false;
    }
    input.ch0 = 0;
    input.s1 = S1_MIDDLE;
    input.s2 = S2_MIDDLE;
    rc.unpack(input);
    assert(!r.auto_aim_status && !r.cv_fire && !r.is_aiming);

    Types::ReceivePacket_DmImu pkt{};
    pkt.frame_type = 0x02;
    pkt.gyro[2] = 1.f;
    g.imu.unpack_dm(pkt);
    pkt.frame_type = 0x03;
    pkt.euler_deg[0] = -15.f;
    pkt.euler_deg[1] = 7.5f;
    pkt.euler_deg[2] = -72.f;
    g.imu.unpack_dm(pkt);

    g.update_data();
    g.yaw_world_valid = true;
    g.infantry_tunnel_update_world_yaw(.001f);
    const auto yaw = g.yaw_world_deg;
    float pitch;
    assert(g.infantry_tunnel_imu_pitch_deg(pitch));

    // Exercise the real task loop with only loopback UDP registered, no CAN or serial.
    std::thread loop(&Gimbal::GimbalT::task, &g);
    Robot::SendAutoAimInfo reply{};
    assert(recvfrom(client, &reply, sizeof(reply), MSG_TRUNC,
                    reinterpret_cast<sockaddr*>(&addr), &size) == sizeof(reply));
    assert(ntohs(addr.sin_port) == 11451 && addr.sin_addr.s_addr == htonl(INADDR_LOOPBACK));
    assert(reply.header == 0x6a && reply.red == Config::InfantryTunnel::auto_aim_red);
    assert(std::abs(reply.yaw - yaw * rad) < 1e-6f && std::abs(reply.pitch - pitch * rad) < 1e-6f);
    assert(reply.yaw == -72.f * rad && reply.pitch == 7.5f * rad && reply.roll == -15.f * rad);
    {
        std::lock_guard lock(r.infantry_tunnel_mtx);
        assert(!r.auto_aim_status && !r.is_aiming && !r.cv_fire);
        assert(!r.infantry_tunnel_armed && !r.infantry_tunnel_drive);
    }
    close(client);
    std::printf("PASS InfantryTunnel auto aim S2+S1 switch, B/Hold target, clamp, exit, timeout, UDP 11451/11453\n");
    std::fflush(stdout);
    std::_Exit(0); // The real gimbal task runs for the lifetime of the process.
}
