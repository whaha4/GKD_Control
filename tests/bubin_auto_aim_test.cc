// Linux/WSL loopback only. Link like bubin_pitch_test.cc, without src/main.cc.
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
    const int client = socket(AF_INET, SOCK_DGRAM, 0);
    assert(client >= 0);
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    addr.sin_port = htons(11453);
    assert(bind(client, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) == 0);
    timeval timeout{1, 0};
    assert(setsockopt(client, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout)) == 0);

    Gimbal::GimbalT g(Config::gimbal_config);
    auto robot = std::make_shared<Robot::Robot_set>();
    auto &r = *robot;
    Device::Rc_Controller rc(Config::rc_controller_serial);
    rc.init(robot); // No serial device registered. Inject frames via unpack().
    Types::ReceivePacket_RC_CTRL input{};
    input.s1 = S1_MIDDLE;
    input.s2 = S2_MIDDLE;
    input.mouse_r = 1;
    for (const auto &name : Config::SocketInitList) IO::io<SOCKET>.insert(name);
    g.init(robot);
    assert(g.yaw_rela == &r.gimbalT_1_yaw_reletive);
    assert(g.yaw_set == &r.gimbalT_1_yaw_set && g.pitch_set == &r.gimbalT_1_pitch_set);
    addr.sin_port = htons(11451);
    socklen_t size = sizeof(addr);
    const auto send_frame = [&](const Robot::Auto_aim_control &p, size_t n = 14) {
        assert(sendto(client, &p, n, 0, reinterpret_cast<sockaddr*>(&addr), size) == ssize_t(n));
    };
    const auto wait_for_rx = [&](auto before) {
        for (int i = 0; i < 100; ++i) {
            {
                std::lock_guard lock(r.bubin_mtx);
                if (g.receive_auto_aim > before) return;
            }
            std::this_thread::sleep_for(1ms);
        }
        assert(false && "UDP callback timeout");
    };
    Robot::Auto_aim_control cmd{0x6a, .75f, -.125f, true};
    send_frame(cmd);
    wait_for_rx(std::chrono::steady_clock::time_point{});
    assert(!r.is_aiming && !r.cv_fire);
    rc.unpack(input);
    const auto first = g.receive_auto_aim;
    send_frame(cmd);
    wait_for_rx(first);
    assert(r.is_aiming && r.cv_fire && r.gimbalT_1_yaw_set == cmd.yaw_set &&
           r.gimbalT_1_pitch_set == cmd.pitch_set);
    assert(!r.bubin_shoot.trigger && !r.bubin_shoot.friction && !r.bubin_drive && !r.bubin_armed);
    assert(g.yaw_world_target_deg == 0 && g.pitch_target.deg == 0);
    const auto good = g.receive_auto_aim;
    send_frame(cmd, 6);
    send_frame({0x37, 0, 0, false});
    send_frame({0x6a, NAN, 0, false});
    std::this_thread::sleep_for(20ms);
    {
        std::lock_guard lock(r.bubin_mtx);
        assert(g.receive_auto_aim == good && r.cv_fire);
    }
    input.mouse_r = 0;
    rc.unpack(input);
    assert(!r.auto_aim_status && !r.cv_fire && !r.is_aiming);
    input.s1 = S1_DOWN;
    input.s2 = S2_UP;
    rc.unpack(input);
    assert(!r.auto_aim_status);
    input.mouse_r = 1;
    rc.unpack(input);
    assert(r.auto_aim_status && !r.bubin_shoot.friction);
    send_frame(cmd);
    wait_for_rx(good);
    {
        std::lock_guard lock(r.bubin_mtx);
        assert(r.is_aiming && r.cv_fire);
        g.receive_auto_aim -= 301ms;
    }
    rc.unpack(input);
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
    g.bubin_update_world_yaw(.001f);
    const auto yaw = g.yaw_world_deg;
    float pitch;
    assert(g.bubin_imu_pitch_deg(pitch));

    // Exercise the real task loop with only loopback UDP registered, no CAN or serial.
    std::thread loop(&Gimbal::GimbalT::task, &g);
    Robot::SendAutoAimInfo reply{};
    assert(recvfrom(client, &reply, sizeof(reply), MSG_TRUNC,
                    reinterpret_cast<sockaddr*>(&addr), &size) == sizeof(reply));
    assert(ntohs(addr.sin_port) == 11451 && addr.sin_addr.s_addr == htonl(INADDR_LOOPBACK));
    assert(reply.header == 0x6a && reply.red == Config::Bubin::auto_aim_red);
    constexpr float rad = M_PIf / 180.f;
    assert(std::abs(reply.yaw - yaw * rad) < 1e-6f && std::abs(reply.pitch - pitch * rad) < 1e-6f);
    assert(reply.yaw == -72.f * rad && reply.pitch == 7.5f * rad && reply.roll == -15.f * rad);
    {
        std::lock_guard lock(r.bubin_mtx);
        assert(r.auto_aim_status && !r.is_aiming && !r.cv_fire);
        assert(!r.bubin_armed && !r.bubin_drive);
    }
    close(client);
    std::printf("PASS Bubin UDP 11451/11453, 14-byte frames, IMU, red=%d, RC, timeout, isolation\n",
                int(reply.red));
    std::fflush(stdout);
    std::_Exit(0); // The IO registry owns a process-lifetime receive thread.
}
