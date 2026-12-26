// Linux/WSL pseudo-terminal. No hardware registration, CAN or real serial port.
#include <array>
#include <atomic>
#include <cassert>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <pty.h>
#include <thread>
#include <unistd.h>

#include "gimbal/gimbal_temp.hpp"
#include "robot_type_config.hpp"
#include "serial_interface.hpp"
#include "io/dm_imu_frame.hpp"

using namespace std::chrono_literals;

int main() {
    int master, slave;
    char path[128]{};
    assert(openpty(&master, &slave, path, nullptr, nullptr) == 0);
    SERIAL serial(path, 115200, 200, SERIAL::Protocol::DmImu);
    Gimbal::GimbalT g(Config::gimbal_config);
    std::atomic<unsigned> count{};
    serial.register_callback<Types::ReceivePacket_DmImu>([&](const auto &pkt) {
        g.imu.unpack_dm(pkt);
        ++count;
    });
    std::thread receiver([&] { serial.task(); });
    auto send_frame = [&](uint8_t type, float a, float b, float c, float d = 0.f) {
        const float data[]{a, b, c, d};
        uint8_t frame[23]{0x55, 0xaa, 1, type};
        const int n = type == 4 ? 20 : 16;
        std::memcpy(frame + 4, data, n - 4);
        const uint16_t crc = IO::dm_imu_crc(std::span(frame).first(n));
        frame[n] = crc & 0xff;
        frame[n + 1] = crc >> 8;
        frame[n + 2] = 0x0a;
        assert(write(master, frame, n + 3) == n + 3);
    };
    auto receive = [&](unsigned expected) {
        for (int i = 0; count < expected && i < 500; ++i) std::this_thread::sleep_for(1ms);
        assert(count == expected);
        g.update_data();
    };
    uint8_t damaged[19]{0x55, 0xaa, 1, 3};
    damaged[18] = 0x0a;
    assert(write(master, damaged, sizeof(damaged)) == sizeof(damaged));
    send_frame(4, 1, 0, 0, 0);
    send_frame(2, 1, 2, 3);
    receive(1);
    assert(g.sample.has_gyro && !g.sample.has_euler);
    send_frame(3, 30, -20, 179);
    receive(2);
    constexpr float rad = M_PIf / 180.f;
    assert(g.sample.has_euler && g.sample.pitch == -20 * rad && g.sample.roll == 30 * rad);
    g.yaw_world_valid = true;
    for (int i = 0; i < 1000; ++i) g.infantry_tunnel_update_world_yaw(.001f);
    assert(std::abs(g.yaw_world_deg - 179.f) < .001f); // Nonzero gyro never advances the angle.
    const float wz = std::sin(20 * rad) + std::cos(20 * rad) * (1.f + 3 * std::cos(30 * rad));
    assert(std::abs(g.yaw_rate_sensor.raw - wz) < 1e-5f);
    send_frame(3, 0, 0, -179);
    receive(3);
    g.infantry_tunnel_update_world_yaw(.001f);
    assert(std::abs(Gimbal::InfantryTunnelYaw::wrap(g.yaw_world_deg - 179.f) - 2.f) < .001f);
    send_frame(3, 0, NAN, 0);
    receive(4);
    assert(!g.sample.has_euler);
    send_frame(3, 0, 95, 0);
    receive(5);
    assert(!g.sample.has_euler);
    send_frame(3, 0, 3, 5);
    receive(6);
    assert(g.sample.has_euler);
    std::this_thread::sleep_for(60ms);
    send_frame(4, 1, 0, 0, 0);
    send_frame(2, 0, 0, 0);
    receive(7);
    auto stale = g.imu.snapshot(.05f);
    assert(!stale.has_euler && stale.has_gyro);
    std::puts("PASS DM serial, Euler axes, gyro projection, wrap, invalid and stale frames");
    std::fflush(stdout);
    std::_Exit(0); // Production serial.task() runs for the life of the process.
}
