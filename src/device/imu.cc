#include "device/imu.hpp"

#include "io.hpp"
#include "serial_interface.hpp"
#include "user_lib.hpp"
#include <algorithm>
#include <cmath>

namespace Device
{
    IMU::IMU(const std::string &serial_name) : serial_name(serial_name) {
    }

    void IMU::enable() {
        auto serial_interface = IO::io<SERIAL>[serial_name];
        if (serial_interface == nullptr) {
            LOG_ERR("IMU Error: no serial named %s\n", serial_name.c_str());
            return;
        }
#ifdef CONFIG_INFANTRY_TUNNEL
        serial_interface->register_callback<Types::ReceivePacket_DmImu>(
            [&](const Types::ReceivePacket_DmImu &rp) { unpack_dm(rp); });
#else
        serial_interface->register_callback<Types::ReceivePacket_IMU>(
            [&](const Types::ReceivePacket_IMU &rp) { unpack(rp); });
#endif
    }

#ifdef CONFIG_INFANTRY_TUNNEL
    IMU::Sample IMU::snapshot(float max_age_s) const {
        std::lock_guard lock(dm_mutex);
        const auto now = Clock::now();
        const auto timeout = std::chrono::duration<float>(max_age_s);
        auto sample = dm_sample;
        sample.has_gyro = last_gyro != Clock::time_point{} && now - last_gyro < timeout;
        sample.has_euler = last_euler != Clock::time_point{} && now - last_euler < timeout;
        sample.age_s = std::chrono::duration<float>(now - std::min(last_gyro, last_euler)).count();
        return sample;
    }

    void IMU::unpack_dm(const Types::ReceivePacket_DmImu &pkg) {
        std::lock_guard lock(dm_mutex);
        auto &gyro = dm_sample.gyro;
        if (pkg.frame_type == 0x02) {
            if (!std::isfinite(pkg.gyro[0]) || !std::isfinite(pkg.gyro[1]) ||
                !std::isfinite(pkg.gyro[2])) {
                last_gyro = {};
                return;
            }
            gyro[0] = pkg.gyro[0];
            gyro[1] = pkg.gyro[1];
            gyro[2] = pkg.gyro[2];
            last_gyro = Clock::now();
        } else if (pkg.frame_type == 0x03) {
            const auto &deg = pkg.euler_deg;
            if (!std::isfinite(deg[0]) || !std::isfinite(deg[1]) || !std::isfinite(deg[2]) ||
                std::abs(deg[0]) > 180.f || std::abs(deg[1]) > 90.f || std::abs(deg[2]) > 180.f) {
                last_euler = {};
                return;
            }
            constexpr float rad = M_PIf / 180.f;
            dm_sample.roll = roll = deg[0] * rad;
            dm_sample.pitch = pitch = deg[1] * rad;
            dm_sample.yaw = yaw = deg[2] * rad;
            last_euler = Clock::now();
        } else {
            return;
        }
        update_time();
    }
#endif

    void IMU::unpack(const Types::ReceivePacket_IMU &pkg) {
        yaw = UserLib::rad_format(pkg.yaw * (M_PIf / 180));
        pitch = -UserLib::rad_format(pkg.pitch * (M_PIf / 180));
        roll = UserLib::rad_format(pkg.roll * (M_PIf / 180));
        yaw_rate = pkg.yaw_v * (M_PIf / 180) / 1000;
        pitch_rate = pkg.pitch_v * (M_PIf / 180) / 1000;
        roll_rate = pkg.roll_v * (M_PIf / 180) / 1000;
        update_time();
    }
}  // namespace Device
