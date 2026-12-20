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
#ifdef CONFIG_BUBIN
        serial_interface->register_callback<Types::ReceivePacket_DmImu>(
            [&](const Types::ReceivePacket_DmImu &rp) { unpack_dm(rp); });
#else
        serial_interface->register_callback<Types::ReceivePacket_IMU>(
            [&](const Types::ReceivePacket_IMU &rp) { unpack(rp); });
#endif
    }

#ifdef CONFIG_BUBIN
    IMU::Sample IMU::snapshot(float max_age_s) const {
        std::lock_guard lock(dm_mutex);
        const auto now = Clock::now();
        const auto timeout = std::chrono::duration<float>(max_age_s);
        auto sample = dm_sample;
        sample.has_gyro = last_gyro != Clock::time_point{} && now - last_gyro < timeout;
        sample.has_quat = last_quat != Clock::time_point{} && now - last_quat < timeout;
        sample.age_s = std::chrono::duration<float>(now - std::min(last_gyro, last_quat)).count();
        return sample;
    }

    void IMU::unpack_dm(const Types::ReceivePacket_DmImu &pkg) {
        std::lock_guard lock(dm_mutex);
        auto &gyro = dm_sample.gyro;
        auto &quat = dm_sample.quat;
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
        } else if (pkg.frame_type == 0x04) {
            float norm2 = 0;
            for (int i = 0; i < 4; ++i) norm2 += pkg.quat[i] * pkg.quat[i];
            if (!std::isfinite(norm2) || norm2 < 0.8f || norm2 > 1.2f) {
                last_quat = {};
                return;
            }
            quat[0] = pkg.quat[0];
            quat[1] = pkg.quat[1];
            quat[2] = pkg.quat[2];
            quat[3] = pkg.quat[3];
            const float w = quat[0], x = quat[1], y = quat[2], z = quat[3];
            roll = std::atan2(2.0f * (w * x + y * z), 1.0f - 2.0f * (x * x + y * y));
            float sinp = 2.0f * (w * y - z * x);
            sinp = std::clamp(sinp, -1.0f, 1.0f);
            pitch = std::asin(sinp);
            yaw = std::atan2(2.0f * (w * z + x * y), 1.0f - 2.0f * (y * y + z * z));
            dm_sample.roll = roll;
            dm_sample.pitch = pitch;
            dm_sample.yaw = yaw;
            last_quat = Clock::now();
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
