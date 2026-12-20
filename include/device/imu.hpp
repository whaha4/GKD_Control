#pragma once

#include "device/deviece_base.hpp"
#include "memory"
#include "robot.hpp"
#include "types.hpp"
#ifdef CONFIG_BUBIN
#include <chrono>
#include <mutex>
#endif

namespace Device
{
    class IMU : public DeviceBase
    {
       public:
        explicit IMU(const std::string& serial_name);

        fp32 yaw = 0;
        fp32 pitch = 0;
        fp32 roll = 0;
        fp32 yaw_rate = 0;
        fp32 pitch_rate = 0;
        fp32 roll_rate = 0;

        void enable();
        void unpack(const Types::ReceivePacket_IMU& pkg);
#ifdef CONFIG_BUBIN
        void unpack_dm(const Types::ReceivePacket_DmImu& pkg);
        struct Sample {
            float gyro[3] = {};  // 机体系 rad/s
            float quat[4] = {1.f, 0.f, 0.f, 0.f};
            float yaw = 0, pitch = 0, roll = 0;
            bool has_quat = false, has_gyro = false;
            float age_s = 0.f; // 最旧的姿态或角速度样本
        };
        Sample snapshot(float max_age_s) const;

       private:
        using Clock = std::chrono::steady_clock;
        mutable std::mutex dm_mutex;
        Clock::time_point last_gyro{}, last_quat{};
        Sample dm_sample{};
#endif

       private:
        std::string serial_name;
        std::shared_ptr<Robot::Robot_set> robot_set;
    };
}  // namespace Device
