#pragma once

#include "device/deviece_base.hpp"
#include "memory"
#include "robot.hpp"
#include "types.hpp"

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
        float gyro[3] = {0.f, 0.f, 0.f};  // 机体系 rad/s
        float quat[4] = {1.f, 0.f, 0.f, 0.f};  // W,X,Y,Z
        bool has_quat = false;
        bool has_gyro = false;
#endif

       private:
        std::string serial_name;
        std::shared_ptr<Robot::Robot_set> robot_set;
    };
}  // namespace Device
