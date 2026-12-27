#pragma once

#include <array>
#include <iostream>

#include "dji_motor.hpp"
#include "io.hpp"
#include "pid_controller.hpp"

namespace Chassis
{
    inline constexpr fp32 max_wheel_speed = 2.5f;
    inline constexpr Pid::PidConfig infantry_follow_pid{2.f, 0.f, 10.f, 6.f, .2f};
    inline constexpr Pid::PidConfig infantry_wheel_pid{15000.f, 10.f, 0.f, 14000.f, 10000.f};

    struct ChassisConfig
    {
        std::array<Hardware::DJIMotorConfig, 4> wheels_config;
        Pid::PidConfig chassis_follow_gimbal_pid_config{};
        Pid::PidConfig wheel_speed_pid_config{};
        const int ControlTime{}; //控制周期
        int8_t follow_dir;
    };
}  // namespace Chassis
