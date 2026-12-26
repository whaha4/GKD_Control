#pragma once
#include <optional>
#include <vector>

#include "dji_motor.hpp"
#include "dm_motor.hpp"
#include "pid_controller.hpp"

namespace Shoot
{
    struct ShootConfig
    {
        Hardware::DJIMotorConfig left_friction_motor_config;
        Hardware::DJIMotorConfig right_friction_motor_config;
        Hardware::DJIMotorConfig trigger_motor_config;
        Pid::PidConfig friction_speed_pid_config;
        Pid::PidConfig trigger_speed_pid_config;
        int gimbal_id;
        // CONFIG_INFANTRY_TUNNEL：拨弹 DM4310（速度模式）
        std::optional<Hardware::DMMotorConfig> dm_trigger_motor_config;
    };

}  // namespace Shoot
