#pragma once

#include <array>
#include <iostream>

#include "dji_motor.hpp"
#include "io.hpp"
#include "pid_controller.hpp"

namespace Chassis
{
    struct ChassisConfig
    {
        std::array<Hardware::DJIMotorConfig, 4> wheels_config;
        Pid::PidConfig chassis_follow_gimbal_pid_config{};
        Pid::PidConfig wheel_speed_pid_config{};
        const int ControlTime{}; //控制周期
        int8_t follow_dir;

        // ---- 新步兵 bubin 扩展（旧配置保持默认值，不影响旧车）----
        fp32 lateral_sign = 1.0f;
        fp32 max_wheel_mps = 2.5f;
        fp32 accel_mps2 = 0.0f;          // <=0 时不启用加速度限制
        fp32 turn_rate_deg_s = 120.0f;   // 旧字段保留
        fp32 yaw_rate_per_mps = 7.2f;    // 旧字段保留
        // 旧库 follow-gimbal PID 参数（可在线调，默认同 config_infantry.hpp）
        fp32 follow_kp = 2.0f;
        fp32 follow_ki = 0.0f;
        fp32 follow_kd = 10.0f;
        fp32 follow_max_out = 6.0f;
        fp32 follow_max_iout = 0.2f;
        bool bubin_mode = false;
    };
}  // namespace Chassis
