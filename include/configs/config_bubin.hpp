#pragma once

#include <cmath>
#include <cstdint>
#include <string>
#include <tuple>
#include <vector>

#include "chassis/chassis_config.hpp"
#include "device/dm_motor.hpp"
#include "gimbal/gimbal_config.hpp"
#include "gimbal/gimbal_temp.hpp"
#include "pid_controller.hpp"
#include "shoot_config.hpp"
#include "types.hpp"

// 新步兵 bubin 配置：整车接线/标定参数，沿用 infantry_9025 原框架。
namespace Config
{
    namespace Bubin
    {
        // ---- 串口/CAN ----
        inline constexpr const char *dm_imu_port =
            "/dev/serial/by-id/usb-DM-Tech_DM-IMU-L1_DMIMU20250212-if00";

        // ---- 遥控 ----
        inline constexpr int rc_deadband = 35;
        inline constexpr float rc_timeout_s = 0.10f;
        inline constexpr float neutral_hold_s = 0.40f;
        inline constexpr float gyro_calib_max_rad_s = 0.15f; // 零偏标定时跳过明显运动的采样

        // ---- 底盘 ----
        inline constexpr float chassis_rpm_to_mps =
            6.28318530718f * 0.075f / (60.0f * 19.0f);
        inline constexpr float max_wheel_mps = 0.70f;
        inline constexpr float turn_mps = 0.50f;
        inline constexpr float accel_mps2 = 2.5f;
        inline constexpr float chassis_kp = 15000.0f;
        inline constexpr float chassis_ki = 10.0f;
        inline constexpr float chassis_current_limit = 14000.0f;
        inline constexpr float chassis_integral_limit = 2000.0f;
        inline constexpr float chassis_lateral_sign = -1.0f;
        inline constexpr float yaw_rate_per_mps = 7.2f;
        inline constexpr float yaw_ch0_sign = -1.0f;
        inline constexpr float yaw_rc_speed_deg_s = 120.0f;
        // 旧库 follow-gimbal 参数（config_infantry.hpp / chassis.cc）：
        // chassis_angle_pid: PidRad(kp=2.0, ki=0, kd=10, max_out=6, max_iout=0.2) >> Invert(follow_dir=-1)
        inline constexpr float follow_kp = 1.6f;
        inline constexpr float follow_ki = 0.0f;
        inline constexpr float follow_kd = 10.0f;
        inline constexpr float follow_max_out = 6.0f;
        inline constexpr float follow_max_iout = 0.2f;
        inline constexpr uint32_t chassis_feedback_timeout_ms = 40;

        // ---- 颈部/头部/yaw（角度均为度）----
        inline constexpr float neck_min_deg = -134.0f;
        inline constexpr float neck_max_deg = -68.71f;
        inline constexpr float imu_pitch_min_deg = -15.0f;
        inline constexpr float imu_pitch_max_deg = 15.0f;
        inline constexpr float pitch_level_tol_deg = 3.0f;
        inline constexpr float head_enc_soft_min_deg = -360.0f;
        inline constexpr float head_enc_soft_max_deg = 360.0f;
        inline constexpr float head_ki = 20.0f;
        inline constexpr float neck_ki = 80.0f;
        inline constexpr float neck_speed_deg_s = 60.0f;
        inline constexpr float neck_accel_deg_s2 = 700.0f;
        inline constexpr float head_jog_speed_deg_s = 60.0f;
        inline constexpr float head_accel_deg_s2 = 800.0f;
        inline constexpr float head_damp_nm_s_per_rad = 0.5f; // 软件速度阻尼 N·m·s/rad
        inline constexpr float head_imu_max_deg_s = 50.0f;
        // 融合 pitch 已大幅抑制加速度干扰，外环增益保持 5 左右（阻尼比约 0.8~0.9），
        // 过高（如 10）会在到位/回水平时欠阻尼、来回抖几下才停。
        inline constexpr float head_imu_kp = 5.0f;
        // 头部 IMU pitch 互补滤波：陀螺积分快速跟随 + 四元数 pitch 慢速回正，
        // 抑制行驶加减速时 DM IMU 四元数姿态估计的加速度干扰。
        inline constexpr float pitch_comp_tau_s = 2.5f;
        inline constexpr float neck_head_ff = 1.0f;
        inline constexpr float pitch_sign = -1.0f;
        inline constexpr float key_hold_s = 0.15f;

        inline constexpr float neck_slow_zone_deg = neck_max_deg - 8.0f;
        inline constexpr float contact_window_low_deg = neck_max_deg - 4.0f;
        inline constexpr float contact_window_high_deg = neck_max_deg + 3.0f;
        inline constexpr float neck_approach_target_deg = neck_max_deg + 20.0f;
        inline constexpr float neck_approach_deg_s = 12.0f;
        inline constexpr float contact_vel_deg_s = 1.5f;
        inline constexpr float contact_torque_margin_nm = 0.5f;
        inline constexpr float contact_confirm_s = 0.25f;
        inline constexpr float preload_torque_nm = 0.5f;
        inline constexpr float release_time_s = 0.5f;
        inline constexpr float hold_drift_limit_deg = 4.0f;
        inline constexpr float neck_max_torque_nm = 5.0f;
        inline constexpr float head_max_torque_nm = 5.0f;
        inline constexpr float neck_pos_kp = 50.0f;   // N·m/rad
        inline constexpr float head_pos_kp = 35.0f;   // N·m/rad
        inline constexpr float neck_hold_kp_nm_per_deg = 0.5f;   // Hold 位置修正系数
        inline constexpr float neck_hold_trim_max_nm = 0.8f;     // Hold 位置修正上限（有界，不累积）
        inline constexpr float neck_default_gravity_nm = 2.45f;  // 没有有效基准时的保守重力力矩

        inline constexpr float yaw_zero_deg = -93.16f;
        // can0 ID7 DM4310. B 模式世界角跟踪；松杆后立即停止推进世界目标。
        inline constexpr float yaw_speed_deg_s = 100.0f;
        inline constexpr float yaw_accel_deg_s2 = 500.0f;
        inline constexpr float yaw_pos_kp = 20.0f;
        inline constexpr float yaw_ki = 0.0f;
        inline constexpr float yaw_max_torque_nm = 5.0f;
        inline constexpr float yaw_damp_nm_s_per_rad = 0.5f;
        // A 模式和归位。编码器环不积分，默认只使用电机内部的 MIT 阻尼。
        inline constexpr float yaw_home_speed_deg_s = 30.0f;
        inline constexpr float yaw_rel_kp = 12.0f;
        inline constexpr float yaw_rel_damp = 0.0f;
        inline constexpr float yaw_rel_limit_nm = 1.2f;
        inline constexpr float yaw_motor_kd = 1.5f;

        // ---- 安全 ----
        inline constexpr float torque_limit_nm = 30.0f;
        inline constexpr float vel_limit_deg_s = 150.0f;
        inline constexpr float yaw_vel_limit_deg_s = 220.0f;
        inline constexpr int temp_limit_c = 80;
        inline constexpr float feedback_timeout_s = 0.15f;
        inline constexpr float imu_timeout_s = 0.20f;
        inline constexpr float enable_timeout_s = 0.50f;
        inline constexpr float control_period_s = 0.005f;
        inline constexpr float show_period_s = 0.50f;
        inline constexpr float log_period_s = 0.10f;
        inline constexpr uint16_t scope_port = 9001;

        // ---- 射击 ----
        inline constexpr float friction_targets[2] = {25.0f, -25.0f}; // 输出轴 rad/s（兼容保留）
        inline constexpr float friction_speed_rad_s = 25.0f;
        // 两侧摩擦轮都达到目标速度的该比例后，才启动拨弹；达标后本次开火期间锁存
        inline constexpr float friction_ready_ratio = 0.95f;
        inline constexpr float trigger_speed_rad_s = 10.0f;
        inline constexpr float friction_gear = 3591.0f / 187.0f;
        inline constexpr float friction_kp = 80.0f;
        inline constexpr float friction_ki = 0.6f;
        inline constexpr float friction_max_out = 1500.0f;
        inline constexpr float friction_max_i = 300.0f;
        inline constexpr float friction_timeout_s = 0.10f;
        inline constexpr int friction_temp_limit = 80;
        inline constexpr float trigger_speed = 10.0f;
        inline constexpr float trigger_sign = -1.0f;
        inline constexpr float trigger_max_speed = 10.0f;
        inline constexpr float trigger_guard_torque = 11.0f;
        inline constexpr float trigger_timeout_s = 0.10f;
        inline constexpr float trigger_enable_timeout_s = 0.50f;
    }  // namespace Bubin

    using GimbalType = Gimbal::GimbalT;

    const std::vector<std::string> CanInitList = { "can0", "can1" };

    const std::vector<std::string> SocketInitList = {};

    const std::vector<std::tuple<std::string, int, int>> SerialInitList = {
        { "/dev/IMU_HERO", 115200, 2000 },
        { Bubin::dm_imu_port, 115200, 2000 },
    };

    const std::string rc_controller_serial = "/dev/IMU_HERO";

    // 新步兵暂未接超级电容
    const std::string super_cap_can_interface = "";

    const Chassis::ChassisConfig chassis_config = {
        .wheels_config = {
            Hardware::DJIMotorConfig{3508, "can0", 4, 0.075},  // 左前
            Hardware::DJIMotorConfig{3508, "can0", 1, 0.075},  // 右前
            Hardware::DJIMotorConfig{3508, "can0", 2, 0.075},  // 右后
            Hardware::DJIMotorConfig{3508, "can0", 3, 0.075},  // 左后
        },
        .chassis_follow_gimbal_pid_config = {
            .kp =           Bubin::follow_kp,
            .ki =           Bubin::follow_ki,
            .kd =           Bubin::follow_kd,
            .max_out =      Bubin::follow_max_out,
            .max_iout =     Bubin::follow_max_iout,
        },
        .wheel_speed_pid_config = {
            .kp =           Bubin::chassis_kp,
            .ki =           Bubin::chassis_ki,
            .kd =           0.0f,
            .max_out =      Bubin::chassis_current_limit,
            .max_iout =     Bubin::chassis_integral_limit,
        },
        .ControlTime = 2,
        .follow_dir = -1,
        .lateral_sign = Bubin::chassis_lateral_sign,
        .max_wheel_mps = Bubin::max_wheel_mps,
        .accel_mps2 = Bubin::accel_mps2,
        .turn_rate_deg_s = Bubin::yaw_rc_speed_deg_s,
        .yaw_rate_per_mps = Bubin::yaw_rate_per_mps,
        .follow_kp = Bubin::follow_kp,
        .follow_ki = Bubin::follow_ki,
        .follow_kd = Bubin::follow_kd,
        .follow_max_out = Bubin::follow_max_out,
        .follow_max_iout = Bubin::follow_max_iout,
        .bubin_mode = true,
    };

    const Gimbal::GimbalConfig gimbal_config = {
        .imu_serial_port = Bubin::dm_imu_port,
        .imu_serial_port_pitch = Bubin::dm_imu_port,
        // 旧字段仅为满足结构体/旧代码编译，CONFIG_BUBIN 下不会使用
        .yaw_motor_config = Hardware::DJIMotorConfig(3508, "can0", 1, 0.075),
        .pitch_motor_config = Hardware::DJIMotorConfig(3508, "can0", 2, 0.075),
        .yaw_rate_pid_config = { 16668.f, 234.f, 200.f, 30000.0f, 15000.0f },
        .pitch_rate_pid_config = { 9073.0f, 283.0f, 0.0f, 30000.0f, 15000.0f },
        .yaw_relative_pid_config = { 10.0f, 0.0f, 0.3f, 10.0f, 0.0f },
        .yaw_absolute_pid_config = { 8.0f, 0.062f, 0.0f, 60.0f, 0.0f },
        .pitch_absolute_pid_config = { 13.45f, 0.0f, 0.0f, 10.0f, 0.0f },
        .gimbal_motor_dir = 1.0f,
        .gimbal_id = 1,
        .ControlTime = 5,
        .YawOffSet = 0,
        .yaw_command_header = 0xA0,
        .shoot_config = {
            .left_friction_motor_config = Hardware::DJIMotorConfig{3508, "can1", 1, 0.075},
            .right_friction_motor_config = Hardware::DJIMotorConfig{3508, "can1", 3, 0.075},
            // bubin 用 DM4310 拨弹，这个旧触发器字段只为编译占位
            .trigger_motor_config = Hardware::DJIMotorConfig{2006, "can1", 1, 0.075},
            .friction_speed_pid_config = {
                Bubin::friction_kp, Bubin::friction_ki, 0.0f,
                Bubin::friction_max_out, Bubin::friction_max_i,
            },
            .trigger_speed_pid_config = { 5000.0f, 2.0f, 0.0f, 10000.0f, 9000.0f },
            .gimbal_id = 1,
            .dm_trigger_motor_config = Hardware::DMMotorConfig::velocity(
                Hardware::DMMotorType::DM4310, "can1", 6, 0x16),
        },
        .header = 0x6A,
        .auto_aim_ip = "",
        .auto_aim_port = 0,
        .bubin_neck_motor_config = Hardware::DMMotorConfig(
            Hardware::DMMotorType::DM4340, "can1", 2, 0x12, 0.0f, 1.5f),
        .bubin_head_motor_config = Hardware::DMMotorConfig(
            Hardware::DMMotorType::DM4310, "can1", 5, 0x15, 0.0f, 1.5f),
        .bubin_yaw_motor_config = Hardware::DMMotorConfig(
            Hardware::DMMotorType::DM4310, "can0", 7, 0x17, 0.0f, Bubin::yaw_motor_kd),
    };

    // ---- 旧框架共享文件需要的兼容常量（CONFIG_BUBIN 下旧逻辑不参与控制）----
    const typename Pid::PidConfig GIMBAL_9025_YAW_ABSOLUTE_PID_CONFIG{
        8.0f, 0.0f, 10.0f, 15.0f, 5.0f,
    };
    const typename Pid::PidConfig GIMBAL_9025_YAW_RELATIVE_PID_CONFIG{
        3.6f, 0.0f, 8.0f, 15.0f, 0.0f,
    };
    constexpr fp32 GIMBAL_INIT_YAW_SPEED = 0.005f;
    constexpr fp32 GIMBAL_INIT_PITCH_SPEED = 0.004f;
    constexpr fp32 CHASSIS_MOTOR_RPM_TO_VECTOR_SEN = 0.000415809748903494517209f;
    constexpr fp32 SHOOT_MOTOR_RPM_TO_SPEED = 0.00290888208665721596153948461415f;
    constexpr fp32 M6020_ECD_TO_RAD = 2.f * M_PIf / 8192.f;
    constexpr fp32 M9025_ECD_TO_RAD = 2.f * M_PIf / 65535.f;
    constexpr fp32 RPM_TO_RAD_S = 2.f * M_PIf / 60.f;
    constexpr fp32 CHASSIS_CONTROL_FREQUENCE = 500.0f;
    constexpr fp32 GIMBAL3_YAW_OFFSET_ECD = 52504;
    constexpr uint32_t GIMBAL_INIT_STOP_TIME = 2000;
    constexpr fp32 GIMBAL_INIT_EXP = 0.1f;
    constexpr fp32 FRICTION_MAX_SPEED = 2.5f;
    constexpr fp32 FRICTION_ADD_SPEED = 1.0f;
    constexpr fp32 CONTINUE_TRIGGER_SPEED = 6.f;
    constexpr uint32_t CHASSIS_CONTROL_TIME = 2;
    constexpr uint32_t GIMBAL_CONTROL_TIME = 5;
    constexpr uint32_t SHOOT_CONTROL_TIME = 5;
    constexpr uint32_t DEFAULT_OFFLINE_TIME = 200;
}  // namespace Config
