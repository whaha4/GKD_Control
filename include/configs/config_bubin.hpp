#pragma once

#include <chrono>
#include <cmath>
#include <cstdint>
#include <string>
#include <tuple>
#include <vector>

#include "bubin_safety.hpp"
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

        // 自瞄回传己方颜色，true 红方，false 蓝方（Bubin 暂未接裁判系统）。
        inline constexpr bool auto_aim_red = true;

        // ---- 遥控 ----
        inline constexpr int rc_deadband = 35;
        inline constexpr uint64_t rc_timeout_ms = 100;
        inline constexpr uint64_t neutral_hold_ms = 400;
        inline constexpr float gyro_calib_max_rad_s = 0.15f; // 零偏标定时跳过明显运动的采样

        // ---- 底盘 ----
        inline constexpr float chassis_rpm_to_mps =
            6.28318530718f * 0.075f / (60.0f * 19.0f);
        inline constexpr float max_wheel_mps = 0.70f;  // 平移上限
        // 原地跟随约 270 (°/s)/(m/s)，200°/s 需约 0.74 m/s，留出纠偏余量。
        inline constexpr float follow_wheel_limit_mps = 0.85f;
        inline constexpr float accel_mps2 = 2.5f;
        inline constexpr float chassis_kp = 15000.0f;
        inline constexpr float chassis_ki = 10.0f;
        inline constexpr float chassis_current_limit = 14000.0f;
        inline constexpr float chassis_integral_limit = 2000.0f;
        inline constexpr float chassis_lateral_sign = -1.0f;
        inline constexpr float yaw_rate_per_mps = 7.2f;
        inline constexpr float yaw_ch0_sign = -1.0f;
        inline constexpr float yaw_rc_speed_deg_s = 120.0f;
        // B 模式：相对角 PD 跟随，D 沿用 2 ms 标称周期的参数单位。
        inline constexpr float follow_kp = 1.2f;
        inline constexpr float follow_ki = 0.f;
        inline constexpr float follow_kd = 25.f;    // 等效速度系数 0.05
        inline constexpr float follow_max_out = 6.0f;
        inline constexpr float follow_max_iout = 0.f;
        inline constexpr uint32_t chassis_feedback_timeout_ms = 40;

        // ---- 颈部/头部/yaw（角度均为度）----
        inline constexpr float neck_min_deg = -134.0f;
        inline constexpr float neck_max_deg = -68.71f;
        inline constexpr float pitch_level_tol_deg = 3.0f;
        inline constexpr float pitch_settle_s = 0.20f;  // 持续回平后才卸预紧
        inline constexpr float neck_ki = 80.0f;
        inline constexpr float neck_speed_deg_s = 120.0f;
        inline constexpr float neck_accel_deg_s2 = 1400.0f;
        // 小 Pitch：A 模式 IMU 回平，B 模式保持 4310 编码器角度。PI 输出为 °/s。
        // 颈部到顶预紧时，静止实测 4310 编码角 + IMU 原始 Pitch。抬头时编码角减小。
        inline constexpr float head_zero_deg = 141.58f;
        inline constexpr float head_min_deg = head_zero_deg - 15.f;
        inline constexpr float head_max_deg = head_zero_deg + 15.f;
        inline constexpr float head_jog_speed_deg_s = 230.f;
        inline constexpr float head_velocity_ff = .5f;  // 仅缩放摇杆速度前馈，目标角仍按原速累加
        inline constexpr float head_motor_kd = 1.5f;
        inline constexpr float head_pos_kp = 30.f;
        inline constexpr float head_pos_ki = 10.f; // 1/s²，设为 0 关闭保持与回平积分
        inline constexpr float head_pos_i_max_deg_s = 36.f; // 默认 Kd 下约 0.94 N·m
        inline constexpr float head_filtered_speed_deg_s = 60.f;
        // 头部 IMU pitch 互补滤波：陀螺积分快速跟随 + 四元数 pitch 慢速回正，
        // 抑制行驶加减速时 DM IMU 四元数姿态估计的加速度干扰。
        inline constexpr float pitch_comp_tau_s = 2.5f;
        inline constexpr float neck_head_ff = 1.0f;
        inline constexpr float neck_gravity_scale = 1.0f;
        inline constexpr float head_gravity_scale = 1.0f;
        inline constexpr float pitch_sign = -1.0f;

        inline constexpr float neck_slow_zone_deg = neck_max_deg - 5.5f;
        inline constexpr float contact_window_low_deg = neck_max_deg - 4.0f;
        inline constexpr float contact_window_high_deg = neck_max_deg + 3.0f;
        inline constexpr float neck_approach_target_deg = contact_window_high_deg;
        inline constexpr float neck_recovery_deg_s = 12.0f;  // 下限外恢复
        inline constexpr float neck_approach_entry_deg_s = 18.0f; // 实测入段门槛
        inline constexpr float neck_approach_deg_s = 14.0f; // 接近段规划速度，实际触顶速度受负载和延迟影响
        static_assert(neck_slow_zone_deg < contact_window_low_deg &&
                      neck_approach_deg_s <= neck_approach_entry_deg_s);
        inline constexpr float contact_cap_margin_nm = 0.25f; // 顶位探触与确认限力，留出反馈余量
        inline constexpr float contact_vel_deg_s = 1.5f;
        inline constexpr float contact_torque_margin_nm = 0.5f;
        inline constexpr float contact_confirm_s = 0.20f;
        inline constexpr float preload_torque_nm = 0.65f;
        inline constexpr float release_time_s = 0.30f;
        inline constexpr float neck_max_torque_nm = 5.0f;
        inline constexpr float neck_pos_kp = 50.0f;   // N·m/rad
        inline constexpr float neck_default_gravity_nm = 2.45f;  // 没有有效基准时的保守重力力矩

        inline constexpr float yaw_zero_deg = -17.781f;
        // can0 ID7 DM4310. B 模式世界角跟踪；松杆后立即停止推进世界目标。
        inline constexpr float yaw_accel_deg_s2 = 5000.0f;
        // B 模式世界角 PID → 世界角速度 PID → ID7 MIT 纯力矩。
        inline constexpr float yaw_angle_kp = 4.5f; // (deg/s) / deg
        inline constexpr float yaw_angle_ki = .2f; // (deg/s) / (deg·s)
        inline constexpr float yaw_angle_kd = .2f; // (deg/s) / (deg/s)
        inline constexpr float yaw_rate_kp = 1.5f;  // Nm / (rad/s)
        inline constexpr float yaw_rate_ki = .6f;   // Nm / rad
        inline constexpr float yaw_rate_kd = .008f; // Nm / (rad/s²)
        inline constexpr float yaw_rate_limit = 420.f; // B 模式世界角速度指令上限，deg/s
        inline constexpr float yaw_tau_limit = Hardware::DMProtocol::kDM4310.tmax; // 普通 B 模式串级限矩，N·m
        inline constexpr float yaw_max_torque_nm = Hardware::DMProtocol::kDM4310.tmax;
        // 归零使用多圈相对角 PD 和 MIT 阻尼，A 模式使用相对角串级。
        inline constexpr float yaw_home_speed_deg_s = 120.0f;
        inline constexpr float yaw_home_limit_nm = 5.0f; // 仅归零时的 MIT 前馈力矩上限
        inline constexpr float yaw_rel_speed_deg_s = 30.0f; // A 模式及归零前保持
        inline constexpr float yaw_home_tolerance_deg = 1.00f; // 仅判断 ID7 归零完成，不移动机械零点
        inline constexpr float yaw_rel_kp = 12.0f;
        inline constexpr float yaw_rel_damp = 0.0f;
        inline constexpr float yaw_rel_limit_nm = 1.2f;
        inline constexpr float yaw_motor_kd = 1.5f;

        // ---- 安全 ----
        static_assert(yaw_tau_limit > 0 && yaw_tau_limit <= yaw_max_torque_nm &&
                      yaw_max_torque_nm == Hardware::DMProtocol::kDM4310.tmax);
        static_assert(head_motor_kd > 0 && head_motor_kd <= Hardware::DMProtocol::kDM4310.kd_max);
        // 拨弹电机使用。
        inline constexpr int temp_limit_c = 80;
        inline constexpr float imu_timeout_s = 0.20f;
        inline constexpr float enable_timeout_s = 0.50f;
        inline constexpr auto yaw_period = std::chrono::milliseconds(1);
        inline constexpr auto pitch_period = std::chrono::milliseconds(5);
        inline constexpr float control_period_s = 0.005f; // Shoot

        // ---- 射击 ----
        inline constexpr float friction_speed_rad_s = 25.0f;
        // 两侧摩擦轮都达到目标速度的该比例后，才启动拨弹；达标后本次开火期间锁存
        inline constexpr float friction_ready_ratio = 0.95f;
        inline constexpr float trigger_speed_rad_s = 10.0f;
        inline constexpr float friction_gear = 3591.0f / 187.0f;
        inline constexpr float friction_kp = 80.0f;
        inline constexpr float friction_ki = 0.6f;
        inline constexpr float friction_max_out = 1500.0f;
        inline constexpr float friction_max_i = 300.0f;
        inline constexpr int friction_temp_limit = 80;
        inline constexpr float trigger_sign = -1.0f;
        inline constexpr float trigger_max_speed = 10.0f;
        inline constexpr float trigger_guard_torque = 11.0f;
        inline constexpr float trigger_timeout_s = 0.10f;
        inline constexpr float trigger_enable_timeout_s = 0.50f;
        // 拨弹卡弹检测与反转脱困：前进时力矩长时间高于阈值即判定卡弹，反转一小段再恢复。
        inline constexpr float trigger_jam_speed_rad_s = 1.0f;      // |速度|高于此值视为恢复正常转动（清零重试计数）
        inline constexpr float trigger_jam_torque_nm = 10.0f;       // |力矩|高于此值视为受阻（判卡只看力矩）
        inline constexpr float trigger_jam_detect_s = 0.15f;        // 受阻持续多久判定卡弹
        inline constexpr float trigger_jam_back_speed_rad_s = 4.0f; // 脱困反转速度（rad/s）
        inline constexpr float trigger_jam_back_time_s = 0.15f;     // 脱困反转时长（s），约 0.6 rad
        inline constexpr float trigger_jam_cooldown_s = 0.10f;      // 反转后恢复前进、暂不判卡的窗口
        inline constexpr float trigger_jam_clear_s = 0.30f;         // 正常转动多久清零重试计数
        inline constexpr int trigger_jam_max_retries = 3;           // 连续脱困次数上限

        // 控制器共用只读配置，离线测试可传入独立参数。
        struct YawParams {
            float yaw_angle_kp = Bubin::yaw_angle_kp;
            float yaw_angle_ki = Bubin::yaw_angle_ki;
            float yaw_angle_kd = Bubin::yaw_angle_kd;
            float yaw_rate_kp = Bubin::yaw_rate_kp;
            float yaw_rate_ki = Bubin::yaw_rate_ki;
            float yaw_rate_kd = Bubin::yaw_rate_kd;
            float yaw_rate_limit = Bubin::yaw_rate_limit;
            float yaw_accel_deg_s2 = Bubin::yaw_accel_deg_s2;
            float yaw_tau_limit = Bubin::yaw_tau_limit;
            float yaw_max_torque_nm = Bubin::yaw_max_torque_nm;
        };
        inline constexpr YawParams yaw_params{};

        struct PitchParams {
            float head_pos_kp = Bubin::head_pos_kp;
            float head_pos_ki = Bubin::head_pos_ki;
            float head_motor_kd = Bubin::head_motor_kd;
            float head_jog_speed_deg_s = Bubin::head_jog_speed_deg_s;
            float neck_pos_kp = Bubin::neck_pos_kp;
            float neck_ki = Bubin::neck_ki;
            float neck_max_torque_nm = Bubin::neck_max_torque_nm;
            float neck_speed_deg_s = Bubin::neck_speed_deg_s;
            float neck_accel_deg_s2 = Bubin::neck_accel_deg_s2;
            float neck_head_ff = Bubin::neck_head_ff;
            float neck_gravity_scale = Bubin::neck_gravity_scale;
            float head_gravity_scale = Bubin::head_gravity_scale;
            float neck_default_gravity_nm = Bubin::neck_default_gravity_nm;
        };
        inline constexpr PitchParams pitch_params{};

        struct FollowParams {
            float follow_kp = Bubin::follow_kp;
            float follow_kd = Bubin::follow_kd;
            float follow_max_out = Bubin::follow_max_out;
            float follow_wheel_limit_mps = Bubin::follow_wheel_limit_mps;
        };
        inline constexpr FollowParams follow_params{};
    }  // namespace Bubin

    using GimbalType = Gimbal::GimbalT;

    const std::vector<std::string> CanInitList = { "can0", "can1" };

    const std::vector<std::string> SocketInitList = { "AUTO_AIM_CONTROL" };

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
        .auto_aim_ip = "127.0.0.1",
        .auto_aim_port = 11453,
        .bubin_neck_motor_config = Hardware::DMMotorConfig(
            Hardware::DMMotorType::DM4340, "can1", 2, 0x12, 0.0f, 1.5f),
        .bubin_head_motor_config = Hardware::DMMotorConfig(
            Hardware::DMMotorType::DM4310, "can1", 5, 0x15, 0.0f, Bubin::head_motor_kd),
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
