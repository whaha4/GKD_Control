#pragma once

#include <array>
#include <chrono>
#include <fstream>
#include <memory>
#include <optional>

#include "device/M9025.hpp"
#include "device/imu.hpp"
#include "dji_motor.hpp"
#include "dm_motor.hpp"
#include "gimbal/gimbal_config.hpp"
#ifdef CONFIG_INFANTRY_TUNNEL
#include "gimbal/infantry_tunnel_pitch.hpp"
#ifndef GKD_MATCH
#include "gimbal/infantry_tunnel_csv.hpp"
#endif
#include "gimbal/infantry_tunnel_yaw.hpp"
#endif
#include "robot.hpp"
#include "shoot.hpp"

namespace Gimbal
{
#ifdef CONFIG_INFANTRY
    using GimbalYawMotor = Device::M9025;
#else
    using GimbalYawMotor = Hardware::DJIMotor;
#endif

    class GimbalT
    {
       public:
        explicit GimbalT(const GimbalConfig& config);
        ~GimbalT() = default;
        void init(const std::shared_ptr<Robot::Robot_set>& robot);
        void init_task();
        [[noreturn]] void task();
        void update_data();

       public:
        std::shared_ptr<Robot::Robot_set> robot_set;
        GimbalConfig config;
        fp32* yaw_set = nullptr;
        fp32* pitch_set = nullptr;
        fp32* yaw_rela = nullptr;
        fp32 yaw_gyro = 0.f;
#ifndef CONFIG_INFANTRY_TUNNEL
        std::chrono::steady_clock::time_point receive_auto_aim{};
#endif

#ifdef CONFIG_INFANTRY_TUNNEL
        // ---- 过洞步兵 infantry_tunnel：颈部 4340 / 头部 4310 / yaw 4310 + DM-IMU-L1 ----
        Hardware::DMMotor neck_motor;
        Hardware::DMMotor head_motor;
        Hardware::DMMotor yaw_motor;
        Device::IMU imu;
        Device::IMU::Sample sample{};

        enum class InfantryTunnelState { Locked, Drive, Hold };
        enum class NeckState { Free, Approach, Hold, Release };
        enum class HomingStep { Idle, Raise, YawZero, Lower };

        InfantryTunnelState infantry_tunnel_state = InfantryTunnelState::Locked;
        NeckState neck_state = NeckState::Free;
        HomingStep homing_step = HomingStep::Idle;
        double park_deadline_s = -1.;
        double homing_pause_since = -1.;
        InfantryTunnelPitch::Dwell bottom_dwell;
        bool armed = false;
        bool homing = false;
        bool gyro_bias_ready = false;
        int gyro_bias_n = 0;
        float gyro_bias_sum[3] = {0.f, 0.f, 0.f};
        float gyro_bias[3] = {0.f, 0.f, 0.f}; // Yaw 世界轴投影使用三轴零偏
        float pitch_bias_y = 0.f, pitch_bias_z = 0.f; // Pitch 在发射窗口内保留原零偏
        InfantryTunnelYaw::WorldRate yaw_rate_sensor;
        std::optional<float> previous_pitch_rad;  // 仅检查相邻读数跳变
        float pitch_rate_deg_s = 0.f;
        float fire_quiet_s = 0.f; // 仅 Pitch 在发射期间和结束后 2s 使用
        std::array<float, 9> pitch_rate_hist{}; // 发射窗口用 45ms 滑动平均滤掉 ~22Hz 振动
        bool pitch_rate_hist_ready = false;
        std::size_t pitch_rate_hist_i = 0;
        float fire_gyro_bias_deg_s = 0.f; // 发射窗口内陀螺慢零偏估计（°/s）
        float fire_enc_pos_rad = 0.f;     // 顶部编码器位置（用于慢速角速度估计，速度反馈太量化）
        float fire_enc_rate_deg_s = 0.f;  // 编码器位置差分低通后的角速度（°/s）
        float fire_still_s = 0.f;         // 发射窗口内编码器确认静止的累计时长（s）
        bool fire_filter_active = false;
        bool static_lp_valid = false;
        float head_vel_lp = 0.f;
        float neck_vel_lp = 0.f;
        float yaw_vel_lp = 0.f;
        float gyro_lp[3] = {0.f, 0.f, 0.f};
        float yaw_world_deg = 0.f;
        bool yaw_world_valid = false;
        float yaw_world_target_deg = 0.f;
        bool yaw_world_control = false;
        InfantryTunnelSafety::NeutralHold neutral_hold;
        double enable_deadline_s = -1.0;
        double now_s = 0.0;
#ifndef GKD_MATCH
        double last_show_s = -1e9;
        int last_sweep_state = -1;
#endif
        unsigned arm_error = 0;
        enum class HeadPosition { Unknown, Up, Down };
        HeadPosition last_position = HeadPosition::Unknown;
        void infantry_tunnel_report_position(HeadPosition position);
#ifndef GKD_MATCH
        double last_csv_s = -1e9;
        InfantryTunnelCsv csv_log;
#endif

        char mode = 'A';
        bool neck_frozen = false;
        bool level_paused = false;
        float neck_cmd_deg = 0.f;
        float neck_target_deg = 0.f;
        InfantryTunnelPitch::Dwell level_dwell;
        float neck_plan_accel = 0.f;  // 仅记录指令速度变化率
        float neck_tff_log = 0.f, head_tff_log = 0.f;
        float neck_plan_deg_s = 0.f, head_plan_deg_s = 0.f;
        float neck_mit_vel_rad_s = 0.f, head_mit_vel_rad_s = 0.f;
        float head_command_kd = 0.f;
        float neck_tau_est_nm = 0.f, head_tau_est_nm = 0.f;
        float neck_model_nm = 0.f, head_model_nm = 0.f;
        float support_blend = 0.f;
        int last_neck_dir = 0;
        bool neck_reversing = false;
        float neck_vel_deg_s = 0.f;
        float neck_rise_vel_lp = 0.f;
        int neck_key_dir = 0;
        float neck_integral = 0.f;
        float neck_baseline_torque = 0.f;
        bool neck_baseline_valid = false;
        float neck_last_gravity_nm = 0.f;   // 最近一次在接近区（未接触）测得的有效重力基准
        bool neck_last_gravity_valid = false;
        double contact_since_s = -1.0;
        float contact_angle_deg = 0.f;
        float gravity_hold_nm = 0.f;
        float preload_nm = 0.f;
        double release_start_s = 0.0;
        float release_from_preload = 0.f;

        float pitch_request_deg_s = 0.f;
        bool pitch_slow = false;
        bool vision_ready = false; // 接收线程只在持有 infantry_tunnel_mtx 时读取
        bool auto_aim_active = false;
        float auto_aim_yaw_deg = 0.f;
        float auto_aim_yaw_ff_deg_s = 0.f;
        float pitch_request_deg = 0.f;
        InfantryTunnelPitch::Target pitch_target;
        float pitch_target_delta_pending = 0.f; // 来自 yaw 联动命令的头部 pitch 相对变化（°）

        float yaw_target_deg = 0.f;
        float yaw_cmd_deg = 0.f;
        InfantryTunnelYaw::Controller yaw_loop;
        InfantryTunnelYaw::Rearm rearm;
        double yaw_settled_s = -1;

        void infantry_tunnel_tick(float state_dt, float dt);
        void infantry_tunnel_control_tick(float dt, const Robot::Robot_set::InfantryTunnel_rc_snapshot &rc);
        void infantry_tunnel_yaw_tick(float dt, const Robot::Robot_set::InfantryTunnel_rc_snapshot &rc,
                            const Robot::Robot_set::InfantryTunnel_tune *bench_tune = nullptr);
        bool infantry_tunnel_try_arm();
        Robot::Robot_set::InfantryTunnel_rc_snapshot infantry_tunnel_read_rc() const;
        void infantry_tunnel_apply_controls(float ch0, float ch1, int s1, int s2, float dt,
                                  const Robot::Robot_set::InfantryTunnel_tune &tune);
        void infantry_tunnel_update_auto_aim(bool is_mode_b_ready);
        void infantry_tunnel_homing_step(float dt);
        void infantry_tunnel_park();
        void infantry_tunnel_pitch_tick(float dt, const Robot::Robot_set::InfantryTunnel_tune &tune);
        void infantry_tunnel_lock(const char *reason, float trip_yaw_deg_s = NAN, float trip_limit = 0);
#ifndef GKD_MATCH
        void infantry_tunnel_show();
        void infantry_tunnel_write_csv();
#endif
        void infantry_tunnel_publish_shared();
#ifndef GKD_MATCH
        void infantry_tunnel_publish_telemetry();
#endif
        void infantry_tunnel_reset_bias_accum();
        void infantry_tunnel_collect_bias();
        void infantry_tunnel_finish_bias();
        void infantry_tunnel_update_world_yaw(float dt);
        void infantry_tunnel_update_pitch_rate(float dt);
        float infantry_tunnel_yaw_rel_deg(float position_rad) const;
        float infantry_tunnel_neck_deg() const;
        bool infantry_tunnel_imu_pitch_deg(float &pitch_deg) const;
#else
        uint32_t init_stop_times = 0;

        fp32 pitch_gyro = 0.f;
        fp32 yaw_relative = 0.f;
        fp32 fake_yaw_abs;

        fp32* another_yaw_set;
        fp32* another_pitch_set;

        Device::IMU imu_yaw;
        Device::IMU imu_pitch;

        GimbalYawMotor yaw_motor;
        Hardware::DJIMotor pitch_motor;

        ControllerList yaw_relative_pid;
        ControllerList yaw_absolute_pid;
        ControllerList pitch_absolute_pid;
#endif
        Shoot::Shoot shoot;
    };

}  // namespace Gimbal
