#pragma once

#include <fstream>
#include <memory>

#include "device/M9025.hpp"
#include "device/imu.hpp"
#include "dji_motor.hpp"
#include "dm_motor.hpp"
#include "gimbal/gimbal_config.hpp"
#ifdef CONFIG_BUBIN
#include "gimbal/bubin_pitch.hpp"
#include "gimbal/bubin_csv.hpp"
#include "gimbal/bubin_yaw.hpp"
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

#ifdef CONFIG_BUBIN
        // ---- 新步兵 bubin：颈部 4340 / 头部 4310 / yaw 4310 + DM-IMU-L1 ----
        Hardware::DMMotor neck_motor;
        Hardware::DMMotor head_motor;
        Hardware::DMMotor yaw_motor;
        Device::IMU imu;
        Device::IMU::Sample sample{};
        Shoot::Shoot shoot;

        enum class BubinState { Locked, Drive, Hold };
        enum class NeckState { Free, Approach, Hold, Release };
        enum class HomingStep { Idle, Raise, YawZero };

        BubinState bubin_state = BubinState::Locked;
        NeckState neck_state = NeckState::Free;
        HomingStep homing_step = HomingStep::Idle;
        bool armed = false;
        bool homing = false;
        bool gyro_bias_ready = false;
        int gyro_bias_n = 0;
        float gyro_bias_sum[3] = {0.f, 0.f, 0.f};
        float gyro_bias[3] = {0.f, 0.f, 0.f};
        BubinYaw::WorldRate yaw_rate_sensor;
        float pitch_filt_rad = 0.f;
        bool pitch_filt_valid = false;
        float pitch_rate_deg_s = 0.f;
        float static_dwell_s = 0.f;
        float static_cooldown_s = 0.f;
        float fire_quiet_s = 0.f; // 发射中及结束后 2s：禁止静止对齐、屏蔽 raw 四元数 suspend
        float pitch_rate_hist[9] = {}; // 发射窗口用 45ms 滑动平均滤掉 ~22Hz 振动
        int pitch_rate_hist_n = 0;
        int pitch_rate_hist_i = 0;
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
        BubinSafety::NeutralHold neutral_hold;
        double enable_deadline_s = -1.0;
        double now_s = 0.0;
        double last_show_s = -1e9;
        double last_log_s = -1e9;
        double last_csv_s = -1e9;
        BubinCsv csv_log;
        double log_t0_s = 0.0;

        char mode = 'A';
        bool neck_frozen = false;
        bool level_paused = false;
        float neck_cmd_deg = 0.f;
        float neck_target_deg = 0.f;
        BubinPitch::NeckGuard neck_guard;
        BubinPitch::NeckRamp neck_ramp;
        bool neck_recovering = false;
        float neck_tff_log = 0.f, head_tff_log = 0.f;
        float neck_plan_deg_s = 0.f, head_plan_deg_s = 0.f;
        float neck_mit_vel_rad_s = 0.f, head_mit_vel_rad_s = 0.f;
        float neck_tau_est_nm = 0.f, head_tau_est_nm = 0.f;
        float neck_model_nm = 0.f, head_model_nm = 0.f;
        float support_blend = 0.f;
        int last_neck_dir = 0;
        bool neck_reversing = false;
        BubinPitch::Dwell approach_wait;
        BubinPitch::RateReference head_ref;
        float prev_neck_actual_deg = 0.f;
        float neck_vel_deg_s = 0.f;
        int neck_key_dir = 0;
        double neck_key_time_s = -1e9;
        float neck_integral = 0.f;
        float neck_baseline_torque = 0.f;
        bool neck_baseline_valid = false;
        float neck_last_gravity_nm = 0.f;   // 最近一次在接近区（未接触）测得的有效重力基准
        bool neck_last_gravity_valid = false;
        float neck_hold_trim_nm = 0.f;      // Hold 有界位置修正力矩（不累积）
        double contact_since_s = -1.0;
        float contact_angle_deg = 0.f;
        float gravity_hold_nm = 0.f;
        float preload_nm = 0.f;
        double release_start_s = 0.0;
        float release_from_preload = 0.f;

        float head_cmd_deg = 0.f;
        float head_target_deg = 0.f;
        float pitch_request_deg_s = 0.f;
        bool pitch_slow = false;
        float head_command_kd = 0.f;
        BubinPitch::Target pitch_target;
        float pitch_target_delta_pending = 0.f; // 来自 yaw 联动命令的头部 pitch 相对变化（°）
        float head_integral = 0.f;

        float yaw_target_deg = 0.f;
        float yaw_cmd_deg = 0.f;
        BubinYaw::Controller yaw_loop;
        BubinYaw::Rearm rearm;
        double yaw_home_start_s = -1, yaw_settled_s = -1;
        float yaw_freeze_deg = 0.f;

        void bubin_tick(float dt);
        [[noreturn]] void bubin_task_run();
        bool bubin_try_arm();
        Robot::Robot_set::Bubin_rc_snapshot bubin_read_rc() const;
        void bubin_apply_controls(float ch0, float ch1, float ch2, float ch3, int s1, int s2, float dt);
        void bubin_homing_step(float dt);
        void bubin_demo_tick(float dt);
        void bubin_lock(const char *reason, float trip_yaw_deg_s = NAN, float trip_limit = 0);
        void bubin_log(const char *fmt, ...);
        void bubin_show();
        void bubin_write_csv();
        void bubin_publish_shared();
        void bubin_publish_telemetry();
        void bubin_reset_bias_accum();
        void bubin_collect_bias();
        void bubin_finish_bias();
        void bubin_update_world_yaw(float dt);
        void bubin_update_pitch_filt(float dt);
        float bubin_yaw_rel_deg() const;
        float bubin_neck_deg() const;
        float bubin_head_deg() const;
        bool bubin_imu_pitch_deg(float &pitch_deg) const;
#else
        uint32_t init_stop_times = 0;

        fp32 yaw_gyro = 0.f;
        fp32 pitch_gyro = 0.f;
        fp32 yaw_relative = 0.f;
        fp32 fake_yaw_abs;

        fp32* yaw_set;
        fp32* another_yaw_set;
        fp32* another_pitch_set;
        fp32* pitch_set;
        fp32* yaw_rela;

        Device::IMU imu_yaw;
        Device::IMU imu_pitch;

        GimbalYawMotor yaw_motor;
        Hardware::DJIMotor pitch_motor;

        ControllerList yaw_relative_pid;
        ControllerList yaw_absolute_pid;
        ControllerList pitch_absolute_pid;

        Shoot::Shoot shoot;

        std::chrono::_V2::steady_clock::time_point receive_auto_aim;
#endif
    };

}  // namespace Gimbal
