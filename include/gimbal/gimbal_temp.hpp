#pragma once

#include <fstream>
#include <memory>

#include "device/M9025.hpp"
#include "device/imu.hpp"
#include "dji_motor.hpp"
#include "dm_motor.hpp"
#include "gimbal/gimbal_config.hpp"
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
        float gyro_wz_filt = 0.f;
        bool gyro_wz_filt_valid = false;
        float yaw_world_deg = 0.f;
        bool yaw_world_valid = false;
        double centered_since_s = -1.0;
        double enable_deadline_s = -1.0;
        double now_s = 0.0;
        double last_show_s = -1e9;
        double last_log_s = -1e9;
        double last_csv_s = -1e9;
        std::ofstream bubin_csv;
        double log_t0_s = 0.0;

        char mode = 'A';
        bool neck_frozen = false;
        bool prev_hold = false;
        bool level_paused = false;
        float neck_cmd_deg = 0.f;
        float neck_target_deg = 0.f;
        float neck_lo_deg = -134.0f;
        float prev_neck_cmd_deg = 0.f;
        float neck_vel_deg_s = 0.f;
        int neck_key_dir = 0;
        double neck_key_time_s = -1e9;
        float neck_integral = 0.f;
        float neck_baseline_torque = 0.f;
        bool neck_baseline_valid = false;
        double contact_since_s = -1.0;
        float contact_angle_deg = 0.f;
        float gravity_hold_nm = 0.f;
        float preload_nm = 0.f;
        double release_start_s = 0.0;
        float release_from_preload = 0.f;

        float head_cmd_deg = 0.f;
        float head_target_deg = 0.f;
        float head_vel_deg_s = 0.f;
        int head_key_dir = 0;
        double head_key_time_s = -1e9;
        float head_jog_speed_deg_s = 60.0f;
        float head_integral = 0.f;
        float pitch_target_rad = 0.f;

        float yaw_target_deg = 0.f;
        float yaw_cmd_deg = 0.f;
        float yaw_vel_deg_s = 0.f;
        int yaw_key_dir = 0;
        double yaw_key_time_s = -1e9;
        float yaw_integral = 0.f;
        bool yaw_external = true;
        bool yaw_freeze = false;
        float yaw_freeze_deg = 0.f;

        void bubin_tick(float dt);
        [[noreturn]] void bubin_task_run();
        bool bubin_try_arm();
        void bubin_update_rc(float &ch0, float &ch1, float &ch2, float &ch3,
                             int &s1, int &s2, bool &rc_ok);
        void bubin_apply_controls(float ch0, float ch1, float ch2, float ch3, int s1, int s2, float dt);
        void bubin_homing_step(float dt);
        void bubin_demo_tick(float dt);
        void bubin_lock(const char *reason);
        void bubin_log(const char *fmt, ...);
        void bubin_show();
        void bubin_write_csv();
        void bubin_publish_shared();
        void bubin_reset_bias_accum();
        void bubin_collect_bias();
        void bubin_finish_bias();
        float bubin_guard_head_delta(float delta_deg) const;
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
