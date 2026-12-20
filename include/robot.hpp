#ifndef __ROBOT__
#define __ROBOT__
#include <mutex>
#include <string>

#include "types.hpp"
#include "bubin_safety.hpp"
#include "chassis/wheel_bench.hpp"
#include "gimbal/yaw_sweep.hpp"
#include "gimbal/yaw_cascade.hpp"

namespace Robot
{
    // robot set header = 0xEA;
    struct Robot_set
    {
        uint8_t header;
        /** chassis_control **/
        fp32 vx_set = 0.f;
        fp32 vy_set = 0.f;
        fp32 wz_set = 0.f;
        bool spin_state = false;

        /** gimbal_control **/
        fp32 gimbal1_yaw_set = 0.f;
        fp32 gimbal1_yaw_offset = 0.f;
        fp32 gimbal1_pitch_set = 0.f;

        fp32 gimbal2_yaw_set = 0.f;
        fp32 gimbal2_yaw_offset = 0.f;
        fp32 gimbal2_pitch_set = 0.f;

        fp32 gimbal3_yaw_set = 0.f;
        fp32 gimbal3_yaw_offset = 0.f;
        fp32 gimbal3_pitch_set = 0.f;

        /** shoot_control **/
        bool friction_open = false;
        bool friction_real_state =
            false;  // friction's real state (motor linear speed < 0.5 ? false : true)
        bool fric_led_open = false;
        bool cv_fire = false;
        int shoot_open = 0;

        /** other **/
        fp32 gimbalT_1_yaw_set = 0.f;
        fp32 gimbalT_1_pitch_set = 0.f;
        fp32 gimbalT_1_yaw_reletive = 0.f;

        // only sentry needs gimbalT_2
        fp32 gimbalT_2_yaw_set = 0.f;
        fp32 gimbalT_2_pitch_set = 0.f;
        fp32 gimbalT_2_yaw_reletive = 0.f;

        fp32 gimbal_sentry_yaw_set = 0.f;
        fp32 gimbal_sentry_yaw = 0.f;
        fp32 gimbal_sentry_yaw_reletive = 0.f;

        fp32 aimx;
        fp32 aimy;
        fp32 aimz;
        bool is_aiming = false;
        uint8_t inited = 0;

        uint8_t sentry_follow_gimbal = 0;

        bool auto_aim_status = false;

        Types::ROBOT_MODE mode = Types::ROBOT_MODE::ROBOT_NO_FORCE;
        Types::ROBOT_MODE last_mode = Types::ROBOT_MODE::ROBOT_NO_FORCE;

        Types::ReceivePacket_Super_Cap super_cap_info;
        Types::Referee_info referee_info;
        // 最近一次接收到电容/裁判数据的单调时钟时间戳（毫秒）
        uint64_t super_cap_last_rx_ms = 0;
        uint64_t referee_last_rx_ms = 0;

        /** CONFIG_BUBIN 新步兵整机共享状态 **/
        using Bubin_rc_snapshot = BubinSafety::RcSnapshot;
        Bubin_rc_snapshot bubin_rc{};
        std::mutex bubin_mtx;
        bool bubin_armed = false;
        bool bubin_homing = false;
        bool bubin_drive = false;         // 底盘允许输出
        bool bubin_shoot_allowed = false; // 拨弹允许使能（武装且不在归位）
        bool bubin_fire = false;          // S1 高位：摩擦轮+拨弹同时转
        bool bubin_friction_ready = false; // 本次射击摩擦轮已达到目标速度，拨弹允许启动
        bool bubin_chassis_ok = false;    // 4 个底盘轮反馈正常
        bool bubin_friction_ok = false;   // 2 个摩擦轮反馈正常
        bool bubin_fault = false;
        std::string bubin_fault_reason;
        float bubin_chassis_tgt[4] = {};
        float bubin_chassis_meas[4] = {};
        int16_t bubin_chassis_cur[4] = {};
        Chassis::WheelBench wheel_bench{};
        Gimbal::BubinYaw::Sweep yaw_sweep{};
        Gimbal::BubinYaw::Cascade yaw_cascade{};
        int16_t wheel_feedback[4] = {}, wheel_rpm[4] = {};
        int wheel_temp[4] = {};
        float wheel_p[4] = {}, wheel_i[4] = {};
        float bubin_fric_meas[2] = {};
        int16_t bubin_fric_cur[2] = {};
        int bubin_fric_temp[2] = {};
        float bubin_trigger_target = 0.f;
        float bubin_trigger_vel = 0.f;
        float bubin_trigger_torque = 0.f;
        int bubin_trigger_status = 0;
        int bubin_trigger_temp_mos = 0;
        int bubin_trigger_temp_rot = 0;
        int bubin_trigger_jam_state = 0;   // 0 正常前进，1 反转脱困，2 恢复等待
        int bubin_trigger_jam_retries = 0; // 本轮射击连续脱困次数

        // GUI/实机在线调参参数（默认值在 Robot_ctrl 中按 config_bubin 初始化）
        struct Bubin_tune {
            float chassis_kp = 15000.0f;
            float chassis_ki = 10.0f;
            float chassis_max_out = 14000.0f;
            float chassis_max_iout = 2000.0f;
            float chassis_accel_mps2 = 2.5f;
            float chassis_max_wheel_mps = 0.85f;
            // B-mode follow, with legacy I/D units at 2 ms.
            float follow_kp = 1.2f;
            float follow_ki = .0004f;
            float follow_kd = 25.f;
            float follow_rate_ff = 1.0f;
            float follow_max_out = 6.0f;
            float follow_max_iout = .04f;

            float head_pos_kp = 35.0f;
            float head_ki = 20.0f;
            float head_imu_kp = 5.0f;
            float head_imu_max_deg_s = 50.0f;
            float head_max_torque_nm = 5.0f;
            float head_jog_speed_deg_s = 230.0f;
            float head_accel_deg_s2 = 4000.0f;
            float head_decel_deg_s2 = 5000.0f;
            float head_damp_nm_s_per_rad = 0.5f;

            float neck_pos_kp = 50.0f;
            float neck_ki = 80.0f;
            float neck_max_torque_nm = 5.0f;
            float neck_speed_deg_s = 300.0f;
            float neck_accel_deg_s2 = 400.0f;
            float neck_down_speed_deg_s = 300.0f;
            float neck_down_accel_deg_s2 = 400.0f;
            float neck_bottom_zone_deg = 20.0f;
            float neck_damp_nm_s_per_rad = 0.0f;
            float neck_head_ff = 1.0f;
            float neck_vel_ff = 0.85f;
            float neck_gravity_scale = 1.0f;
            float neck_accel_ff = 0.025f;
            float neck_friction_ff = 0.25f;
            float head_vel_ff = 1.0f;
            float head_gravity_scale = 1.0f;
            float head_accel_ff = 0.002f;
            float head_friction_ff = 0.05f;
            float head_trigger_ff = 0.0f;
            float head_neck_accel_ff = -0.003f;
            float neck_hold_kp_nm_per_deg = 0.5f;
            float neck_hold_trim_max_nm = 0.8f;
            float neck_default_gravity_nm = 2.45f;

            float yaw_pos_kp = 20.0f;
            float yaw_angle_kp = 4.5f, yaw_angle_ki = .2f, yaw_angle_kd = .1f;
            float yaw_rate_kp = 1.5f, yaw_rate_ki = .6f, yaw_rate_kd = .004f;
            float yaw_rate_limit = 420.f, yaw_tau_limit = 10.f;
            float yaw_ki = 0.0f;
            float yaw_max_torque_nm = 10.f;
            float yaw_speed_deg_s = 200.0f;
            float yaw_accel_deg_s2 = 350.0f;
            float yaw_rel_kp = 12.0f;
            float yaw_rel_damp = 0.0f;
            float yaw_rel_limit_nm = 1.2f;
            float yaw_damp_nm_s_per_rad = 0.7f;
            float yaw_rate_ff = 0.6f;
            float yaw_ch0_sign = -1.0f;

            float friction_speed_rad_s = 25.0f;
            float friction_ready_ratio = 0.95f;
            float trigger_speed_rad_s = 10.0f;
            float trigger_jam_speed_rad_s = 1.0f;
            float trigger_jam_torque_nm = 3.0f;
            float trigger_jam_detect_s = 0.15f;
            float trigger_jam_back_speed_rad_s = 4.0f;
            float trigger_jam_back_time_s = 0.15f;
        };
        Bubin_tune bubin_tune{};

        // 在线示波器/GUI 遥测快照
        int bubin_state = 0;       // 0 locked, 1 drive, 2 hold
        int bubin_neck_state = 0;  // 0 free,1 approach,2 hold,3 release
        int bubin_homing_step = 0; // 0 idle,1 raise,2 yaw_zero
        char bubin_mode = 'A';
        bool bubin_rc_ok = false;
        float bubin_rc_ch[5] = {};
        int bubin_rc_s1 = 0;
        int bubin_rc_s2 = 0;

        float bubin_neck_actual_deg = 0.0f;
        float bubin_neck_target_deg = 0.0f;
        float bubin_neck_cmd_deg = 0.0f;
        float bubin_neck_torque = 0.0f;
        int bubin_neck_status = 0;
        float bubin_head_actual_deg = 0.0f;
        float bubin_head_target_deg = 0.0f;
        float bubin_head_cmd_deg = 0.0f;
        float bubin_head_torque = 0.0f;
        float neck_plan_deg_s = 0.f, head_plan_deg_s = 0.f;
        float pitch_plan_deg_s = 0.f, head_mit_vel_deg_s = 0.f;
        float neck_velocity_deg_s = 0.f, head_velocity_deg_s = 0.f;
        float neck_tff_nm = 0.f, head_tff_nm = 0.f;
        float neck_tau_est_nm = 0.f, head_tau_est_nm = 0.f;
        int bubin_head_status = 0;
        float bubin_yaw_actual_deg = 0.0f;
        float bubin_yaw_rel_deg = 0.0f;
        float bubin_yaw_target_deg = 0.0f;
        float bubin_yaw_cmd_deg = 0.0f;
        float bubin_yaw_torque = 0.0f;
        int bubin_yaw_status = 0;
        float bubin_yaw_world_deg = 0.0f;
        float bubin_yaw_world_target_deg = 0.0f;
        bool bubin_yaw_world_control = false;
        float yaw_velocity_deg_s = 0, yaw_world_rate_deg_s = 0, yaw_target_rate_deg_s = 0;
        float yaw_tff_nm = 0, yaw_error_deg = 0, yaw_integral_nm = 0;
        bool rearm_blocked = false;
        int lock_count = 0;
        std::string last_lock_reason;
        float lock_yaw_velocity_deg_s = 0;
        float lock_yaw_trip_deg_s = 0, lock_yaw_world_deg_s = 0;
        float lock_yaw_pred_deg_s = 0, lock_yaw_diff_deg_s = 0;
        bool lock_yaw_diff_valid = false;
        bool bubin_imu_ok = false;
        float bubin_imu_pitch_deg = 0.0f;
        float bubin_imu_pitch_filt_deg = 0.0f;
        float bubin_imu_pitch_rate_deg_s = 0.0f;
        float bubin_imu_roll_deg = 0.0f;
        float bubin_imu_yaw_deg = 0.0f;
        float bubin_gravity_hold_nm = 0.0f;
        float bubin_preload_nm = 0.0f;
        float bubin_neck_hold_trim_nm = 0.0f;
        bool bubin_neck_frozen = false;
        bool bubin_level_paused = false;
        float bubin_follow_rel_deg = 0.0f;
        float bubin_follow_w_mps = 0.0f;
        float follow_rotor_rad_s = 0, follow_ff_mps = 0;
        float yaw_world_raw_deg_s = 0, yaw_rate_ff_nm = 0;

        void set_mode(Types::ROBOT_MODE set_mode) {
            this->last_mode = this->mode;
            this->mode = set_mode;
        }

        bool mode_changed() {
            if (this->last_mode != this->mode) {
                this->last_mode = this->mode;
                return true;
            }
            return false;
        }

        void sync_head() {
        }
    };

    // send gimbal package header = 0x5A;
    struct ReceiveGimbalPacket
    {
        /*      自瞄部分     */
        uint8_t header;
        bool tracking : 1;
        uint8_t id : 3;
        uint8_t armors_num : 3;
        uint8_t reserved : 1;
        int16_t sd_yaw;
        int16_t sd_pitch;
        int16_t sd_vx;
        int16_t sd_vy;
        uint8_t sd_a;
        uint8_t sd_b;
        int8_t sd_mx;
        int8_t sd_my;
        uint8_t sd_x;
        uint8_t sd_y;
        uint8_t sd_ltb;
        uint8_t sd_rtb;
        float x;
        float y;
        float z;
        float yaw;
        float vx;
        float vy;
        float vz;
        float v_yaw;
        float r1;
        float r2;
        float dz;
        /*  决策部分   */

    } __attribute__((packed));

    struct SendGimbalPacket
    {
        uint8_t header = 0x5A;
        uint8_t detect_color : 1;  // 0-red 1-blue
        bool reset_tracker : 1;
        uint8_t reserved : 6;
        float roll;
        float pitch;
        float yaw;
        float aim_x;
        float aim_y;
        float aim_z;
        uint16_t checksum = 0;
    } __attribute__((packed));

    // send twist package heaedr = 0x6A;
    struct Auto_aim_control
    {
        uint8_t header;
        float yaw_set;
        float pitch_set;
        bool fire;

        Types::ROBOT_MODE mode = Types::ROBOT_MODE::ROBOT_NO_FORCE;
    } __attribute__((packed));

    struct SendAutoAimInfo
    {
        uint8_t header;
        float yaw;
        float pitch;
        float roll;
        bool red;
    } __attribute__((packed));

    struct SendVisionControl
    {
        uint8_t header = 0xA6;
        float roll;
        float pitch;
        float yaw;
    } __attribute__((packed));

    struct ReceiveNavigationInfo
    {
        uint8_t header;
        float vx;
        float vy;
    } __attribute__((packed));

    struct SendNavigationInfo
    {
        uint8_t header;
        float yaw;
        float pitch;
        float hp;
        bool start;
    } __attribute__((packed));

}  // namespace Robot

#endif
