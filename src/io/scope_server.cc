#include "io/scope_server.hpp"

#include <arpa/inet.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <array>
#include <cerrno>
#include <cstdlib>
#include <thread>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <cstring>
#include <limits>
#include <mutex>
#include <string>
#include <vector>

#include "configs/config_bubin.hpp"
#include "logger.hpp"

namespace IO
{
    namespace
    {
        struct TuneField
        {
            const char *name;
            size_t offset;
            float min_v;
            float max_v;
        };

        // 无业务上限的参数仍须能安全存入 Bubin_tune 的 float 字段。
        constexpr float kFloatMax = std::numeric_limits<float>::max();
        constexpr float kYawMaxNm = Hardware::DMProtocol::kDM4310.tmax;
        using YawCascade = Gimbal::BubinYaw::Cascade;
        // Gain ranges are software input bounds, not stable operating points.
        // Physical current, torque feedback, wheel and speed trips are separate.
        constexpr TuneField kTuneFields[] = {
            {"chassis_kp", offsetof(Robot::Robot_set::Bubin_tune, chassis_kp), 0.0f, 50000.0f},
            {"chassis_ki", offsetof(Robot::Robot_set::Bubin_tune, chassis_ki), 0.0f, 500.0f},
            {"chassis_max_out", offsetof(Robot::Robot_set::Bubin_tune, chassis_max_out), 0.0f, 16384.0f},
            {"chassis_max_iout", offsetof(Robot::Robot_set::Bubin_tune, chassis_max_iout), 0.0f, 16384.0f},
            {"chassis_accel_mps2", offsetof(Robot::Robot_set::Bubin_tune, chassis_accel_mps2), 0.0f, 50.0f},
            {"chassis_max_wheel_mps", offsetof(Robot::Robot_set::Bubin_tune, chassis_max_wheel_mps), 0.05f, 3.0f},
            {"follow_kp", offsetof(Robot::Robot_set::Bubin_tune, follow_kp), 0.0f, 100.f},
            {"follow_ki", offsetof(Robot::Robot_set::Bubin_tune, follow_ki), 0.0f, 100.f},
            {"yaw_rate_ff", offsetof(Robot::Robot_set::Bubin_tune, yaw_rate_ff), 0.0f, 1.0f},
            {"follow_rate_ff", offsetof(Robot::Robot_set::Bubin_tune, follow_rate_ff), 0.0f, 3.f},
            {"follow_kd", offsetof(Robot::Robot_set::Bubin_tune, follow_kd), 0.0f, 500.f},
            {"follow_max_out", offsetof(Robot::Robot_set::Bubin_tune, follow_max_out), 0.0f, 20.0f},
            {"follow_max_iout", offsetof(Robot::Robot_set::Bubin_tune, follow_max_iout), 0.0f, 10.0f},
            {"head_pos_kp", offsetof(Robot::Robot_set::Bubin_tune, head_pos_kp), 0.0f, 300.0f},
            {"head_ki", offsetof(Robot::Robot_set::Bubin_tune, head_ki), 0.0f, 300.0f},
            {"head_imu_kp", offsetof(Robot::Robot_set::Bubin_tune, head_imu_kp), 0.0f, 30.0f},
            {"head_imu_max_deg_s", offsetof(Robot::Robot_set::Bubin_tune, head_imu_max_deg_s), 0.0f, 200.0f},
            {"head_max_torque_nm", offsetof(Robot::Robot_set::Bubin_tune, head_max_torque_nm), 0.0f, 5.0f},
            {"head_jog_speed_deg_s", offsetof(Robot::Robot_set::Bubin_tune, head_jog_speed_deg_s), 0.0f, 300.0f},
            {"head_accel_deg_s2", offsetof(Robot::Robot_set::Bubin_tune, head_accel_deg_s2), 0.0f, 5000.0f},
            {"head_decel_deg_s2", offsetof(Robot::Robot_set::Bubin_tune, head_decel_deg_s2), 1.0f, 5000.0f},
            {"head_damp_nm_s_per_rad", offsetof(Robot::Robot_set::Bubin_tune, head_damp_nm_s_per_rad), 0.0f, 5.0f},
            {"neck_pos_kp", offsetof(Robot::Robot_set::Bubin_tune, neck_pos_kp), 0.0f, 300.0f},
            {"neck_ki", offsetof(Robot::Robot_set::Bubin_tune, neck_ki), 0.0f, 500.0f},
            {"neck_max_torque_nm", offsetof(Robot::Robot_set::Bubin_tune, neck_max_torque_nm), 0.0f, 5.0f},
            {"neck_speed_deg_s", offsetof(Robot::Robot_set::Bubin_tune, neck_speed_deg_s), 0.0f, kFloatMax},
            {"neck_accel_deg_s2", offsetof(Robot::Robot_set::Bubin_tune, neck_accel_deg_s2), 0.0f, kFloatMax},
            {"neck_down_speed_deg_s", offsetof(Robot::Robot_set::Bubin_tune, neck_down_speed_deg_s), 0.0f, kFloatMax},
            {"neck_down_accel_deg_s2", offsetof(Robot::Robot_set::Bubin_tune, neck_down_accel_deg_s2), 0.0f, kFloatMax},
            {"neck_bottom_zone_deg", offsetof(Robot::Robot_set::Bubin_tune, neck_bottom_zone_deg), 12.0f, 35.0f},
            {"neck_damp_nm_s_per_rad", offsetof(Robot::Robot_set::Bubin_tune, neck_damp_nm_s_per_rad), 0.0f, 1.0f},
            {"neck_head_ff", offsetof(Robot::Robot_set::Bubin_tune, neck_head_ff), 0.5f, 1.5f},
            {"neck_vel_ff", offsetof(Robot::Robot_set::Bubin_tune, neck_vel_ff), 0.0f, 1.0f},
            {"neck_gravity_scale", offsetof(Robot::Robot_set::Bubin_tune, neck_gravity_scale), 0.0f, 1.2f},
            {"neck_accel_ff", offsetof(Robot::Robot_set::Bubin_tune, neck_accel_ff), 0.0f, 0.15f},
            {"neck_friction_ff", offsetof(Robot::Robot_set::Bubin_tune, neck_friction_ff), 0.0f, 0.6f},
            {"head_vel_ff", offsetof(Robot::Robot_set::Bubin_tune, head_vel_ff), 0.0f, 1.0f},
            {"head_gravity_scale", offsetof(Robot::Robot_set::Bubin_tune, head_gravity_scale), 0.0f, 1.2f},
            {"head_accel_ff", offsetof(Robot::Robot_set::Bubin_tune, head_accel_ff), 0.0f, 0.05f},
            {"head_friction_ff", offsetof(Robot::Robot_set::Bubin_tune, head_friction_ff), 0.0f, 0.6f},
            {"head_trigger_ff", offsetof(Robot::Robot_set::Bubin_tune, head_trigger_ff), -2.0f, 2.0f},
            {"head_neck_accel_ff", offsetof(Robot::Robot_set::Bubin_tune, head_neck_accel_ff), -0.05f, 0.05f},
            {"neck_hold_kp_nm_per_deg", offsetof(Robot::Robot_set::Bubin_tune, neck_hold_kp_nm_per_deg), 0.0f, 5.0f},
            {"neck_hold_trim_max_nm", offsetof(Robot::Robot_set::Bubin_tune, neck_hold_trim_max_nm), 0.0f, 10.0f},
            {"neck_default_gravity_nm", offsetof(Robot::Robot_set::Bubin_tune, neck_default_gravity_nm), 0.0f, 15.0f},
            {"yaw_pos_kp", offsetof(Robot::Robot_set::Bubin_tune, yaw_pos_kp), 0.0f, 500.f},
            {"yaw_angle_kp", offsetof(Robot::Robot_set::Bubin_tune, yaw_angle_kp), .1f, 72.f},
            {"yaw_angle_ki", offsetof(Robot::Robot_set::Bubin_tune, yaw_angle_ki), 0.f, 120.f},
            {"yaw_angle_kd", offsetof(Robot::Robot_set::Bubin_tune, yaw_angle_kd), 0.f, 36.f},
            {"yaw_rate_kp", offsetof(Robot::Robot_set::Bubin_tune, yaw_rate_kp), .05f, 10.f},
            {"yaw_rate_ki", offsetof(Robot::Robot_set::Bubin_tune, yaw_rate_ki), 0.f, 50.f},
            {"yaw_rate_kd", offsetof(Robot::Robot_set::Bubin_tune, yaw_rate_kd), 0.f, 2.5f},
            {"yaw_rate_limit", offsetof(Robot::Robot_set::Bubin_tune, yaw_rate_limit), 5.f, YawCascade::max_world_rate},
            {"yaw_tau_limit", offsetof(Robot::Robot_set::Bubin_tune, yaw_tau_limit), .1f, kYawMaxNm},
            {"yaw_ki", offsetof(Robot::Robot_set::Bubin_tune, yaw_ki), 0.0f, 500.f},
            {"yaw_max_torque_nm", offsetof(Robot::Robot_set::Bubin_tune, yaw_max_torque_nm), 0.0f, kYawMaxNm},
            {"yaw_speed_deg_s", offsetof(Robot::Robot_set::Bubin_tune, yaw_speed_deg_s), 0.0f, YawCascade::max_world_rate},
            {"yaw_damp_nm_s_per_rad", offsetof(Robot::Robot_set::Bubin_tune, yaw_damp_nm_s_per_rad), 0.0f, 10.f},
            {"yaw_accel_deg_s2", offsetof(Robot::Robot_set::Bubin_tune, yaw_accel_deg_s2), 10.0f, YawCascade::max_accel},
            {"yaw_rel_kp", offsetof(Robot::Robot_set::Bubin_tune, yaw_rel_kp), 0.0f, 100.f},
            {"yaw_rel_damp", offsetof(Robot::Robot_set::Bubin_tune, yaw_rel_damp), 0.0f, 5.f},
            {"yaw_rel_limit_nm", offsetof(Robot::Robot_set::Bubin_tune, yaw_rel_limit_nm), 0.0f, kYawMaxNm},
            {"yaw_ch0_sign", offsetof(Robot::Robot_set::Bubin_tune, yaw_ch0_sign), -1.0f, 1.0f},
            {"friction_speed_rad_s", offsetof(Robot::Robot_set::Bubin_tune, friction_speed_rad_s), 0.0f, 80.0f},
            {"friction_ready_ratio", offsetof(Robot::Robot_set::Bubin_tune, friction_ready_ratio), 0.3f, 1.05f},
            {"trigger_speed_rad_s", offsetof(Robot::Robot_set::Bubin_tune, trigger_speed_rad_s), 0.0f, 30.0f},
            {"trigger_jam_speed_rad_s", offsetof(Robot::Robot_set::Bubin_tune, trigger_jam_speed_rad_s), 0.0f, 10.0f},
            {"trigger_jam_torque_nm", offsetof(Robot::Robot_set::Bubin_tune, trigger_jam_torque_nm), 0.0f, 10.0f},
            {"trigger_jam_detect_s", offsetof(Robot::Robot_set::Bubin_tune, trigger_jam_detect_s), 0.02f, 1.0f},
            {"trigger_jam_back_speed_rad_s", offsetof(Robot::Robot_set::Bubin_tune, trigger_jam_back_speed_rad_s), 0.0f, 30.0f},
            {"trigger_jam_back_time_s", offsetof(Robot::Robot_set::Bubin_tune, trigger_jam_back_time_s), 0.0f, 1.0f},
        };

        constexpr const char *kChannels[] = {
            "state", "armed", "homing", "drive", "shoot_allowed", "fire", "mode", "neck_state",
            "homing_step", "fault",
            "ch0", "ch1", "ch2", "ch3", "ch4", "s1", "s2", "rc_ok",
            "chassis_tgt0", "chassis_tgt1", "chassis_tgt2", "chassis_tgt3",
            "chassis_meas0", "chassis_meas1", "chassis_meas2", "chassis_meas3",
            "chassis_cur0", "chassis_cur1", "chassis_cur2", "chassis_cur3",
            "follow_rel_deg", "follow_w_mps",
            "friction_rotor0", "friction_cur0", "friction_temp0",
            "friction_rotor1", "friction_cur1", "friction_temp1",
            "trigger_target", "trigger_vel", "trigger_torque", "trigger_status",
            "trigger_temp_mos", "trigger_temp_rot",
            "trigger_jam_state", "trigger_jam_retries",
            "neck_actual_deg", "neck_target_deg", "neck_cmd_deg", "neck_torque", "neck_status",
            "head_actual_deg", "head_target_deg", "head_cmd_deg", "head_torque", "head_status",
            "yaw_actual_deg", "yaw_rel_deg", "yaw_target_deg", "yaw_cmd_deg", "yaw_torque", "yaw_status",
            "imu_ok", "imu_pitch_deg", "imu_roll_deg", "imu_yaw_deg",
            "gravity_hold_nm", "preload_nm", "neck_hold_trim_nm", "neck_frozen", "level_paused",
            "friction_ready",
            "bench", "wheel_ready", "wheel_index", "wheel_speed", "wheels_ok",
            "chassis_fb0", "chassis_fb1", "chassis_fb2", "chassis_fb3",
            "chassis_rpm0", "chassis_rpm1", "chassis_rpm2", "chassis_rpm3",
            "chassis_temp0", "chassis_temp1", "chassis_temp2", "chassis_temp3",
            "chassis_p0", "chassis_p1", "chassis_p2", "chassis_p3",
            "chassis_i0", "chassis_i1", "chassis_i2", "chassis_i3",
            "yaw_world_deg", "yaw_world_target_deg", "yaw_world_control",
            "yaw_velocity_deg_s", "yaw_world_rate_deg_s", "yaw_target_rate_deg_s",
            "yaw_error_deg", "yaw_tff_nm", "yaw_integral_nm",
            "rearm_blocked", "lock_count", "lock_yaw_velocity_deg_s",
            "yaw_pos_kp", "yaw_ki", "yaw_damp_nm_s_per_rad", "yaw_speed_deg_s",
            "yaw_accel_deg_s2", "yaw_rel_kp", "yaw_rel_damp", "yaw_rel_limit_nm",
            "yaw_max_torque_nm", "yaw_ch0_sign",
            "imu_pitch_filt_deg", "imu_pitch_rate_deg_s",
            "ys_enabled", "ys_ready", "ys_phase", "ys_completed", "ys_score", "ys_best", "ys_kp", "ys_damp",
            "ys_follow",
            "ys_fine", "yf_checked", "yf_time", "yf_winner", "yf_accepted",
            "yf_last_kp", "yf_last_damp", "yf_last_ff", "yf_last_follow", "yf_last_kd",
            "yf_last_lead", "yf_last_accel", "yf_best_ff", "yf_best_follow", "yf_best_kd",
            "yf_best_lead", "yf_best_accel", "yf_rms", "yf_overshoot", "yf_rebound",
            "yf_settling", "yf_angle", "yf_effort",
            "yaw_world_raw_deg_s", "yaw_rate_ff_nm", "follow_ff_mps",
            "yaw_rate_ff", "follow_rate_ff", "follow_kp", "follow_ki", "follow_kd",
            "neck_plan_deg_s", "neck_velocity_deg_s", "neck_tff_nm",
            "head_plan_deg_s", "head_velocity_deg_s", "head_tff_nm",
            "neck_tau_est_nm", "head_tau_est_nm",
            "ys_stop_detail",
            "yc_enabled", "yc_active", "yc_ready", "yc_phase", "yc_goal_deg", "yc_stick_deg_s",
            "yc_rate_error_deg_s", "yc_saturated", "yaw_angle_kp", "yaw_rate_kp", "yaw_rate_ki",
            "yaw_rate_limit", "yaw_tau_limit",
            "yaw_release_brake", "yaw_rel_trip_deg_s", "yaw_over_ms",
            "yc_osc_amp", "yc_osc_period",
            "yaw_angle_ki", "yaw_angle_kd", "yaw_rate_kd",
            "yc_angle_i_deg_s", "yc_angle_d_deg_s", "yc_rate_d_nm", "yaw_rel_base_deg_s",
            "yc_osc_center_deg", "yc_osc_ff_deg_s", "yc_rel_limited",
            "yc_id7_diff_deg_s", "yc_id7_diff_valid", "yc_id7_pred_deg_s", "yc_rel_budget_deg_s",
            "yc_torque_scale", "yc_output_limit_nm", "yc_reverse_brake", "yc_follow_scale",
            "lock_yaw_trip_deg_s", "lock_yaw_world_deg_s", "lock_yaw_pred_deg_s",
            "lock_yaw_diff_deg_s", "lock_yaw_diff_valid",
            "pitch_plan_deg_s", "head_mit_vel_deg_s",
        };

        bool send_all(int fd, const std::string &data) {
            size_t sent = 0;
            while (sent < data.size()) {
                const ssize_t n = ::send(fd, data.data() + sent, data.size() - sent, MSG_NOSIGNAL);
                if (n < 0) {
                    if (errno == EINTR) {
                        continue;
                    }
                    return false;
                }
                if (n == 0) {
                    return false;
                }
                sent += static_cast<size_t>(n);
            }
            return true;
        }

        std::string build_par_line(const Robot::Robot_set::Bubin_tune &t) {
            const char *base = reinterpret_cast<const char *>(&t);
            std::string out = "PAR ";
            char buf[128];
            for (size_t i = 0; i < sizeof(kTuneFields) / sizeof(kTuneFields[0]); ++i) {
                float value = 0.0f;
                std::memcpy(&value, base + kTuneFields[i].offset, sizeof(float));
                std::snprintf(buf, sizeof(buf), "%s%s=%.6g", i == 0 ? "" : ",",
                              kTuneFields[i].name, value);
                out += buf;
            }
            out += "\n";
            return out;
        }

        std::string build_channels_line() {
            std::string out = "CH ";
            for (size_t i = 0; i < sizeof(kChannels) / sizeof(kChannels[0]); ++i) {
                if (i) {
                    out += ",";
                }
                out += kChannels[i];
            }
            out += "\n";
            return out;
        }

        std::string build_data_line(Robot::Robot_set &rs, double t_s, int &last_lock) {
            // Capture under the shared lock, format and send after releasing it.
            constexpr size_t count = sizeof(kChannels) / sizeof(kChannels[0]);
            std::array<float, count> values{};
            size_t n = 0;
            std::string line;
            int event = 0;
            auto add = [&](float v) { values.at(n++) = v; };
            auto addi = [&](long v) { add(static_cast<float>(v)); };
            {
                std::lock_guard lock(rs.bubin_mtx);
                if (last_lock != rs.lock_count) {
                    last_lock = event = rs.lock_count;
                    line = rs.last_lock_reason;
                }
                addi(rs.bubin_state);
                addi(rs.bubin_armed ? 1 : 0);
                addi(rs.bubin_homing ? 1 : 0);
                addi(rs.bubin_drive ? 1 : 0);
                addi(rs.bubin_shoot_allowed ? 1 : 0);
                addi(rs.bubin_fire ? 1 : 0);
                addi(static_cast<long>(rs.bubin_mode));
                addi(rs.bubin_neck_state);
                addi(rs.bubin_homing_step);
                addi(rs.bubin_fault ? 1 : 0);
                for (int i = 0; i < 5; ++i) add(rs.bubin_rc_ch[i]);
                addi(rs.bubin_rc_s1);
                addi(rs.bubin_rc_s2);
                addi(rs.bubin_rc_ok ? 1 : 0);
                for (int i = 0; i < 4; ++i) add(rs.bubin_chassis_tgt[i]);
                for (int i = 0; i < 4; ++i) add(rs.bubin_chassis_meas[i]);
                for (int i = 0; i < 4; ++i) addi(rs.bubin_chassis_cur[i]);
                add(rs.bubin_follow_rel_deg);
                add(rs.bubin_follow_w_mps);
                for (int i = 0; i < 2; ++i) {
                    add(rs.bubin_fric_meas[i]);
                    addi(rs.bubin_fric_cur[i]);
                    addi(rs.bubin_fric_temp[i]);
                }
                add(rs.bubin_trigger_target);
                add(rs.bubin_trigger_vel);
                add(rs.bubin_trigger_torque);
                addi(rs.bubin_trigger_status);
                addi(rs.bubin_trigger_temp_mos);
                addi(rs.bubin_trigger_temp_rot);
                addi(rs.bubin_trigger_jam_state);
                addi(rs.bubin_trigger_jam_retries);
                add(rs.bubin_neck_actual_deg);
                add(rs.bubin_neck_target_deg);
                add(rs.bubin_neck_cmd_deg);
                add(rs.bubin_neck_torque);
                addi(rs.bubin_neck_status);
                add(rs.bubin_head_actual_deg);
                add(rs.bubin_head_target_deg);
                add(rs.bubin_head_cmd_deg);
                add(rs.bubin_head_torque);
                addi(rs.bubin_head_status);
                add(rs.bubin_yaw_actual_deg);
                add(rs.bubin_yaw_rel_deg);
                add(rs.bubin_yaw_target_deg);
                add(rs.bubin_yaw_cmd_deg);
                add(rs.bubin_yaw_torque);
                addi(rs.bubin_yaw_status);
                addi(rs.bubin_imu_ok ? 1 : 0);
                add(rs.bubin_imu_pitch_deg);
                add(rs.bubin_imu_roll_deg);
                add(rs.bubin_imu_yaw_deg);
                add(rs.bubin_gravity_hold_nm);
                add(rs.bubin_preload_nm);
                add(rs.bubin_neck_hold_trim_nm);
                addi(rs.bubin_neck_frozen ? 1 : 0);
                addi(rs.bubin_level_paused ? 1 : 0);
                addi(rs.bubin_friction_ready ? 1 : 0);
                addi(rs.wheel_bench.enabled);
                addi(rs.wheel_bench.ready);
                addi(rs.wheel_bench.wheel);
                add(rs.wheel_bench.speed);
                addi(rs.bubin_chassis_ok);
                for (auto v : rs.wheel_feedback) addi(v);
                for (auto v : rs.wheel_rpm) addi(v);
                for (auto v : rs.wheel_temp) addi(v);
                for (auto v : rs.wheel_p) add(v);
                for (auto v : rs.wheel_i) add(v);
                add(rs.bubin_yaw_world_deg);
                add(rs.bubin_yaw_world_target_deg);
                addi(rs.bubin_yaw_world_control ? 1 : 0);
                add(rs.yaw_velocity_deg_s);
                add(rs.yaw_world_rate_deg_s);
                add(rs.yaw_target_rate_deg_s);
                add(rs.yaw_error_deg);
                add(rs.yaw_tff_nm);
                add(rs.yaw_integral_nm);
                addi(rs.rearm_blocked);
                addi(rs.lock_count);
                add(rs.lock_yaw_velocity_deg_s);
                auto t = rs.bubin_tune;
                const auto &sweep = rs.yaw_sweep;
                sweep.override_gains(t);
                add(t.yaw_pos_kp);
                add(t.yaw_ki);
                add(t.yaw_damp_nm_s_per_rad);
                add(t.yaw_speed_deg_s);
                add(t.yaw_accel_deg_s2);
                add(t.yaw_rel_kp);
                add(t.yaw_rel_damp);
                add(t.yaw_rel_limit_nm);
                add(t.yaw_max_torque_nm);
                add(t.yaw_ch0_sign);
                add(rs.bubin_imu_pitch_filt_deg);
                add(rs.bubin_imu_pitch_rate_deg_s);
                addi(sweep.enabled);
                addi(sweep.ready);
                addi(sweep.phase);
                addi(sweep.completed);
                add(sweep.last_score);
                add(sweep.best_score);
                add(sweep.best_kp);
                add(sweep.best_damp);
                addi(sweep.follow);
                add(sweep.fine);
                add(sweep.search.checked);
                add(sweep.search.elapsed);
                add(sweep.search.winner_id);
                add(sweep.search.accepted);
                add(sweep.search.previous.kp);
                add(sweep.search.previous.damp);
                add(sweep.search.previous.ff);
                add(sweep.search.previous.follow);
                add(sweep.search.previous.kd);
                add(sweep.search.previous.lead);
                add(sweep.search.previous.accel);
                add(sweep.search.winner.ff);
                add(sweep.search.winner.follow);
                add(sweep.search.winner.kd);
                add(sweep.search.winner.lead);
                add(sweep.search.winner.accel);
                add(sweep.search.result.rms);
                add(sweep.search.result.overshoot);
                add(sweep.search.result.rebound);
                add(sweep.search.result.settling);
                add(sweep.search.result.angle);
                add(sweep.search.result.effort);
                add(rs.yaw_world_raw_deg_s);
                add(rs.yaw_rate_ff_nm);
                add(rs.follow_ff_mps);
                add(t.yaw_rate_ff);
                add(t.follow_rate_ff);
                add(t.follow_kp);
                add(t.follow_ki);
                add(t.follow_kd);
                add(rs.neck_plan_deg_s);
                add(rs.neck_velocity_deg_s);
                add(rs.neck_tff_nm);
                add(rs.head_plan_deg_s);
                add(rs.head_velocity_deg_s);
                add(rs.head_tff_nm);
                add(rs.neck_tau_est_nm);
                add(rs.head_tau_est_nm);
                addi(1); // Supports YSTOP with a reason tag.
                const auto &c = rs.yaw_cascade;
                addi(!rs.yaw_sweep.enabled && !rs.wheel_bench.enabled);
                addi(c.active);
                addi(c.ready);
                addi(c.phase);
                add(c.phase == c.waiting ? c.pending : c.goal);
                add(c.stick_rate);
                add(c.rate_error);
                addi(c.saturated);
                add(t.yaw_angle_kp);
                add(t.yaw_rate_kp);
                add(t.yaw_rate_ki);
                add(t.yaw_rate_limit);
                add(t.yaw_tau_limit);
                addi(c.release.active());
                add(c.release.limit(Config::Bubin::yaw_rel_base(c.drive_guard), Config::Bubin::yaw_release_trip_deg_s));
                addi(c.release.over_ms);
                add(c.osc_amp);
                add(c.osc_period);
                add(t.yaw_angle_ki);
                add(t.yaw_angle_kd);
                add(t.yaw_rate_kd);
                add(c.angle_integral);
                add(c.angle_d);
                add(c.rate_d_nm);
                add(Config::Bubin::yaw_rel_base(c.drive_guard));
                add(c.osc_center);
                add(c.osc_ff);
                addi(c.rel_limited);
                add(c.rotor.diff);
                addi(c.rotor.diff_valid);
                add(c.rotor.predicted);
                add(c.rel_budget);
                add(c.torque_scale);
                add(c.output_limit);
                addi(c.reverse_brake);
                add(c.follow_scale());
                add(rs.lock_yaw_trip_deg_s);
                add(rs.lock_yaw_world_deg_s);
                add(rs.lock_yaw_pred_deg_s);
                add(rs.lock_yaw_diff_deg_s);
                addi(rs.lock_yaw_diff_valid);
                add(rs.pitch_plan_deg_s);
                add(rs.head_mit_vel_deg_s);
            }
            if (event) {
                for (char &c : line) if (c == '\n' || c == '\r') c = ' ';
                line = "LOCK " + std::to_string(event) + " " + line + "\n";
            }
            char buf[64];
            std::snprintf(buf, sizeof(buf), "D %.4f", t_s);
            line += buf;
            for (float v : values) {
                std::snprintf(buf, sizeof(buf), " %.6g", std::isfinite(v) ? v : 0.f);
                line += buf;
            }
            line += "\n";
            return line;
        }

        bool handle_command(const std::string &line, Robot::Robot_set &rs, std::string &reply,
                            Chassis::WheelBench::Clock::time_point t0) {
            char cmd[32] = {};
            if (std::sscanf(line.c_str(), "%31s", cmd) != 1) {
                return true;
            }
            if (std::strcmp(cmd, "YGO") == 0 || std::strcmp(cmd, "YHOLD") == 0 ||
                std::strcmp(cmd, "YMOVE") == 0 || std::strcmp(cmd, "YOSC") == 0) {
                std::lock_guard lock(rs.bubin_mtx);
                if (rs.yaw_sweep.enabled || rs.wheel_bench.enabled || rs.bubin_fault) {
                    reply = "ERR yaw cascade unavailable\n";
                } else {
                    const auto now = Gimbal::BubinYaw::Cascade::Clock::now();
                    reply = rs.yaw_cascade.command(line,now,std::chrono::duration<double>(now - t0).count());
                }
                return true;
            }
            if (std::strcmp(cmd, "WHEEL") == 0 || std::strcmp(cmd, "WKEEP") == 0 ||
                std::strcmp(cmd, "WSTOP") == 0) {
                std::lock_guard lock(rs.bubin_mtx);
                const auto now = Chassis::WheelBench::Clock::now();
                reply = rs.wheel_bench.command(line, now, std::chrono::duration<double>(now - t0).count(),
                    std::min(Config::Bubin::max_wheel_mps, rs.bubin_tune.chassis_max_wheel_mps));
                return true;
            }
            if (std::strcmp(cmd, "YFINE") == 0 || std::strcmp(cmd, "YSTART") == 0 || std::strcmp(cmd, "YFSTART") == 0 ||
                std::strcmp(cmd, "YKEEP") == 0 ||
                std::strcmp(cmd, "YSTOP") == 0) {
                std::lock_guard lock(rs.bubin_mtx);
                const auto now = Chassis::WheelBench::Clock::now();
                reply = rs.yaw_sweep.command(line, now, std::chrono::duration<double>(now - t0).count());
                return true;
            }
            if (std::strcmp(cmd, "PING") == 0) {
                reply = "PONG\n";
                return true;
            }
            if (std::strcmp(cmd, "GET") == 0) {
                Robot::Robot_set::Bubin_tune t{};
                {
                    std::lock_guard lock(rs.bubin_mtx);
                    t = rs.bubin_tune;
                }
                reply = build_par_line(t);
                return true;
            }
            if (std::strcmp(cmd, "ESTOP") == 0) {
                std::lock_guard lock(rs.bubin_mtx);
                rs.wheel_bench.stop();
                rs.wheel_bench.ready = false;
                rs.yaw_sweep.stop("GUI 急停");
                rs.yaw_cascade.hold();
                if (!rs.bubin_fault) {
                    rs.bubin_fault = true;
                    rs.bubin_fault_reason = "GUI 急停";
                }
                rs.bubin_fire = false;
                rs.bubin_shoot_allowed = false;
                reply = "OK ESTOP\n";
                return true;
            }
            if (std::strcmp(cmd, "SET") == 0) {
                if (rs.yaw_sweep.enabled) {
                    reply = "ERR yaw bench parameters locked\n";
                    return true;
                }
                char name[64] = {};
                double value = 0.0;
                if (std::sscanf(line.c_str(), "%*s %63s %lf", name, &value) != 2 ||
                    !std::isfinite(value)) {
                    reply = "ERR SET usage\n";
                    return true;
                }
                for (const auto &f : kTuneFields) {
                    if (std::strcmp(f.name, name) != 0) {
                        continue;
                    }
                    // Compare the lower endpoint at storage precision (0.1 != 0.1f).
                    // Check the upper endpoint before rounding, especially for torque.
                    if (value > f.max_v || (value < f.min_v &&
                            (f.min_v <= 0 || value < 0 || static_cast<float>(value) < f.min_v))) {
                        char b[128];
                        std::snprintf(b, sizeof(b), "ERR %s out of range [%.4g, %.4g]\n", name,
                                      f.min_v, f.max_v);
                        reply = b;
                        return true;
                    }
                    {
                        std::lock_guard lock(rs.bubin_mtx);
                        char *base = reinterpret_cast<char *>(&rs.bubin_tune);
                        const float fv = static_cast<float>(value);
                        std::memcpy(base + f.offset, &fv, sizeof(float));
                    }
                    char b[128];
                    std::snprintf(b, sizeof(b), "OK SET %s %.6g\n", name, value);
                    reply = b;
                    return true;
                }
                reply = std::string("ERR unknown param ") + name + "\n";
                return true;
            }
            reply = "ERR unknown command\n";
            return true;
        }
    }  // namespace

    ScopeServer::ScopeServer(uint16_t port) : port_(port) {
    }

    [[noreturn]] void ScopeServer::task(std::shared_ptr<Robot::Robot_set> robot) {
        int listen_fd = -1;
        bool logged_retry = false;
        while (listen_fd < 0) {
            listen_fd = ::socket(AF_INET, SOCK_STREAM, 0);
            if (listen_fd < 0) {
                if (!logged_retry) {
                    LOG_ERR("ScopeServer: socket failed (errno=%d), will retry\n", errno);
                    logged_retry = true;
                }
                std::this_thread::sleep_for(std::chrono::seconds(1));
                continue;
            }
            int one = 1;
            ::setsockopt(listen_fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
            sockaddr_in addr{};
            addr.sin_family = AF_INET;
            addr.sin_addr.s_addr = htonl(INADDR_ANY);
            addr.sin_port = htons(port_);
            if (::bind(listen_fd, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)) < 0 ||
                ::listen(listen_fd, 2) < 0) {
                if (!logged_retry) {
                    LOG_ERR("ScopeServer: bind/listen %u failed (errno=%d), will retry\n", port_, errno);
                    logged_retry = true;
                }
                ::close(listen_fd);
                listen_fd = -1;
                std::this_thread::sleep_for(std::chrono::seconds(1));
            }
        }
        LOG_INFO("ScopeServer listening on TCP %u\n", port_);
        const std::string channels_line = build_channels_line();
        while (true) {
            sockaddr_in cli{};
            socklen_t cli_len = sizeof(cli);
            const int cfd = ::accept(listen_fd, reinterpret_cast<sockaddr *>(&cli), &cli_len);
            if (cfd < 0) {
                if (errno == EINTR) {
                    continue;
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(50));
                continue;
            }
            LOG_INFO("ScopeServer: client connected\n");
            std::string init = "HELLO bubin-scope 1\n";
            init += channels_line;
            {
                Robot::Robot_set::Bubin_tune t{};
                {
                    std::lock_guard lock(robot->bubin_mtx);
                    t = robot->bubin_tune;
                }
                init += build_par_line(t);
            }
            init += "RATE 100\n";
            if (!send_all(cfd, init)) {
                ::close(cfd);
                continue;
            }
            const auto t0 = std::chrono::steady_clock::now();
            auto next_send = t0;
            int last_lock = 0;
            std::string rx;
            bool connected = true;
            while (connected) {
                pollfd pfd{};
                pfd.fd = cfd;
                pfd.events = POLLIN;
                const int pr = ::poll(&pfd, 1, 5);
                if (pr > 0 && (pfd.revents & (POLLIN | POLLHUP | POLLERR))) {
                    char buf[1024];
                    const ssize_t n = ::recv(cfd, buf, sizeof(buf), 0);
                    if (n <= 0) {
                        if (n == 0 || (errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR)) {
                            connected = false;
                            break;
                        }
                    } else {
                        rx.append(buf, static_cast<size_t>(n));
                        size_t pos = 0;
                        while ((pos = rx.find('\n')) != std::string::npos) {
                            std::string line = rx.substr(0, pos);
                            rx.erase(0, pos + 1);
                            if (!line.empty() && line.back() == '\r') {
                                line.pop_back();
                            }
                            std::string reply;
                            handle_command(line, *robot, reply, t0);
                            if (!reply.empty() && !send_all(cfd, reply)) {
                                connected = false;
                                break;
                            }
                        }
                        if (rx.size() > 8192) connected = false;
                    }
                }
                const auto now = std::chrono::steady_clock::now();
                if (now >= next_send) {
                    const double t_s =
                        std::chrono::duration_cast<std::chrono::duration<double>>(now - t0).count();
                    const std::string data = build_data_line(*robot, t_s, last_lock);
                    if (!send_all(cfd, data)) {
                        connected = false;
                        break;
                    }
                    next_send += std::chrono::milliseconds(10);
                    if (next_send < now - std::chrono::milliseconds(100)) {
                        next_send = now + std::chrono::milliseconds(10);
                    }
                }
            }
            {
                std::lock_guard lock(robot->bubin_mtx);
                robot->wheel_bench.stop();
                robot->yaw_sweep.stop("ID7 上位机 TCP 连接中断");
                robot->yaw_cascade.disconnect();
            }
            ::close(cfd);
            LOG_INFO("ScopeServer: client disconnected\n");
        }
    }
}  // namespace IO
