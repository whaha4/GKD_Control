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

#include "configs/config_infantry_tunnel.hpp"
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
            double max_v;
        };

        constexpr float kYawMaxNm = Hardware::DMProtocol::kDM4310.tmax;
        constexpr float kGainMax = std::numeric_limits<float>::max();
        using YawCascade = Gimbal::InfantryTunnelYaw::Cascade;
        // Gain ranges are software input bounds, not stable operating points.
        // Physical current, torque feedback, wheel and speed trips are separate.
        constexpr TuneField kTuneFields[] = {
            {"chassis_kp", offsetof(Robot::Robot_set::InfantryTunnel_tune, chassis_kp), -kGainMax, kGainMax},
            {"chassis_ki", offsetof(Robot::Robot_set::InfantryTunnel_tune, chassis_ki), -kGainMax, kGainMax},
            {"chassis_kd", offsetof(Robot::Robot_set::InfantryTunnel_tune, chassis_kd), -kGainMax, kGainMax},
            {"chassis_kp_id4", offsetof(Robot::Robot_set::InfantryTunnel_tune, wheel_kp[0]), -kGainMax, kGainMax},
            {"chassis_ki_id4", offsetof(Robot::Robot_set::InfantryTunnel_tune, wheel_ki[0]), -kGainMax, kGainMax},
            {"chassis_kp_id1", offsetof(Robot::Robot_set::InfantryTunnel_tune, wheel_kp[1]), -kGainMax, kGainMax},
            {"chassis_ki_id1", offsetof(Robot::Robot_set::InfantryTunnel_tune, wheel_ki[1]), -kGainMax, kGainMax},
            {"chassis_kp_id2", offsetof(Robot::Robot_set::InfantryTunnel_tune, wheel_kp[2]), -kGainMax, kGainMax},
            {"chassis_ki_id2", offsetof(Robot::Robot_set::InfantryTunnel_tune, wheel_ki[2]), -kGainMax, kGainMax},
            {"chassis_kp_id3", offsetof(Robot::Robot_set::InfantryTunnel_tune, wheel_kp[3]), -kGainMax, kGainMax},
            {"chassis_ki_id3", offsetof(Robot::Robot_set::InfantryTunnel_tune, wheel_ki[3]), -kGainMax, kGainMax},
            {"chassis_ff_id4", offsetof(Robot::Robot_set::InfantryTunnel_tune, chassis_ff[0]), -kGainMax, kGainMax},
            {"chassis_ff_id1", offsetof(Robot::Robot_set::InfantryTunnel_tune, chassis_ff[1]), -kGainMax, kGainMax},
            {"chassis_ff_id2", offsetof(Robot::Robot_set::InfantryTunnel_tune, chassis_ff[2]), -kGainMax, kGainMax},
            {"chassis_ff_id3", offsetof(Robot::Robot_set::InfantryTunnel_tune, chassis_ff[3]), -kGainMax, kGainMax},
            {"chassis_max_out", offsetof(Robot::Robot_set::InfantryTunnel_tune, chassis_max_out), 0.0f, 16384.0f},
            {"chassis_max_iout", offsetof(Robot::Robot_set::InfantryTunnel_tune, chassis_max_iout), 0.0f, 16384.0f},
            {"chassis_accel_mps2", offsetof(Robot::Robot_set::InfantryTunnel_tune, chassis_accel_mps2), 0.0f, 50.0f},
            {"chassis_max_wheel_mps", offsetof(Robot::Robot_set::InfantryTunnel_tune, chassis_max_wheel_mps), 0.05f, Chassis::max_wheel_speed},
            {"follow_kp", offsetof(Robot::Robot_set::InfantryTunnel_tune, follow_kp), 0.0f, kGainMax},
            {"follow_ki", offsetof(Robot::Robot_set::InfantryTunnel_tune, follow_ki), 0.0f, kGainMax},
            {"yaw_rate_ff", offsetof(Robot::Robot_set::InfantryTunnel_tune, yaw_rate_ff), 0.0f, 1.0f},
            {"follow_rate_ff", offsetof(Robot::Robot_set::InfantryTunnel_tune, follow_rate_ff), 0.0f, 3.f},
            {"follow_kd", offsetof(Robot::Robot_set::InfantryTunnel_tune, follow_kd), 0.0f, kGainMax},
            {"follow_max_out", offsetof(Robot::Robot_set::InfantryTunnel_tune, follow_max_out), 0.0f, 20.0f},
            {"follow_max_iout", offsetof(Robot::Robot_set::InfantryTunnel_tune, follow_max_iout), 0.0f, 10.0f},
            {"head_pos_kp", offsetof(Robot::Robot_set::InfantryTunnel_tune, head_pos_kp), 0.0f, 30.0f},
            {"head_jog_speed_deg_s", offsetof(Robot::Robot_set::InfantryTunnel_tune, head_jog_speed_deg_s), 0.0f, 230.0f},
            {"neck_pos_kp", offsetof(Robot::Robot_set::InfantryTunnel_tune, neck_pos_kp), 0.0f, 300.0f},
            {"neck_ki", offsetof(Robot::Robot_set::InfantryTunnel_tune, neck_ki), 0.0f, 500.0f},
            {"neck_max_torque_nm", offsetof(Robot::Robot_set::InfantryTunnel_tune, neck_max_torque_nm), 0.0f, Config::InfantryTunnel::neck_max_torque_nm},
            {"neck_speed_deg_s", offsetof(Robot::Robot_set::InfantryTunnel_tune, neck_speed_deg_s), 0.0f, Config::InfantryTunnel::neck_speed_deg_s},
            {"neck_accel_deg_s2", offsetof(Robot::Robot_set::InfantryTunnel_tune, neck_accel_deg_s2), 0.0f, Config::InfantryTunnel::neck_accel_deg_s2},
            {"neck_head_ff", offsetof(Robot::Robot_set::InfantryTunnel_tune, neck_head_ff), 0.5f, 1.5f},
            {"neck_gravity_scale", offsetof(Robot::Robot_set::InfantryTunnel_tune, neck_gravity_scale), 0.0f, 1.2f},
            {"head_gravity_scale", offsetof(Robot::Robot_set::InfantryTunnel_tune, head_gravity_scale), 0.0f, 1.2f},
            {"neck_default_gravity_nm", offsetof(Robot::Robot_set::InfantryTunnel_tune, neck_default_gravity_nm), 0.0f, 15.0f},
            {"yaw_pos_kp", offsetof(Robot::Robot_set::InfantryTunnel_tune, yaw_pos_kp), -kGainMax, kGainMax},
            {"yaw_angle_kp", offsetof(Robot::Robot_set::InfantryTunnel_tune, yaw_angle_kp), -kGainMax, kGainMax},
            {"yaw_angle_ki", offsetof(Robot::Robot_set::InfantryTunnel_tune, yaw_angle_ki), -kGainMax, kGainMax},
            {"yaw_angle_kd", offsetof(Robot::Robot_set::InfantryTunnel_tune, yaw_angle_kd), -kGainMax, kGainMax},
            {"yaw_rate_kp", offsetof(Robot::Robot_set::InfantryTunnel_tune, yaw_rate_kp), -kGainMax, kGainMax},
            {"yaw_rate_ki", offsetof(Robot::Robot_set::InfantryTunnel_tune, yaw_rate_ki), -kGainMax, kGainMax},
            {"yaw_rate_kd", offsetof(Robot::Robot_set::InfantryTunnel_tune, yaw_rate_kd), -kGainMax, kGainMax},
            {"yaw_mode_a_mit_kp", offsetof(Robot::Robot_set::InfantryTunnel_tune, yaw_mode_a_mit_kp), 0.f, Hardware::DMProtocol::kDM4310.kp_max},
            {"yaw_mode_a_mit_kd", offsetof(Robot::Robot_set::InfantryTunnel_tune, yaw_mode_a_mit_kd), 0.f, Hardware::DMProtocol::kDM4310.kd_max},
            {"yaw_rate_limit", offsetof(Robot::Robot_set::InfantryTunnel_tune, yaw_rate_limit), 5.f, YawCascade::max_world_rate},
            {"yaw_tau_limit", offsetof(Robot::Robot_set::InfantryTunnel_tune, yaw_tau_limit), .1f, kYawMaxNm},
            {"yaw_ki", offsetof(Robot::Robot_set::InfantryTunnel_tune, yaw_ki), -kGainMax, kGainMax},
            {"yaw_max_torque_nm", offsetof(Robot::Robot_set::InfantryTunnel_tune, yaw_max_torque_nm), 0.0f, kYawMaxNm},
            {"yaw_speed_deg_s", offsetof(Robot::Robot_set::InfantryTunnel_tune, yaw_speed_deg_s), 0.0f, YawCascade::max_world_rate},
            {"yaw_damp_nm_s_per_rad", offsetof(Robot::Robot_set::InfantryTunnel_tune, yaw_damp_nm_s_per_rad), 0.0f, 10.f},
            {"yaw_accel_deg_s2", offsetof(Robot::Robot_set::InfantryTunnel_tune, yaw_accel_deg_s2), 10.0f, YawCascade::max_accel},
            {"yaw_rel_kp", offsetof(Robot::Robot_set::InfantryTunnel_tune, yaw_rel_kp), -kGainMax, kGainMax},
            {"yaw_rel_damp", offsetof(Robot::Robot_set::InfantryTunnel_tune, yaw_rel_damp), 0.0f, 5.f},
            {"yaw_rel_limit_nm", offsetof(Robot::Robot_set::InfantryTunnel_tune, yaw_rel_limit_nm), 0.0f, kYawMaxNm},
            {"yaw_ch0_sign", offsetof(Robot::Robot_set::InfantryTunnel_tune, yaw_ch0_sign), -1.0f, 1.0f},
            {"friction_speed_rad_s", offsetof(Robot::Robot_set::InfantryTunnel_tune, friction_speed_rad_s), 0.0f, 80.0f},
            {"friction_ready_ratio", offsetof(Robot::Robot_set::InfantryTunnel_tune, friction_ready_ratio), 0.3f, 1.05f},
            {"trigger_speed_rad_s", offsetof(Robot::Robot_set::InfantryTunnel_tune, trigger_speed_rad_s), 0.0f, 30.0f},
            {"trigger_jam_speed_rad_s", offsetof(Robot::Robot_set::InfantryTunnel_tune, trigger_jam_speed_rad_s), 0.0f, 10.0f},
            {"trigger_jam_torque_nm", offsetof(Robot::Robot_set::InfantryTunnel_tune, trigger_jam_torque_nm), 0.0f, 10.0f},
            {"trigger_jam_detect_s", offsetof(Robot::Robot_set::InfantryTunnel_tune, trigger_jam_detect_s), 0.02f, 1.0f},
            {"trigger_jam_back_speed_rad_s", offsetof(Robot::Robot_set::InfantryTunnel_tune, trigger_jam_back_speed_rad_s), 0.0f, 30.0f},
            {"trigger_jam_back_time_s", offsetof(Robot::Robot_set::InfantryTunnel_tune, trigger_jam_back_time_s), 0.0f, 1.0f},
            {"head_pos_ki", offsetof(Robot::Robot_set::InfantryTunnel_tune, head_pos_ki), 0.0f, 30.0f},
            {"head_motor_kd", offsetof(Robot::Robot_set::InfantryTunnel_tune, head_motor_kd), 0.f, Hardware::DMProtocol::kDM4310.kd_max},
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
            "imu_pitch_rate_deg_s",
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
            "pitch_plan_deg_s", "head_mit_vel_deg_s", "yc_simple", "pitch_target_deg", "yc_continuous",
            "s2_friction_mode", "friction_on", "yaw_mode_a_mit_kp", "yaw_mode_a_mit_kd",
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

        std::string build_par_line(const Robot::Robot_set::InfantryTunnel_tune &t) {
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
            out += '\n';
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
                std::lock_guard lock(rs.infantry_tunnel_mtx);
                if (last_lock != rs.lock_count) {
                    last_lock = event = rs.lock_count;
                    line = rs.last_lock_reason;
                }
                addi(rs.infantry_tunnel_state);
                addi(rs.infantry_tunnel_armed ? 1 : 0);
                addi(rs.infantry_tunnel_homing ? 1 : 0);
                addi(rs.infantry_tunnel_drive ? 1 : 0);
                addi(rs.infantry_tunnel_shoot_allowed ? 1 : 0);
                addi(rs.infantry_tunnel_shoot.trigger ? 1 : 0);
                addi(static_cast<long>(rs.infantry_tunnel_mode));
                addi(rs.infantry_tunnel_neck_state);
                addi(rs.infantry_tunnel_homing_step);
                addi(rs.infantry_tunnel_fault ? 1 : 0);
                for (int i = 0; i < 5; ++i) add(rs.infantry_tunnel_rc_ch[i]);
                addi(rs.infantry_tunnel_rc_s1);
                addi(rs.infantry_tunnel_rc_s2);
                addi(rs.infantry_tunnel_rc_ok ? 1 : 0);
                for (int i = 0; i < 4; ++i) add(rs.infantry_tunnel_chassis_tgt[i]);
                for (int i = 0; i < 4; ++i) add(rs.infantry_tunnel_chassis_meas[i]);
                for (int i = 0; i < 4; ++i) addi(rs.infantry_tunnel_chassis_cur[i]);
                add(rs.infantry_tunnel_follow_rel_deg);
                add(rs.infantry_tunnel_follow_w_mps);
                for (int i = 0; i < 2; ++i) {
                    add(rs.infantry_tunnel_fric_meas[i]);
                    addi(rs.infantry_tunnel_fric_cur[i]);
                    addi(rs.infantry_tunnel_fric_temp[i]);
                }
                add(rs.infantry_tunnel_trigger_target);
                add(rs.infantry_tunnel_trigger_vel);
                add(rs.infantry_tunnel_trigger_torque);
                addi(rs.infantry_tunnel_trigger_status);
                addi(rs.infantry_tunnel_trigger_temp_mos);
                addi(rs.infantry_tunnel_trigger_temp_rot);
                addi(rs.infantry_tunnel_trigger_jam_state);
                addi(rs.infantry_tunnel_trigger_jam_retries);
                add(rs.infantry_tunnel_neck_actual_deg);
                add(rs.infantry_tunnel_neck_target_deg);
                add(rs.infantry_tunnel_neck_cmd_deg);
                add(rs.infantry_tunnel_neck_torque);
                addi(rs.infantry_tunnel_neck_status);
                add(rs.infantry_tunnel_head_actual_deg);
                add(rs.infantry_tunnel_head_target_deg);
                add(rs.infantry_tunnel_head_cmd_deg);
                add(rs.infantry_tunnel_head_torque);
                addi(rs.infantry_tunnel_head_status);
                add(rs.infantry_tunnel_yaw_actual_deg);
                add(rs.infantry_tunnel_yaw_rel_deg);
                add(rs.infantry_tunnel_yaw_target_deg);
                add(rs.infantry_tunnel_yaw_cmd_deg);
                add(rs.infantry_tunnel_yaw_torque);
                addi(rs.infantry_tunnel_yaw_status);
                addi(rs.infantry_tunnel_imu_ok ? 1 : 0);
                add(rs.infantry_tunnel_imu_pitch_deg);
                add(rs.infantry_tunnel_imu_roll_deg);
                add(rs.infantry_tunnel_imu_yaw_deg);
                add(rs.infantry_tunnel_gravity_hold_nm);
                add(rs.infantry_tunnel_preload_nm);
                add(0.f); // 兼容旧版 Hold 修正列
                addi(rs.infantry_tunnel_neck_frozen ? 1 : 0);
                addi(rs.infantry_tunnel_level_paused ? 1 : 0);
                addi(rs.infantry_tunnel_friction_ready ? 1 : 0);
                addi(rs.wheel_bench.enabled);
                addi(rs.wheel_bench.ready);
                addi(rs.wheel_bench.wheel);
                add(rs.wheel_bench.speed);
                addi(rs.infantry_tunnel_chassis_ok);
                for (auto v : rs.wheel_feedback) addi(v);
                for (auto v : rs.wheel_rpm) addi(v);
                for (auto v : rs.wheel_temp) addi(v);
                for (auto v : rs.wheel_p) add(v);
                for (auto v : rs.wheel_i) add(v);
                add(rs.infantry_tunnel_yaw_world_deg);
                add(rs.infantry_tunnel_yaw_world_target_deg);
                addi(rs.infantry_tunnel_yaw_world_control ? 1 : 0);
                add(rs.yaw_velocity_deg_s);
                add(rs.yaw_world_rate_deg_s);
                add(rs.yaw_target_rate_deg_s);
                add(rs.yaw_error_deg);
                add(rs.yaw_tff_nm);
                add(rs.yaw_integral_nm);
                addi(rs.rearm_blocked);
                addi(rs.lock_count);
                add(rs.lock_yaw_velocity_deg_s);
                auto t = rs.infantry_tunnel_tune;
                if (rs.yaw_cascade.mode_a_mit || (rs.infantry_tunnel_armed && !rs.infantry_tunnel_yaw_world_control))
                    t.use_relative_yaw(rs.yaw_cascade.mode_a_mit);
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
                add(rs.infantry_tunnel_imu_pitch_rate_deg_s);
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
                add(c.goal);
                add(c.stick_rate);
                add(c.rate_error);
                addi(c.saturated);
                add(t.yaw_angle_kp);
                add(t.yaw_rate_kp);
                add(t.yaw_rate_ki);
                add(t.yaw_rate_limit);
                add(t.yaw_tau_limit);
                // Legacy channels remain in place for old scope clients.
                addi(0); // yaw_release_brake
                addi(0); // retired ID7 trip threshold
                addi(0); // yaw_over_ms
                add(c.osc_amp);
                add(c.osc_period);
                add(t.yaw_angle_ki);
                add(t.yaw_angle_kd);
                add(t.yaw_rate_kd);
                add(c.angle_integral);
                add(c.angle_d);
                add(c.rate_d_nm);
                addi(0); // retired ID7 trip threshold
                add(c.osc_center);
                add(c.osc_ff);
                addi(0); // yc_rel_limited
                add(c.rotor.diff);
                addi(c.rotor.diff_valid);
                add(rs.yaw_velocity_deg_s); // yc_id7_pred_deg_s mirrors raw feedback
                add(0); // yc_rel_budget_deg_s
                add(1); // yc_torque_scale
                add(c.output_limit);
                addi(0); // yc_reverse_brake
                add(1); // yc_follow_scale
                add(rs.lock_yaw_trip_deg_s);
                add(rs.lock_yaw_world_deg_s);
                add(rs.lock_yaw_pred_deg_s);
                add(rs.lock_yaw_diff_deg_s);
                addi(rs.lock_yaw_diff_valid);
                add(rs.pitch_plan_deg_s);
                add(rs.head_mit_vel_deg_s);
                addi(1); // yc_simple
                add(rs.pitch_target_deg);
                addi(!rs.yaw_sweep.enabled && !rs.wheel_bench.enabled); // yc_continuous
                addi(rs.infantry_tunnel_normal_controls());
                addi(rs.infantry_tunnel_shoot.friction);
                add(t.yaw_mode_a_mit_kp);
                add(t.yaw_mode_a_mit_kd);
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
                std::lock_guard lock(rs.infantry_tunnel_mtx);
                if (rs.yaw_sweep.enabled || rs.wheel_bench.enabled || rs.infantry_tunnel_fault) {
                    reply = "ERR yaw cascade unavailable\n";
                } else {
                    const auto now = Gimbal::InfantryTunnelYaw::Cascade::Clock::now();
                    reply = rs.yaw_cascade.command(line,now,std::chrono::duration<double>(now - t0).count());
                }
                return true;
            }
            if (std::strcmp(cmd, "WHEEL") == 0 || std::strcmp(cmd, "WKEEP") == 0 ||
                std::strcmp(cmd, "WSTOP") == 0) {
                std::lock_guard lock(rs.infantry_tunnel_mtx);
                const auto now = Chassis::WheelBench::Clock::now();
                reply = rs.wheel_bench.command(line, now, std::chrono::duration<double>(now - t0).count(),
                    std::min(Config::InfantryTunnel::bench_wheel_mps, rs.infantry_tunnel_tune.chassis_max_wheel_mps));
                return true;
            }
            if (std::strcmp(cmd, "YFINE") == 0 || std::strcmp(cmd, "YSTART") == 0 || std::strcmp(cmd, "YFSTART") == 0 ||
                std::strcmp(cmd, "YKEEP") == 0 ||
                std::strcmp(cmd, "YSTOP") == 0) {
                std::lock_guard lock(rs.infantry_tunnel_mtx);
                const auto now = Chassis::WheelBench::Clock::now();
                reply = rs.yaw_sweep.command(line, now, std::chrono::duration<double>(now - t0).count());
                return true;
            }
            if (std::strcmp(cmd, "PING") == 0) {
                reply = "PONG\n";
                return true;
            }
            if (std::strcmp(cmd, "GET") == 0) {
                Robot::Robot_set::InfantryTunnel_tune t{};
                {
                    std::lock_guard lock(rs.infantry_tunnel_mtx);
                    t = rs.infantry_tunnel_tune;
                }
                reply = build_par_line(t);
                return true;
            }
            if (std::strcmp(cmd, "ESTOP") == 0) {
                std::lock_guard lock(rs.infantry_tunnel_mtx);
                rs.wheel_bench.stop();
                rs.wheel_bench.ready = false;
                rs.yaw_sweep.stop("GUI emergency stop");
                rs.yaw_cascade.hold();
                if (!rs.infantry_tunnel_fault) {
                    rs.infantry_tunnel_fault = true;
                    rs.infantry_tunnel_fault_reason = "GUI emergency stop";
                }
                rs.infantry_tunnel_shoot = {};
                rs.infantry_tunnel_shoot_allowed = false;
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
                        std::lock_guard lock(rs.infantry_tunnel_mtx);
                        char *base = reinterpret_cast<char *>(&rs.infantry_tunnel_tune);
                        const float fv = static_cast<float>(value);
                        std::memcpy(base + f.offset, &fv, sizeof(float));
                        if (std::strcmp(name, "chassis_kp") == 0) {
                            for (auto &kp : rs.infantry_tunnel_tune.wheel_kp) kp = fv;
                        } else if (std::strcmp(name, "chassis_ki") == 0) {
                            for (auto &ki : rs.infantry_tunnel_tune.wheel_ki) ki = fv;
                        }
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
            std::string init = "HELLO infantry_tunnel-scope 1\n";
            init += channels_line;
            {
                Robot::Robot_set::InfantryTunnel_tune t{};
                {
                    std::lock_guard lock(robot->infantry_tunnel_mtx);
                    t = robot->infantry_tunnel_tune;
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
                std::lock_guard lock(robot->infantry_tunnel_mtx);
                robot->wheel_bench.stop();
                robot->yaw_sweep.stop("ID7 TCP disconnected");
                robot->yaw_cascade.disconnect();
            }
            ::close(cfd);
            LOG_INFO("ScopeServer: client disconnected\n");
        }
    }
}  // namespace IO
