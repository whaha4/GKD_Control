#include "gimbal/gimbal_temp.hpp"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <fstream>
#include <iomanip>
#include <mutex>
#include <sys/stat.h>

#include "UI.hpp"
#include "control/ramp.hpp"
#include "gimbal/gimbal_config.hpp"
#include "macro_helpers.hpp"
#include "referee_runtime.hpp"
#include "robot_controller.hpp"
#include "robot_type_config.hpp"
#include "serial/serial.h"
#include "types.hpp"
#include "user_lib.hpp"
#include "utils.hpp"
#include <cmath>
#include <ctime>
#include <cstring>

#ifndef CONFIG_INFANTRY_TUNNEL
namespace {

std::mutex g_imu_log_mtx;
std::once_flag g_imu_log_once;
std::ofstream g_imu_log_ofs;
std::chrono::steady_clock::time_point g_imu_log_t0;
std::chrono::steady_clock::time_point g_imu_log_last;

void imu_log_init() {
    // Resolve relative to current working directory (normally project root when running).
    ::mkdir("../../../../log", 0755);  // ignore EEXIST and other non-fatal errors
    g_imu_log_ofs.open("../../../../log/imu.txt", std::ios::out | std::ios::trunc);
    if (g_imu_log_ofs.is_open()) {
        g_imu_log_ofs << "# t_s,id,pitch_set_rad,yaw_set_rad,pitch_rad,yaw_rad,"
                         "pitch_rate_rad_s,yaw_rate_rad_s\n";
        g_imu_log_ofs << std::fixed << std::setprecision(6);
    }
    g_imu_log_t0 = std::chrono::steady_clock::now();
    g_imu_log_last = g_imu_log_t0;
}

void imu_log_write(
    int gimbal_id,
    float pitch_set_rad,
    float yaw_set_rad,
    float pitch_rad,
    float yaw_rad,
    float pitch_rate_rad_s,
    float yaw_rate_rad_s) {
    std::call_once(g_imu_log_once, imu_log_init);
    if (!g_imu_log_ofs.is_open()) {
        return;
    }

    const auto now = std::chrono::steady_clock::now();
    std::lock_guard<std::mutex> lk(g_imu_log_mtx);
    // Default: ~100Hz logging (adjust if needed).
    if (now - g_imu_log_last < std::chrono::milliseconds(10)) {
        return;
    }
    g_imu_log_last = now;

    const double t_s =
        std::chrono::duration_cast<std::chrono::duration<double>>(now - g_imu_log_t0).count();
    g_imu_log_ofs << t_s << "," << gimbal_id << "," << pitch_set_rad << ","
                  << yaw_set_rad << "," << pitch_rad << "," << yaw_rad << ","
                  << pitch_rate_rad_s << "," << yaw_rate_rad_s << "\n";
    // Keep data visible even if the process exits unexpectedly during debug.
    g_imu_log_ofs.flush();
}
}  // namespace
#endif

namespace Gimbal
{
    namespace {
#ifndef CONFIG_INFANTRY_TUNNEL
        constexpr auto kAutoAimTimeout = std::chrono::milliseconds(300);
#else
        constexpr float kInfantryTunnelRad2Deg = 57.29577951308232f;

        // Select the nearest whole turn whose absolute MIT position is representable.
        float nearest_yaw_zero_deg(float relative_deg) {
            const float zero = std::round(relative_deg / 360.f) * 360.f;
            const float position = Config::InfantryTunnel::yaw_zero_deg + zero;
            constexpr float pmax_deg = Hardware::DMProtocol::kDM4310.pmax * kInfantryTunnelRad2Deg;
            return std::abs(position) > pmax_deg ? zero - std::copysign(360.f, position) : zero;
        }
#endif
    }  // namespace

    GimbalT::GimbalT(const GimbalConfig &config)
        : config(config),
#ifdef CONFIG_INFANTRY_TUNNEL
          neck_motor(config.infantry_tunnel_neck_motor_config.value()),
          head_motor(config.infantry_tunnel_head_motor_config.value()),
          yaw_motor(config.infantry_tunnel_yaw_motor_config.value()),
          imu(config.imu_serial_port),
#else
          imu_yaw(config.imu_serial_port),
          imu_pitch(config.imu_serial_port_pitch.empty() ? config.imu_serial_port
                                                        : config.imu_serial_port_pitch),
#ifdef CONFIG_INFANTRY
          yaw_motor(config.yaw_motor_config.can_name_,
                    config.yaw_motor_config.id_,
                    config.yaw_command_header),
#else
          yaw_motor(config.yaw_motor_config),
#endif
          pitch_motor(config.pitch_motor_config),
          another_yaw_set(nullptr),
          another_pitch_set(nullptr),
#endif
          shoot(config.shoot_config) {
#ifndef CONFIG_INFANTRY_TUNNEL
        receive_auto_aim = std::chrono::steady_clock::now();
#endif
    }

    void GimbalT::init(const std::shared_ptr<Robot::Robot_set> &robot) {
        robot_set = robot;
        shoot.init(robot);
        const bool first = config.gimbal_id == 1;
        yaw_set = first ? &robot_set->gimbalT_1_yaw_set : &robot_set->gimbalT_2_yaw_set;
        pitch_set = first ? &robot_set->gimbalT_1_pitch_set : &robot_set->gimbalT_2_pitch_set;
        yaw_rela = first ? &robot_set->gimbalT_1_yaw_reletive : &robot_set->gimbalT_2_yaw_reletive;

#ifdef CONFIG_INFANTRY_TUNNEL
        imu.enable();
#else
        another_yaw_set = first ? &robot_set->gimbalT_2_yaw_set : &robot_set->gimbalT_1_yaw_set;
        another_pitch_set = first ? &robot_set->gimbalT_2_pitch_set : &robot_set->gimbalT_1_pitch_set;

        yaw_motor.setCtrl(Pid::PidPosition(config.yaw_rate_pid_config, yaw_gyro)); //速度环     
        pitch_motor.setCtrl(
            Pid::PidPosition(config.pitch_rate_pid_config, pitch_gyro) >>
            Pid::Invert(config.gimbal_motor_dir));

        yaw_relative_pid = Pid::PidRad(config.yaw_relative_pid_config, yaw_relative);
        MUXDEF(
            CONFIG_SENTRY,
            yaw_absolute_pid =
                Pid::PidRad(config.yaw_absolute_pid_config, fake_yaw_abs) >> Pid::Invert(-1),
            yaw_absolute_pid =
                Pid::PidRad(config.yaw_absolute_pid_config, imu_yaw.yaw) ) >> Pid::Invert(-1);   //位置环

        pitch_absolute_pid = Pid::PidRad(config.pitch_absolute_pid_config, imu_pitch.pitch);

        imu_yaw.enable();
        imu_pitch.enable();
        yaw_motor.enable();
        pitch_motor.enable();
#endif

        auto *socket = IO::io<SOCKET>["AUTO_AIM_CONTROL"];
        socket->register_callback_key(config.header, [this](const Robot::Auto_aim_control &vc) {
#ifdef CONFIG_INFANTRY_TUNNEL
            if (!std::isfinite(vc.yaw_set) || !std::isfinite(vc.pitch_set)) return;
            std::unique_lock lock(robot_set->infantry_tunnel_mtx);
            const auto now = std::chrono::steady_clock::now();
            robot_set->expire_vision(now);
            if (!vision_ready || InfantryTunnelSafety::stop_requested.load() ||
                !robot_set->auto_aim_status || robot_set->infantry_tunnel_fault ||
                !robot_set->infantry_tunnel_rc.fresh(RefereeRuntime::now_ms(), Config::InfantryTunnel::rc_timeout_ms)) return;
            robot_set->vision_rx = now;
            robot_set->vision_yaw_rate.observe(now, vc.yaw_set * kInfantryTunnelRad2Deg);
            robot_set->is_aiming = true;
#else
            receive_auto_aim = std::chrono::steady_clock::now();
            if (!robot_set->auto_aim_status || robot_set->mode == Types::ROBOT_MODE::ROBOT_INIT) return;
            robot_set->set_mode(Types::ROBOT_MODE::ROBOT_FOLLOW_GIMBAL);
            if (vc.fire && ISDEF(CONFIG_SENTRY)) robot_set->shoot_open |= config.gimbal_id;
            if ((robot_set->shoot_open & (3 - config.gimbal_id)) == 0) {
                *another_yaw_set = vc.yaw_set;
                *another_pitch_set = vc.pitch_set;
            }
#endif
            robot_set->cv_fire = vc.fire;
            *yaw_set = vc.yaw_set;
            *pitch_set = vc.pitch_set;
#if defined(CONFIG_INFANTRY_TUNNEL) && defined(__DEBUG__)
            lock.unlock();
            LOG_INFO("Vision RX: yaw=%.6f pitch=%.6f fire=%d gimbal=%d\n",
                     vc.yaw_set, vc.pitch_set, vc.fire, config.gimbal_id);
#endif
        });
        socket->add_client(config.header, config.auto_aim_ip, config.auto_aim_port);

#ifdef CONFIG_INFANTRY_TUNNEL
        Hardware::DMMotorManager::register_motor(neck_motor);
        Hardware::DMMotorManager::register_motor(head_motor);
        Hardware::DMMotorManager::register_motor(yaw_motor);
        if (!neck_motor.registered() || !head_motor.registered() || !yaw_motor.registered()) {
            LOG_ERR("Gimbal error: DM motor registration failed (neck=%d head=%d yaw=%d)\n",
                    neck_motor.registered(), head_motor.registered(), yaw_motor.registered());
        }
#else
        std::thread check_auto_aim([this] {
            while (true) {
                if (robot_set->sentry_follow_gimbal) {
                    IFDEF(
                        CONFIG_SENTRY, robot_set->set_mode(Types::ROBOT_MODE::ROBOT_FOLLOW_GIMBAL));
                    continue;
                }
                if (std::chrono::steady_clock::now() - receive_auto_aim > kAutoAimTimeout) {
                    if (robot_set->auto_aim_status || robot_set->cv_fire) {
                        robot_set->shoot_open &= ~config.gimbal_id;
                    }
                    robot_set->cv_fire = false;
                }
                // LOG_INFO("shoot open %d\n", robot_set->shoot_open);
                if (robot_set->shoot_open == 0) {
                    IFDEF(CONFIG_SENTRY, robot_set->set_mode(Types::ROBOT_MODE::ROBOT_SEARCH));
                }
                UserLib::sleep_ms(10);
            }
        });

        check_auto_aim.detach();
#endif
    }

    void GimbalT::init_task() {
#ifdef CONFIG_INFANTRY_TUNNEL
        const auto t0 = std::chrono::steady_clock::now();
        while (true) {
            update_data();
            if (sample.has_gyro && sample.has_euler && !neck_motor.offline() &&
                !head_motor.offline() && !yaw_motor.offline()) break;
            if (std::chrono::steady_clock::now() - t0 > std::chrono::seconds(3)) {
                LOG_ERR("Gimbal error: init timeout, gyro_valid=%d euler_valid=%d neck_offline=%d head_offline=%d yaw_offline=%d\n",
                        sample.has_gyro, sample.has_euler, neck_motor.offline(), head_motor.offline(),
                        yaw_motor.offline());
                break;
            }
            UserLib::sleep_ms(5);
        }
        return;
#else
        static int delta = 0;
        while ((imu_yaw.offline() && imu_pitch.offline()) || yaw_motor.offline() || pitch_motor.offline()) {
#ifdef CONFIG_INFANTRY
            static auto last_yaw_probe = std::chrono::steady_clock::now() - std::chrono::milliseconds(100);
            const auto now = std::chrono::steady_clock::now();
            if (yaw_motor.offline() && now - last_yaw_probe >= std::chrono::milliseconds(50)) {
                yaw_motor.run();
                yaw_motor.request_status_2();
                last_yaw_probe = now;
            }
#endif
            UserLib::sleep_ms(Config::GIMBAL_CONTROL_TIME);
            LOG_INFO(
                "status: imu_yaw:%s | imu_pitch:%s | yaw:%s | pitch:%s\n",
                (imu_yaw.offline() == 1) ? "off" : "on",
                (imu_pitch.offline() == 1) ? "off" : "on",
                (yaw_motor.offline() == 1) ? "off" : "on",
                (pitch_motor.offline() == 1) ? "off" : "on");
            delta++;
            if (delta > 1000)
                exit(-1);
        }

        while (robot_set->inited != Types::Init_status::INIT_FINISH) {
            update_data();
            if (config.gimbal_id == 2) {
                robot_set->inited |= 1 << 1;
            }

            0.f >> yaw_relative_pid >> yaw_motor;
            0.f >> pitch_absolute_pid >> pitch_motor;

            if (fabs(yaw_relative) < Config::GIMBAL_INIT_EXP &&
                fabs(imu_pitch.pitch) < Config::GIMBAL_INIT_EXP) {
                init_stop_times += 1;
            } else {
                init_stop_times = 0;
            }

            MUXDEF(CONFIG_SENTRY, *yaw_set = robot_set->gimbal_sentry_yaw, *yaw_set = imu_yaw.yaw);
            *pitch_set = 0;

            if (init_stop_times >= Config::GIMBAL_INIT_STOP_TIME) {
                if (config.gimbal_id == 1)
                    robot_set->inited |= 1;
                else
                    robot_set->inited |= 1 << 1;
            }
            UserLib::sleep_ms(config.ControlTime);
        }
#endif
    }

    void GimbalT::update_data() {
#ifdef CONFIG_INFANTRY_TUNNEL
        sample = imu.snapshot(Config::InfantryTunnel::imu_timeout_s);
        const float gx = sample.gyro[0] - (gyro_bias_ready ? gyro_bias[0] : 0.0f);
        const float gy = sample.gyro[1] - (gyro_bias_ready ? gyro_bias[1] : 0.0f);
        const float gz = sample.gyro[2] - (gyro_bias_ready ? gyro_bias[2] : 0.0f);
        // ZYX 旋转矩阵第三行。只将机体系角速度投影到世界竖直轴，不累加航向。
        const float cp = std::cos(sample.pitch);
        yaw_gyro = -std::sin(sample.pitch) * gx +
                   cp * (std::sin(sample.roll) * gy + std::cos(sample.roll) * gz);
#else
        if (imu_yaw.offline() && !imu_pitch.offline()) {
            imu_yaw.yaw = imu_pitch.yaw;
            imu_yaw.pitch = imu_pitch.pitch;
            imu_yaw.roll = imu_pitch.roll;
            imu_yaw.yaw_rate = imu_pitch.yaw_rate;
            imu_yaw.pitch_rate = imu_pitch.pitch_rate;
            imu_yaw.roll_rate = imu_pitch.roll_rate;
        }
        yaw_relative = UserLib::rad_format(
        Config::M9025_ECD_TO_RAD *
        ((fp32)yaw_motor.motor_measure.ecd - Config::GIMBAL3_YAW_OFFSET_ECD));
        yaw_gyro = (std::cos(imu_pitch.pitch) * imu_yaw.yaw_rate -
                    std::sin(imu_pitch.pitch) * imu_yaw.roll_rate);
        pitch_gyro = imu_pitch.pitch_rate;

        // auto newYawOffSet = static_cast<uint16_t>(yaw_motor.motor_measure.ecd);
        // LOG_INFO("newYawOffSet: %u\n", newYawOffSet);
        // gimbal sentry follow needs
        // LOG_INFO("imu.pitch:%f | pitch_set:%f\n", imu_pitch.pitch, robot_set->gimbalT_1_pitch_set);        //  LOG_INFO("imu.yaw:%f\n", imu_yaw.yaw);
        // LOG_INFO("imu.yaw:%f | yaw_set:%f\n", imu_yaw.yaw, robot_set->gimbalT_1_yaw_set);
        // LOG_INFO("imu.pitch_rate:%f\n", imu.pitch_rate);
        // LOG_INFO("imu.yaw_rate:%f\n", imu_yaw.yaw_rate);
        // 画图脚本scripts/draw_imu.py
        imu_log_write(
            config.gimbal_id,
            *pitch_set,
            *yaw_set,
            imu_pitch.pitch,
            imu_yaw.yaw,
            imu_pitch.pitch_rate,
            imu_yaw.yaw_rate);
        *yaw_rela = yaw_relative;
        fake_yaw_abs = robot_set->gimbal_sentry_yaw - yaw_relative;
#endif
    }

#ifdef CONFIG_INFANTRY_TUNNEL
    float GimbalT::infantry_tunnel_neck_deg() const {
        return neck_motor.feedback().data.position * kInfantryTunnelRad2Deg;
    }

    float GimbalT::infantry_tunnel_yaw_rel_deg(float position_rad) const {
        return position_rad * kInfantryTunnelRad2Deg - Config::InfantryTunnel::yaw_zero_deg;
    }

    bool GimbalT::infantry_tunnel_imu_pitch_deg(float &pitch_deg) const {
        if (!sample.has_gyro || !sample.has_euler) {
            return false;
        }
        // 回平、保角和遥测直接取 IMU 0x03 的 Pitch。
        pitch_deg = sample.pitch * kInfantryTunnelRad2Deg;
        return std::isfinite(pitch_deg);
    }

    void GimbalT::infantry_tunnel_reset_bias_accum() {
        gyro_bias_sum[0] = gyro_bias_sum[1] = gyro_bias_sum[2] = 0.0f;
        gyro_bias_n = 0;
        gyro_bias_ready = false;
    }

    void GimbalT::infantry_tunnel_collect_bias() {
        if (!sample.has_gyro) {
            return;
        }
        float mag2 = 0.0f;
        for (int i = 0; i < 3; ++i) {
            mag2 += sample.gyro[i] * sample.gyro[i];
        }
        // 颈部/头部在失能后下落或有人晃动时，不把运动角速度算进零偏
        const float limit = Config::InfantryTunnel::gyro_calib_max_rad_s;
        if (mag2 > limit * limit) {
            return;
        }
        for (int i = 0; i < 3; ++i) {
            gyro_bias_sum[i] += sample.gyro[i];
        }
        ++gyro_bias_n;
    }

    void GimbalT::infantry_tunnel_finish_bias() {
        if (gyro_bias_n >= 10) {
            for (int i = 0; i < 3; ++i) {
                gyro_bias[i] = gyro_bias_sum[i] / static_cast<float>(gyro_bias_n);
            }
            pitch_bias_y = gyro_bias[1];
            pitch_bias_z = gyro_bias[2];
        } else {
            // 样本不足（一直在动）：保留上次零偏，避免把运动角速度写成零偏
            LOG_ERR("Gimbal error[Gyro]: insufficient samples (%d)\n", gyro_bias_n);
        }
        gyro_bias_ready = true;
    }

    void GimbalT::infantry_tunnel_update_world_yaw(float dt) {
        if (!yaw_world_valid || !sample.has_gyro || !sample.has_euler) {
            return;
        }
        yaw_world_deg = sample.yaw * kInfantryTunnelRad2Deg;
        yaw_rate_sensor.update(yaw_gyro, dt);
    }

    void GimbalT::infantry_tunnel_update_pitch_rate(float dt) {
        using namespace Config::InfantryTunnel;
        if (!sample.has_gyro || !sample.has_euler || !(dt > 0.0f)) {
            pitch_rate_deg_s = 0.f;
            return;
        }
        // 保留静止时陀螺零偏校准，仅修正速度反馈。
        const auto head_fb = head_motor.feedback();
        const float head_vel = head_fb.data.velocity;
        const float neck_vel = neck_motor.feedback().data.velocity;
        const float yaw_vel = yaw_motor.feedback().data.velocity;
        if (!static_lp_valid) {
            head_vel_lp = std::isfinite(head_vel) ? head_vel : 0.0f;
            neck_vel_lp = std::isfinite(neck_vel) ? neck_vel : 0.0f;
            yaw_vel_lp = std::isfinite(yaw_vel) ? yaw_vel : 0.0f;
            for (int i = 0; i < 3; ++i) gyro_lp[i] = sample.gyro[i];
            static_lp_valid = true;
        } else {
            const float alpha_lp = dt / (0.08f + dt);
            if (std::isfinite(head_vel)) head_vel_lp += alpha_lp * (head_vel - head_vel_lp);
            if (std::isfinite(neck_vel)) neck_vel_lp += alpha_lp * (neck_vel - neck_vel_lp);
            if (std::isfinite(yaw_vel)) yaw_vel_lp += alpha_lp * (yaw_vel - yaw_vel_lp);
            for (int i = 0; i < 3; ++i) gyro_lp[i] += alpha_lp * (sample.gyro[i] - gyro_lp[i]);
        }
        bool wheels_still = true;
        bool firing = false;
        if (robot_set) {
            std::lock_guard lock(robot_set->infantry_tunnel_mtx);
            for (int i = 0; i < 4; ++i) {
                const float v = robot_set->infantry_tunnel_chassis_meas[i];
                if (!std::isfinite(v) || std::abs(v) > 0.02f) {
                    wheels_still = false;
                    break;
                }
            }
            firing = Config::InfantryTunnel::feeder_output_enabled &&
                     (robot_set->infantry_tunnel_shoot.trigger || std::abs(robot_set->infantry_tunnel_trigger_torque) > 0.5f);
        } else {
            wheels_still = false;
        }
        // 发射期间及结束后 2 s 对角速度做 9 拍滑动平均。
        const float gy = sample.gyro[1] - (gyro_bias_ready ? pitch_bias_y : 0.0f);
        const float gz = sample.gyro[2] - (gyro_bias_ready ? pitch_bias_z : 0.0f);
        const float roll = sample.roll;
        const float pitch_rate = gy * std::cos(roll) - gz * std::sin(roll);
        const float raw_rate_deg = pitch_rate * kInfantryTunnelRad2Deg;
        if (!pitch_rate_hist_ready) {
            pitch_rate_hist.fill(raw_rate_deg);
            pitch_rate_hist_ready = true;
            pitch_rate_hist_i = 0;
        } else {
            pitch_rate_hist[pitch_rate_hist_i] = raw_rate_deg;
            pitch_rate_hist_i = (pitch_rate_hist_i + 1) % pitch_rate_hist.size();
        }
        float filtered_rate_deg = 0.0f;
        for (float rate : pitch_rate_hist) filtered_rate_deg += rate;
        filtered_rate_deg /= static_cast<float>(pitch_rate_hist.size());
        fire_quiet_s = firing ? 2.0f : std::max(0.0f, fire_quiet_s - dt);
        if (fire_quiet_s > 0.0f) {
            // 摩擦轮/拨弹持续转动时振动会让陀螺有约 0.05~0.1°/s 的慢零偏，噪声滤波滤不掉；
            // 用 4310 编码器位置差分（不用量化很粗的速度反馈）作慢参考估出零偏并扣除
            // （只校准角速度，不改变角度读数）。
            // 但头部在动（换角度/推杆）时绝不能用编码器差分去改零偏：滤波器与编码器的
            // 相位差会被当成零偏，换角度时零偏可冲到几 °/s，把真实转动抵掉，外环就会
            // 过冲并慢慢来回晃。只在编码器确认头部静止一段时间后才慢校零偏，运动中冻结。
            const float pos_rad = head_fb.data.position;
            if (!fire_filter_active) {
                fire_enc_pos_rad = pos_rad;
                fire_enc_rate_deg_s = 0.f;
                // 已扣除 Pitch 静态零偏，这里只学振动带来的附加慢零偏。
                fire_gyro_bias_deg_s = 0.f;
                fire_still_s = 0.f;
                fire_filter_active = true;
            } else if (dt > 0.f) {
                const float inst_rate =
                    (pos_rad - fire_enc_pos_rad) * kInfantryTunnelRad2Deg / dt;
                fire_enc_pos_rad = pos_rad;
                fire_enc_rate_deg_s += dt / (0.25f + dt) * (inst_rate - fire_enc_rate_deg_s);
                if (std::abs(fire_enc_rate_deg_s) < 0.35f) {
                    fire_still_s += dt;
                } else {
                    fire_still_s = 0.0f;
                }
                if (fire_still_s >= 0.4f && std::abs(filtered_rate_deg) < 1.5f) {
                    const float enc_pitch_rate_deg = pitch_sign * fire_enc_rate_deg_s;
                    const float bias_sample = filtered_rate_deg - enc_pitch_rate_deg;
                    fire_gyro_bias_deg_s += dt / (1.0f + dt) * (bias_sample - fire_gyro_bias_deg_s);
                    fire_gyro_bias_deg_s = std::clamp(fire_gyro_bias_deg_s, -1.0f, 1.0f);
                }
            }
            pitch_rate_deg_s = filtered_rate_deg - fire_gyro_bias_deg_s;
        } else {
            fire_filter_active = false;
            fire_gyro_bias_deg_s = 0.0f;
            fire_still_s = 0.0f;
            pitch_rate_deg_s = raw_rate_deg;
        }
        // Yaw 始终按相同的静止条件校偏，不受 Pitch 发射窗口影响。
        const float gyro_lp_norm2 = gyro_lp[0] * gyro_lp[0] + gyro_lp[1] * gyro_lp[1] +
                                    gyro_lp[2] * gyro_lp[2];
        const bool still = wheels_still && std::isfinite(head_vel) &&
                           std::isfinite(neck_vel) && std::isfinite(yaw_vel) &&
                           std::abs(head_vel_lp) < 0.020f && std::abs(neck_vel_lp) < 0.020f &&
                           std::abs(yaw_vel_lp) < 0.020f && std::abs(head_vel) < 0.08f &&
                           std::abs(neck_vel) < 0.06f && std::abs(yaw_vel) < 0.04f &&
                           gyro_lp_norm2 < 0.020f * 0.020f;
        if (still) {
            const float alpha_bias = dt / (0.08f + dt);
            const auto correct_bias = [alpha_bias](float raw, float &bias) {
                // 运动开始的瞬间原始陀螺会突变，先排除掉，防止把真实转动学成零偏
                if (std::abs(raw - bias) < 0.12f) bias += alpha_bias * (raw - bias);
            };
            for (int i = 0; i < 3; ++i) correct_bias(sample.gyro[i], gyro_bias[i]);
            if (!fire_filter_active) {
                correct_bias(sample.gyro[1], pitch_bias_y);
                correct_bias(sample.gyro[2], pitch_bias_z);
            }
            gyro_bias_ready = true;
        }
    }

    void GimbalT::infantry_tunnel_lock(const char *reason, [[maybe_unused]] float trip_yaw_deg_s,
                                      [[maybe_unused]] float trip_limit) {
#ifndef GKD_MATCH
        const float world_rate = yaw_rate_sensor.filtered * kInfantryTunnelRad2Deg;
        if (!std::isfinite(trip_yaw_deg_s))
            trip_yaw_deg_s = yaw_motor.feedback().data.velocity * kInfantryTunnelRad2Deg;
#endif
        last_position = HeadPosition::Unknown;
        bottom_dwell = {};
        rearm.trip();
        neck_motor.disable();
        head_motor.disable();
        yaw_motor.disable();
        if (reason && *reason) {
            LOG_ERR("Gimbal error: %s\n", reason);
        }
        armed = false;
        infantry_tunnel_state = InfantryTunnelState::Locked;
        homing = false;
        homing_step = HomingStep::Idle;
        mode = 'A';
        neck_state = NeckState::Free;
        neutral_hold = {};
        infantry_tunnel_reset_bias_accum();
        enable_deadline_s = -1.0;
        yaw_target_deg = 0.0f;
        yaw_cmd_deg = 0.0f;
        yaw_loop.reset();
        yaw_world_target_deg = 0.0f;
        yaw_world_control = false;
        pitch_request_deg_s = 0.0f;
        pitch_slow = false;
        pitch_target = {};
        pitch_target_delta_pending = 0.f;
        level_dwell = {};
        neck_plan_accel = 0.f;
        neck_tff_log = head_tff_log = 0.f;
        neck_plan_deg_s = head_plan_deg_s = 0.f;
        neck_mit_vel_rad_s = head_mit_vel_rad_s = 0.f;
        head_command_kd = 0.f;
        neck_tau_est_nm = head_tau_est_nm = 0.f;
        neck_model_nm = head_model_nm = support_blend = 0.f;
        last_neck_dir = 0;
        neck_reversing = false;
        neck_key_dir = 0;
        neck_vel_deg_s = 0.0f;
        neck_integral = 0.0f;
        neck_baseline_valid = false;
        contact_since_s = -1.0;
        gravity_hold_nm = 0.0f;
        preload_nm = 0.0f;
        level_paused = false;
        neck_frozen = false;
        yaw_rate_sensor = {};
        previous_pitch_rad.reset();
        pitch_rate_deg_s = 0.0f;
        pitch_rate_hist_ready = false;
        fire_filter_active = false;
        static_lp_valid = false;
        yaw_world_valid = false;
        auto_aim_active = false;
        auto_aim_yaw_ff_deg_s = 0.f;
        pitch_request_deg = 0.f;
        if (robot_set) {
            std::lock_guard lock(robot_set->infantry_tunnel_mtx);
            vision_ready = false;
            robot_set->clear_vision();
            robot_set->rearm_blocked = true;
#ifndef GKD_MATCH
            // A later shutdown must not overwrite the cause of a latched sweep trip.
            if (robot_set->yaw_sweep.phase != InfantryTunnelYaw::Sweep::aborted) {
                ++robot_set->lock_count;
                robot_set->last_lock_reason = reason && *reason ? reason : "Safety stop";
                robot_set->lock_yaw_velocity_deg_s = trip_yaw_deg_s;
                robot_set->lock_yaw_trip_deg_s = trip_limit;
                robot_set->lock_yaw_world_deg_s = world_rate;
                const auto &motion = robot_set->yaw_cascade.rotor;
                robot_set->lock_yaw_pred_deg_s = trip_yaw_deg_s; // 旧版字段镜像原始反馈
                robot_set->lock_yaw_diff_deg_s = motion.diff;
                robot_set->lock_yaw_diff_valid = motion.diff_valid;
            }
            robot_set->yaw_sweep.locked();
#endif
            robot_set->yaw_cascade.reset();
            robot_set->yaw_tff_nm = 0;
            robot_set->yaw_target_rate_deg_s = 0;
            robot_set->infantry_tunnel_yaw_world_control = false;
            robot_set->follow_rotor_rad_s = 0;
            robot_set->infantry_tunnel_armed = false;
            robot_set->infantry_tunnel_rc.unlocked = false;
            robot_set->infantry_tunnel_homing = false;
            robot_set->infantry_tunnel_drive = false;
            robot_set->infantry_tunnel_shoot_allowed = false;
            robot_set->infantry_tunnel_shoot = {};
            robot_set->infantry_tunnel_fault = false;
            robot_set->infantry_tunnel_fault_reason.clear();
            *yaw_rela = 0.f;
        }
    }

    bool GimbalT::infantry_tunnel_try_arm() {
        using namespace Config::InfantryTunnel;
        bool chassis_ok = false;
        {
            std::lock_guard lock(robot_set->infantry_tunnel_mtx);
            chassis_ok = robot_set->infantry_tunnel_chassis_ok;
        }
        const unsigned missing = (!chassis_ok) | (neck_motor.offline() << 1) |
            (head_motor.offline() << 2) | (yaw_motor.offline() << 3) |
            (!sample.has_gyro << 4) | (!sample.has_euler << 5);
        if (missing != arm_error) {
            arm_error = missing;
            if (missing) LOG_ERR("Gimbal error: missing feedback:%s%s%s%s%s%s\n",
                missing & 1 ? " wheels" : "", missing & 2 ? " neck" : "", missing & 4 ? " head" : "",
                missing & 8 ? " Yaw" : "", missing & 16 ? " IMU gyro" : "", missing & 32 ? " IMU attitude" : "");
        }
        if (missing) {
            return false;
        }
        const float neck_now = infantry_tunnel_neck_deg();
        const float yaw_rel_now = infantry_tunnel_yaw_rel_deg(yaw_motor.feedback().data.position);
        // if (neck_now < neck_min_deg || neck_now > neck_max_deg) {
        //     LOG_ERR("Gimbal error[Neck]: %.2f deg outside limits [%.2f, %.2f]\n", neck_now, neck_min_deg, neck_max_deg);
        // }
        neck_cmd_deg = neck_now;
        neck_target_deg = neck_now;
        previous_pitch_rad = sample.pitch;
        pitch_rate_deg_s = 0.0f;
        pitch_rate_hist_ready = false;
        fire_filter_active = false;
        static_lp_valid = false;
        mode = 'A';
        neck_state = NeckState::Free;
        neck_baseline_valid = false;
        contact_since_s = -1.0;
        gravity_hold_nm = 0.0f;
        preload_nm = 0.0f;
        level_paused = false;
        neck_integral = 0.0f;
        yaw_loop.reset();
        neck_key_dir = 0;
        neck_vel_deg_s = 0.0f;
        pitch_request_deg_s = 0.0f;
        pitch_slow = false;
        pitch_target = {};
        pitch_target_delta_pending = 0.f;
        level_dwell = {};
        neck_plan_accel = 0.f;
        neck_tff_log = head_tff_log = 0.f;
        neck_plan_deg_s = head_plan_deg_s = 0.f;
        neck_mit_vel_rad_s = head_mit_vel_rad_s = 0.f;
        head_command_kd = 0.f;
        neck_tau_est_nm = head_tau_est_nm = 0.f;
        neck_model_nm = head_model_nm = support_blend = 0.f;
        last_neck_dir = 0;
        neck_reversing = false;
        homing_step = HomingStep::Raise;
        homing_pause_since = -1.;
        homing = true;
        neck_frozen = false;
        yaw_target_deg = yaw_rel_now;
        yaw_cmd_deg = yaw_rel_now;
        yaw_rate_sensor = {};
        yaw_world_deg = sample.yaw * kInfantryTunnelRad2Deg;
        yaw_world_valid = true;
        yaw_world_target_deg = yaw_world_deg;
        yaw_world_control = false;

        neck_motor.enable();
        head_motor.enable();
        yaw_motor.enable();
        enable_deadline_s = now_s + enable_timeout_s;
        return true;
    }

    Robot::Robot_set::InfantryTunnel_rc_snapshot GimbalT::infantry_tunnel_read_rc() const {
        std::lock_guard lock(robot_set->infantry_tunnel_mtx);
        return robot_set->infantry_tunnel_rc;
    }

    void GimbalT::infantry_tunnel_park() {
        using namespace Config::InfantryTunnel;
        if (!robot_set->infantry_tunnel_normal_controls() || enable_deadline_s >= 0) {
            infantry_tunnel_lock(nullptr);
            return;
        }
        const float relative = infantry_tunnel_yaw_rel_deg(yaw_motor.feedback().data.position);
        const bool raised = neck_state == NeckState::Hold && mode == 'B';
        const float zero = nearest_yaw_zero_deg(relative);
        if (!raised && !(std::abs(relative - zero) < yaw_home_tolerance_deg)) {
            infantry_tunnel_lock("Parking aborted: yaw off center at low height");
            return;
        }
        bottom_dwell = {};
        park_deadline_s = now_s + InfantryTunnelSafety::park_timeout_s;
        homing = true;
        homing_step = raised ? HomingStep::YawZero : HomingStep::Lower;
        yaw_target_deg = yaw_cmd_deg = raised ? relative : zero;
        yaw_settled_s = -1.;
        pitch_target = {};
        pitch_target_delta_pending = 0.f;
        level_dwell = {};
        neck_frozen = false;
        if (neck_state == NeckState::Approach) {
            neck_state = NeckState::Free;
            neck_cmd_deg = infantry_tunnel_neck_deg();
            neck_vel_deg_s = 0.f;
        }
        infantry_tunnel_publish_shared();
    }

    void GimbalT::infantry_tunnel_homing_step([[maybe_unused]] float dt) {
        using namespace Config::InfantryTunnel;
        pitch_request_deg_s = 0.0f;
        yaw_world_control = false;
        if (park_deadline_s >= 0.) {
            if (now_s >= park_deadline_s) {
                infantry_tunnel_lock("Parking timeout");
                return;
            }
            if (yaw_motor.offline() || yaw_motor.status() != 1 || neck_motor.status() != 1 ||
                head_motor.status() != 1) {
                infantry_tunnel_lock("Parking: invalid motor feedback");
                return;
            }
        }
        if (homing_step == HomingStep::Raise) {
            if (neck_state == NeckState::Free) {
                neck_key_dir = 1;
            } else if (neck_state == NeckState::Approach) {
                neck_key_dir = 0;
            } else if (neck_state == NeckState::Hold) {
                neck_key_dir = 0;
                homing_step = HomingStep::YawZero;
                yaw_settled_s = -1;
            } else {
                neck_key_dir = 0;
            }
        } else if (homing_step == HomingStep::YawZero) {
            neck_key_dir = 0;
            const float zero = nearest_yaw_zero_deg(yaw_target_deg);
#ifndef GKD_MATCH
            if (robot_set->yaw_sweep.enabled || robot_set->wheel_bench.enabled)
                yaw_target_deg = UserLib::Ramp::advance(yaw_target_deg, zero, yaw_home_speed_deg_s * dt);
#endif
            const auto feedback = yaw_motor.feedback();
            const float rel = infantry_tunnel_yaw_rel_deg(feedback.data.position);
            const float velocity = feedback.data.velocity * kInfantryTunnelRad2Deg;
            const bool angle_ok = std::abs(rel - zero) < yaw_home_tolerance_deg;
            const bool target_ok = std::abs(yaw_target_deg - zero) < 0.2f;
            const bool speed_ok = std::abs(velocity) <= 5.0f;
            if (!angle_ok || !target_ok || !speed_ok) {
                yaw_settled_s = -1;
            } else if (yaw_settled_s < 0) {
                yaw_settled_s = now_s;
            } else if (park_deadline_s >= 0. && now_s - yaw_settled_s >= 0.10) {
                yaw_target_deg = yaw_cmd_deg = zero;
                homing_step = HomingStep::Lower;
                mode = 'A';
            }
        } else if (homing_step == HomingStep::Lower) {
            const auto yaw = yaw_motor.feedback();
            if (!(std::abs(infantry_tunnel_yaw_rel_deg(yaw.data.position) - yaw_target_deg) < yaw_home_tolerance_deg)) {
                infantry_tunnel_lock("Parking: yaw moved off center");
                return;
            }
            mode = 'A';
            const float bottom = neck_min_deg + InfantryTunnelPitch::bottom_margin_deg;
            neck_key_dir = neck_state == NeckState::Free && neck_cmd_deg > bottom ? -1 : 0;
        }
    }

    void GimbalT::infantry_tunnel_update_auto_aim(bool is_mode_b_ready) {
        using namespace Config::InfantryTunnel;
        bool active = false;
        float pitch_deg = 0.f;
        {
            std::lock_guard lock(robot_set->infantry_tunnel_mtx);
            vision_ready = armed && !homing && is_mode_b_ready && robot_set->infantry_tunnel_normal_controls();
            const auto now = std::chrono::steady_clock::now();
            if (!vision_ready || InfantryTunnelSafety::stop_requested.load() || robot_set->infantry_tunnel_fault ||
                !robot_set->auto_aim_status || !robot_set->infantry_tunnel_rc.fresh(RefereeRuntime::now_ms(), rc_timeout_ms))
                robot_set->clear_vision();
            else
                robot_set->expire_vision(now);
            active = robot_set->is_aiming;
            auto_aim_yaw_ff_deg_s = 0.f;
            if (active) {
                // 两轴共用同一帧，接收线程在本拍计算期间可以继续收包。
                auto_aim_yaw_deg = *yaw_set * kInfantryTunnelRad2Deg;
                auto_aim_yaw_ff_deg_s = robot_set->vision_yaw_rate.feedforward(
                    now, auto_aim_yaw_ff_gain, auto_aim_yaw_ff_limit_deg_s);
                pitch_deg = std::clamp(*pitch_set * kInfantryTunnelRad2Deg, imu_pitch_min_deg, imu_pitch_max_deg);
            }
            robot_set->infantry_tunnel_auto_aim_active = active;
        }
        if (auto_aim_active && !active) pitch_target.integral_deg_s = 0.f;
        auto_aim_active = active;
        pitch_request_deg = pitch_deg;
    }

    void GimbalT::infantry_tunnel_apply_controls([[maybe_unused]] float ch0, float ch1, int s1, int s2, float dt,
                                       const Robot::Robot_set::InfantryTunnel_tune &tune) {
        using namespace Config::InfantryTunnel;
        if (!armed) {
            infantry_tunnel_update_auto_aim(false);
            return;
        }
        if (homing) {
            infantry_tunnel_update_auto_aim(false);
            infantry_tunnel_homing_step(dt);
            return;
        }
        // 每拍根据开关位置产生升降方向。归位由 homing_step 单独接管。
        // 普通驾驶时 S2 上与中位使用同一套云台控制，专用整定保留原保持档。
        const bool normal = robot_set->infantry_tunnel_normal_controls();
        const bool hold_switch = !normal && s2 == S2_UP;
        const bool freeze = !normal && (s1 == S1_UP || hold_switch);
        const bool lower = !freeze && s2 == S2_DOWN;
        neck_key_dir = 0;
        if (neck_state == NeckState::Release && !lower) {
            neck_state = NeckState::Hold;
            preload_nm = preload_torque_nm;
        }
        if (neck_state == NeckState::Hold) {
            if (lower && mode == 'B') {
                pitch_target = {};
                pitch_target_delta_pending = 0.f;
            }
            mode = lower ? 'A' : 'B';
        }
        const bool cancel = neck_state == NeckState::Approach && (freeze || lower);
        if (cancel || (neck_state == NeckState::Free && freeze && !neck_frozen)) {
            neck_state = NeckState::Free;
            neck_cmd_deg = neck_target_deg = infantry_tunnel_neck_deg();
            neck_integral = neck_vel_deg_s = 0.f;
            neck_baseline_valid = false;
            contact_since_s = -1.;
        }
        neck_frozen = freeze && neck_state == NeckState::Free;
        if (neck_state == NeckState::Free && !freeze) {
            if (s2 == S2_MIDDLE || (normal && s2 == S2_UP)) neck_key_dir = 1;
            else if (lower && neck_cmd_deg > neck_min_deg + InfantryTunnelPitch::bottom_margin_deg)
                neck_key_dir = -1;
        }

        const bool is_mode_b_ready = (mode == 'B' && neck_state == NeckState::Hold);
        infantry_tunnel_update_auto_aim(is_mode_b_ready);
        // 自瞄接管时柄头不降速，摇杆输入由视觉目标替代。
        pitch_slow = !auto_aim_active && ((!normal && s1 == S1_UP) || fire_quiet_s > 0.f);
        // 手柄正方向抬头，仅输出到电机时转换方向。
        if (normal && is_mode_b_ready && !auto_aim_active) {
            const float pitch = std::abs(ch1) <= rc_deadband ? 0.f : ch1 / RC_SCALE * GIMBAL_PITCH_SENSITIVITY;
            pitch_request_deg = std::clamp(pitch * kInfantryTunnelRad2Deg,
                std::max(imu_pitch_min_deg, -0.2f * kInfantryTunnelRad2Deg),
                std::min(imu_pitch_max_deg, 0.275f * kInfantryTunnelRad2Deg));
        }
        pitch_request_deg_s = !normal && is_mode_b_ready && !hold_switch
            ? infantry_tunnel_axis(ch1) * (pitch_slow ? std::min(head_filtered_speed_deg_s, tune.head_jog_speed_deg_s)
                                             : tune.head_jog_speed_deg_s) : 0.f;

#ifndef GKD_MATCH
        // 专用整定和单轮台架保留原来的 5 ms 控制链。
        if (!robot_set->yaw_sweep.enabled && !robot_set->wheel_bench.enabled) return;
        yaw_world_control = is_mode_b_ready;
        if (is_mode_b_ready) {
            if (!yaw_loop.world) {
                yaw_world_target_deg = yaw_world_deg;
                yaw_loop.reset(true);
            }
            const float request = s2 == S2_UP ? 0.0f :
                tune.yaw_ch0_sign * infantry_tunnel_axis(ch0) * tune.yaw_speed_deg_s;
            yaw_world_target_deg = yaw_loop.advance(yaw_world_target_deg, request,
                                                    tune.yaw_accel_deg_s2, dt);
        }
#endif
    }

    void GimbalT::infantry_tunnel_yaw_tick(float dt, const Robot::Robot_set::InfantryTunnel_rc_snapshot &rc,
                                 [[maybe_unused]] const Robot::Robot_set::InfantryTunnel_tune *bench_tune) {
        using namespace Config::InfantryTunnel;
#ifdef GKD_MATCH
        constexpr bool bench = false;
#else
        const bool bench = bench_tune != nullptr;
#endif
        if (!bench && enable_deadline_s >= 0) return;
        const auto fb = yaw_motor.feedback();
        const float rel = infantry_tunnel_yaw_rel_deg(fb.data.position);
        const bool world = mode == 'B' && neck_state == NeckState::Hold && !homing &&
                           yaw_world_valid && (!bench || yaw_world_control);
        const bool zeroing = homing && homing_step == HomingStep::YawZero;

#ifndef GKD_MATCH
        // 台架在 Pitch 完成后使用 5 ms 控制器，整定和归零只修改本拍参数。
        if (bench_tune) {
            auto tune = *bench_tune;
            yaw_world_control = world;
            if (robot_set->yaw_sweep.enabled) {
                const char *failed = nullptr;
                {
                    std::lock_guard lock(robot_set->infantry_tunnel_mtx);
                    const auto &sweep = robot_set->yaw_sweep;
                    if (sweep.active()) {
                        if (sweep.cancel) failed = sweep.cancel;
                        else if (!world) failed = "ID7 world control lost";
                        else if (robot_set->infantry_tunnel_fault) failed = "ID7 robot fault";
                    }
                    if (sweep.phase == InfantryTunnelYaw::Sweep::running) {
                        sweep.override_gains(tune);
                        yaw_world_target_deg = sweep.target;
                        yaw_loop.rate = sweep.rate;
                    }
                }
                if (failed) {
                    infantry_tunnel_lock(failed);
                    return;
                }
            }
            if (!world) {
                if (yaw_loop.world) {
                    // 退出世界环时从实测位置接管，避免跳回旧的相对角指令。
                    yaw_cmd_deg = rel;
                    yaw_loop.reset();
                }
                if (!homing) yaw_target_deg = nearest_yaw_zero_deg(yaw_cmd_deg);
                const float speed = zeroing ? yaw_home_speed_deg_s : yaw_rel_speed_deg_s;
                yaw_cmd_deg = UserLib::Ramp::advance(yaw_cmd_deg, yaw_target_deg, speed * std::min(dt, 0.010f));
                if (zeroing) tune.yaw_rel_limit_nm = std::min(yaw_home_limit_nm, tune.yaw_tau_limit);
            }
            const float yaw_tff = yaw_loop.step(tune, world,
                world ? yaw_world_target_deg : yaw_cmd_deg,
                world ? yaw_world_deg : rel,
                world ? yaw_rate_sensor.filtered : fb.data.velocity, dt);
            if (!std::isfinite(yaw_tff)) {
                infantry_tunnel_lock("ID7 invalid yaw output");
                return;
            }
            yaw_motor.set_pos_vel(0.0f, 0.0f, yaw_tff);
            return;
        }
#endif

        const bool mode_a_mit = mode == 'A' && !homing;
        float mit_kp = 0.f, mit_kd = 0.f;
        {
            std::lock_guard lock(robot_set->infantry_tunnel_mtx);
            if (robot_set->infantry_tunnel_fault) return;
            const auto &tune = robot_set->infantry_tunnel_tune;
            auto &c = robot_set->yaw_cascade;
            if (world != yaw_world_control) {
                if (!world) yaw_cmd_deg = rel;
                yaw_loop.reset(world);
                c.reset();
                pitch_target_delta_pending = 0;
                yaw_world_control = world;
            }
#ifndef GKD_MATCH
            c.mode_a_mit = mode_a_mit;
            c.rotor.observe(fb.received, rel);
#endif
            if (world) {
                InfantryTunnelYaw::Cascade::Time now{};
                InfantryTunnelYaw::Cascade::Input input{
                    .angle = yaw_world_deg, .gyro_rad_s = yaw_rate_sensor.filtered,
                    .stick = auto_aim_active ? 0.f : tune.yaw_ch0_sign * infantry_tunnel_axis(rc.ch0),
                    .dt = dt, .auto_aim = auto_aim_active, .auto_target = auto_aim_yaw_deg,
                    .auto_yaw_ff_deg_s = auto_aim_yaw_ff_deg_s};
#ifndef GKD_MATCH
                input.up = robot_set->cascade_test && rc.s2 == S2_UP;
                input.middle = rc.s2 == S2_MIDDLE;
                input.neutral = rc.s1 == S1_MIDDLE && std::abs(rc.ch1) <= rc_deadband &&
                                std::abs(rc.ch2) <= rc_deadband && std::abs(rc.ch3) <= rc_deadband;
                bool still = robot_set->infantry_tunnel_chassis_ok &&
                    std::abs(fb.data.velocity) < 4 * InfantryTunnelYaw::rad && std::abs(rel) < 2.f;
                for (float speed : robot_set->infantry_tunnel_chassis_meas)
                    still = still && std::abs(speed) < .035f;
                input.still = still;
                now = InfantryTunnelYaw::Cascade::Clock::now();
#endif
                c.step(tune, now, input);
                yaw_world_target_deg = c.goal;
#ifndef GKD_MATCH
                if (c.phase == c.cancelled || c.phase == c.manual) pitch_target_delta_pending = 0;
                pitch_target_delta_pending += c.head_pitch_delta;
                c.head_pitch_delta = 0;
#endif
            } else {
                const float speed = zeroing ? yaw_home_speed_deg_s : yaw_rel_speed_deg_s;
                const float step = speed * dt;
                if (!homing) yaw_target_deg = nearest_yaw_zero_deg(yaw_cmd_deg);
                else if (zeroing)
                    yaw_target_deg = UserLib::Ramp::advance(yaw_target_deg, nearest_yaw_zero_deg(yaw_target_deg), step);
                yaw_cmd_deg = UserLib::Ramp::advance(yaw_cmd_deg, yaw_target_deg, step);
                if (mode_a_mit) {
                    c.clear_pid();
                    c.error = yaw_cmd_deg - rel;
                    mit_kp = tune.yaw_mode_a_mit_kp;
                    mit_kd = tune.yaw_mode_a_mit_kd;
                } else {
                    const float limit = std::min({zeroing ? yaw_home_limit_nm : tune.yaw_rel_limit_nm,
                                                  tune.yaw_max_torque_nm, tune.yaw_tau_limit});
                    if (zeroing) {
                        // 归零用多圈相对角 PD，零速阻尼由 ID7 的 MIT Kd 提供。
                        c.clear_pid();
                        c.output_limit = limit;
                        c.error = yaw_cmd_deg - rel;
                        const float pd = tune.yaw_rel_kp * (c.error * InfantryTunnelYaw::rad)
                                         - tune.yaw_rel_damp * fb.data.velocity;
                        c.torque = std::clamp(pd, -limit, limit);
                        c.saturated = std::abs(pd) >= limit;
                    } else {
                        auto relative_tune = tune;
                        relative_tune.use_relative_yaw(false);
                        c.control(relative_tune, yaw_cmd_deg - rel, fb.data.velocity, dt,
                                  std::min(yaw_rel_speed_deg_s, tune.yaw_rate_limit), limit);
                    }
                }
            }
            yaw_loop.tff = c.torque;
#ifndef GKD_MATCH
            yaw_loop.rate = c.rate;
            yaw_loop.error_deg = c.error;
            yaw_loop.integral = c.integral;
            yaw_loop.rate_ff_nm = 0;
            robot_set->follow_rotor_rad_s = fb.data.velocity;
            robot_set->yaw_target_rate_deg_s = c.rate;
#endif
            *yaw_rela = fb.data.position - yaw_zero_deg * InfantryTunnelYaw::rad;
            robot_set->infantry_tunnel_yaw_world_deg = yaw_world_deg;
            robot_set->infantry_tunnel_yaw_world_control = world;
        }
        if (mode_a_mit)
            yaw_motor.set_pos_vel((yaw_zero_deg + yaw_cmd_deg) * InfantryTunnelYaw::rad, 0.f, 0.f, mit_kd, mit_kp);
        else if (zeroing)
            yaw_motor.set_pos_vel(0.f, 0.f, yaw_loop.tff, yaw_motor_kd);
        else
            yaw_motor.set_mit_torque(yaw_loop.tff);
    }

    void InfantryTunnelPitch::Target::update(bool enabled, float measured, float velocity, float step, float dt) {
        using namespace Config::InfantryTunnel;
        if (manual != enabled) {
            manual = enabled;
            deg = enabled ? measured : 0.f;
            integral_deg_s = 0.f;
        }
        rate = enabled ? velocity : 0.f;
        if (!enabled) return;
        if (rate * (deg - measured) < 0.f) deg = measured;
        deg = std::clamp(deg + rate * dt + step, imu_pitch_min_deg, imu_pitch_max_deg);
        if ((std::min(deg, measured) <= imu_pitch_min_deg && rate < 0.f) ||
            (std::max(deg, measured) >= imu_pitch_max_deg && rate > 0.f))
            rate = 0.f;
    }

    void GimbalT::infantry_tunnel_pitch_tick(float dt, const Robot::Robot_set::InfantryTunnel_tune &tune) {
        using namespace Config::InfantryTunnel;
        // 使能确认
        if (enable_deadline_s >= 0.0) {
            const bool all_ready = !neck_motor.offline() && neck_motor.status() == 1 &&
                                   !head_motor.offline() && head_motor.status() == 1 &&
                                   !yaw_motor.offline() && yaw_motor.status() == 1;
            if (all_ready) {
                enable_deadline_s = -1.0;
            } else if (now_s > enable_deadline_s) {
                infantry_tunnel_lock("Motor enable timeout");
                return;
            }
        }
        const auto neck_fb = neck_motor.feedback();
        const auto head_fb = head_motor.feedback();
        if (neck_motor.offline() || !std::isfinite(neck_fb.data.torque)) {
            infantry_tunnel_lock("Neck 4340 feedback lost");
            return;
        }
        if (head_motor.offline() || !std::isfinite(head_fb.data.torque)) {
            infantry_tunnel_lock("Head 4310 feedback lost");
            return;
        }

        const float neck_actual = neck_fb.data.position * kInfantryTunnelRad2Deg;
        const float neck_vel_deg = neck_fb.data.velocity * kInfantryTunnelRad2Deg;
        const float head_now = head_fb.data.position * kInfantryTunnelRad2Deg;
        if (!std::isfinite(neck_actual) || !std::isfinite(neck_vel_deg) ||
            !std::isfinite(head_now) || !std::isfinite(head_fb.data.velocity) ||
            !std::isfinite(dt) || dt <= 0.f) {
            infantry_tunnel_lock("Invalid pitch position, speed or period");
            return;
        }

        float pitch_now = 0.0f;
        // 直接用欧拉角回平。保留 0.7 rad 的异常跳变检查，不构造第二套角度。
        if (!infantry_tunnel_imu_pitch_deg(pitch_now) || !std::isfinite(pitch_rate_deg_s) ||
            (previous_pitch_rad && std::abs(sample.pitch - *previous_pitch_rad) > 0.7f)) {
            infantry_tunnel_lock("IMU pitch invalid or discontinuous");
            return;
        }
        previous_pitch_rad = sample.pitch;
        // 大 Pitch 接触确认和升降沿用原有的反馈新鲜度条件。
        const auto now = std::chrono::steady_clock::now();
        const auto oldest = std::min({neck_fb.received, head_fb.received,
            now - std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                std::chrono::duration<float>(sample.age_s))});
        const float age = std::chrono::duration<float>(now - oldest).count();
        const bool stale = dt > .010f || age > .015f;
        const bool level_ok = !stale && std::abs(pitch_now) <= pitch_level_tol_deg;
        if (homing_step == HomingStep::Raise && !level_ok) {
            if (homing_pause_since < 0.) homing_pause_since = now_s;
            if (now_s - homing_pause_since >= 2.) {
                LOG_ERR("Gimbal error: init paused, pitch %.2f deg, neck %.2f deg, feedback age %.1f ms\n",
                        pitch_now, neck_actual, age * 1000.f);
                homing_pause_since = std::numeric_limits<double>::infinity();
            }
        } else {
            homing_pause_since = -1.;
        }
        const bool returning = mode == 'A' && neck_state == NeckState::Hold;
        const bool still_level = level_ok && std::abs(pitch_rate_deg_s) <= 5.f;
        const bool initializing = homing && park_deadline_s < 0.;
        if (initializing && homing_step == HomingStep::YawZero) {
            if (neck_actual < neck_max_deg) {
                mode = 'A';
                neck_state = neck_actual < neck_slow_zone_deg ? NeckState::Free : NeckState::Approach;
                neck_cmd_deg = neck_actual;
                neck_vel_deg_s = neck_integral = preload_nm = 0.f;
                neck_baseline_valid = false;
                contact_since_s = yaw_settled_s = -1.;
                homing_step = HomingStep::Raise;
                yaw_target_deg = yaw_cmd_deg = infantry_tunnel_yaw_rel_deg(yaw_motor.feedback().data.position);
            } else if (neck_state != NeckState::Hold || !still_level || neck_actual > contact_window_high_deg ||
                       std::abs(neck_vel_deg) >= contact_vel_deg_s || enable_deadline_s >= 0. ||
                       neck_fb.raw.status != 1 || head_fb.raw.status != 1 || yaw_motor.offline() || yaw_motor.status() != 1) {
                yaw_settled_s = -1.;
            } else if (yaw_settled_s >= 0. && now_s - yaw_settled_s >= .10) {
                homing_step = HomingStep::Idle;
                homing = false;
                yaw_target_deg = nearest_yaw_zero_deg(yaw_target_deg);
                yaw_world_target_deg = yaw_world_deg;
                yaw_world_control = false;
                yaw_loop.reset();
                LOG_INFO("init finished!\n");
            }
        }
        if (bottom_dwell.elapsed(
                neck_state == NeckState::Free && still_level && std::abs(neck_vel_deg) <= 5.f &&
                std::abs(neck_actual - (neck_min_deg + InfantryTunnelPitch::bottom_margin_deg)) <= 1.f,
                now_s, .10)) {
            infantry_tunnel_report_position(HeadPosition::Down);
            if (homing_step == HomingStep::Lower) {
                infantry_tunnel_lock(nullptr);
                return;
            }
        }
        const bool settled = level_dwell.elapsed(
            returning && still_level, now_s, pitch_settle_s);
        if (returning) level_paused = !settled;
        else if (mode == 'B') level_paused = false;

        const bool was_approaching = neck_state == NeckState::Approach;
        const float neck_speed = std::clamp(tune.neck_speed_deg_s, 0.f, neck_speed_deg_s);
        const float accel = std::clamp(tune.neck_accel_deg_s2, 0.f, neck_accel_deg_s2);
        const bool can_move = level_ok && neck_speed > 0.f && accel > 0.f;
        const float previous_plan = neck_plan_deg_s;
        // 仅在连续上升和接近期间保留滤波历史。速度增大时少推，回落时补偿。
        const bool rising = neck_state == NeckState::Free && neck_key_dir > 0;
        if (!can_move || (!rising && !was_approaching) || (rising && last_neck_dir <= 0))
            neck_rise_vel_lp = neck_vel_deg;
        neck_rise_vel_lp += dt / (.015f + dt) * (neck_vel_deg - neck_rise_vel_lp);
        // 在低加速度档和默认档之间插值。加速度越低，越早减速并加强速度变化补偿。
        const float blend = std::clamp((accel - 450.f) / (neck_accel_deg_s2 - 450.f), 0.f, 1.f);
        const float brake = std::min(accel * .4f, std::lerp(135.f, 500.f, blend));
        const float correction = (2.f - blend) * (neck_rise_vel_lp - neck_vel_deg);
        const auto lead_cap = [&] {
            return std::max(0.f, neck_actual + InfantryTunnelPitch::rise_lead_deg - neck_cmd_deg) / dt;
        };
        float approach_plan = 0.f;
        if (neck_state == NeckState::Free) {
            const bool up = neck_key_dir > 0;
            const float bottom = neck_min_deg + InfantryTunnelPitch::bottom_margin_deg;
            const float closing = neck_vel_deg * neck_key_dir;
            if (neck_key_dir && last_neck_dir != neck_key_dir &&
                (last_neck_dir || closing < -4.f)) {
                neck_cmd_deg = neck_actual;
                neck_vel_deg_s = neck_integral = 0.f;
                neck_reversing = true;
            }
            // 重新起步不继承静止保持时的积分。
            if (neck_key_dir && !last_neck_dir) neck_integral = 0.f;
            last_neck_dir = neck_key_dir;
            if (closing >= -4.f) neck_reversing = false;
            level_paused = neck_key_dir && !level_ok;
            const float vmax = neck_actual < neck_min_deg ? std::min(neck_speed, neck_recovery_deg_s) : neck_speed;
            const float request_vel = can_move && !neck_reversing ? neck_key_dir * vmax : 0.f;
            if (request_vel > 0.f) {
                const float goal = InfantryTunnelPitch::rise_speed(neck_cmd_deg, neck_actual, neck_vel_deg,
                    correction, neck_slow_zone_deg, neck_approach_deg_s, brake, vmax);
                neck_vel_deg_s += std::clamp(goal - neck_vel_deg_s, -accel * dt, accel * dt);
                neck_vel_deg_s = std::min(neck_vel_deg_s, lead_cap());
            } else {
                neck_vel_deg_s = InfantryTunnelPitch::ramp_speed(neck_vel_deg_s, request_vel,
                                                        neck_cmd_deg - bottom, 0.f, accel, dt);
            }
            if (neck_vel_deg_s < 0.f && neck_actual <= neck_min_deg) neck_vel_deg_s = 0.f;
            // 用候选位置判断切段，切入当拍只在 Approach 推进一次。
            const float step = neck_vel_deg_s * dt;
            if (up && can_move && !neck_reversing && neck_cmd_deg + step >= neck_slow_zone_deg - .05f &&
                neck_actual >= neck_slow_zone_deg - 2.f && std::abs(neck_vel_deg) <= neck_approach_entry_deg_s) {
                neck_state = NeckState::Approach;
                neck_baseline_valid = false;
                neck_key_dir = last_neck_dir = 0;
                neck_target_deg = neck_max_deg;
                contact_since_s = -1.;
            } else {
                const float next = InfantryTunnelPitch::travel(neck_cmd_deg, step, bottom, neck_slow_zone_deg);
                if (next == neck_cmd_deg) neck_vel_deg_s = 0.f;
                neck_target_deg = neck_cmd_deg = next;
            }
        }

        if (neck_state == NeckState::Approach) {
            level_paused = !level_ok;
            const float fb_tau = neck_fb.data.torque;
            // 进入接近段后，在接触窗口前采集未接触时的力矩基准。
            if (level_ok && neck_actual < contact_window_low_deg &&
                neck_vel_deg > contact_vel_deg_s && neck_vel_deg <= neck_approach_entry_deg_s &&
                fb_tau > .8f && fb_tau <= tune.neck_default_gravity_nm + contact_torque_margin_nm) {
                if (!neck_baseline_valid) neck_baseline_torque = fb_tau;
                else neck_baseline_torque += .1f * (fb_tau - neck_baseline_torque);
                neck_baseline_valid = true;
            }
            if (neck_actual >= contact_window_low_deg && !neck_baseline_valid) {
                // 起点已经在接触窗口内/上方（例如锁机后重新武装、从顶位附近再次接近）：
                // 不能拿当前可能处于接触/预紧状态的力矩当重力基准，否则 Hold 力矩不足会下滑。
                if (neck_last_gravity_valid && neck_last_gravity_nm > 0.8f) {
                    neck_baseline_torque = neck_last_gravity_nm;
                } else {
                    neck_baseline_torque = tune.neck_default_gravity_nm;
                }
                neck_baseline_valid = true;
                gravity_hold_nm = neck_baseline_torque;
            }
            const float base = neck_baseline_torque;
            const bool in_window = neck_actual >= contact_window_low_deg &&
                                   neck_actual <= contact_window_high_deg;
            const bool touching = in_window && (!initializing || neck_actual >= neck_max_deg) && level_ok &&
                                  std::abs(neck_vel_deg) < contact_vel_deg_s &&
                                  fb_tau > base + contact_torque_margin_nm;
            if (touching) {
                if (contact_since_s < 0.0) {
                    contact_since_s = now_s;
                }
                if (now_s - contact_since_s >= contact_confirm_s) {
                    neck_state = NeckState::Hold;
                    contact_angle_deg = neck_actual;
                    gravity_hold_nm = std::clamp(
                        base, 0.8f, std::max(0.8f, tune.neck_default_gravity_nm + 1.5f));
                    if (base >= 0.8f) {
                        neck_last_gravity_nm = base;
                        neck_last_gravity_valid = true;
                    }
                    preload_nm = preload_torque_nm;
                    neck_integral = 0.0f;
                    mode = 'B';
                    infantry_tunnel_report_position(HeadPosition::Up);
                    contact_since_s = -1.0;
                    neck_cmd_deg = neck_actual;
                    level_paused = false;
                }
            } else {
                contact_since_s = -1.0;
                if (can_move && neck_cmd_deg < neck_approach_target_deg) {
                    constexpr float taper_deg = 2.f;
                    constexpr float tip = InfantryTunnelPitch::approach_final_deg_s;
                    const float remaining = neck_max_deg - std::max(neck_cmd_deg, neck_actual);
                    const float goal = std::min(neck_speed, tip + (neck_approach_deg_s - tip) *
                        std::clamp(remaining / taper_deg, 0.f, 1.f));
                    // 入段当拍沿用 Free 已算出的速度，后续每拍只更新一次。
                    const float planned = was_approaching ? previous_plan +
                        std::clamp(goal + correction - previous_plan, -accel * dt, accel * dt)
                        : neck_vel_deg_s;
                    approach_plan = std::clamp(planned, 0.f,
                        std::min({neck_speed, neck_approach_deg_s, lead_cap()}));
                    neck_cmd_deg = std::min(neck_approach_target_deg, neck_cmd_deg + approach_plan * dt);
                }
            }
        } else if (neck_state == NeckState::Hold) {
            neck_cmd_deg = contact_angle_deg;
            if (settled) {
                neck_state = NeckState::Release;
                release_start_s = now_s;
                release_from_preload = preload_nm;
            }
        } else if (neck_state == NeckState::Release) {
            const float elapsed = static_cast<float>(now_s - release_start_s);
            const float ratio = std::clamp(1.0f - elapsed / release_time_s, 0.0f, 1.0f);
            preload_nm = release_from_preload * ratio;
            if (!level_ok || (elapsed >= release_time_s && !still_level)) {
                neck_state = NeckState::Hold;
                preload_nm = preload_torque_nm;
                level_paused = true;
            } else if (elapsed >= release_time_s) {
                preload_nm = 0.0f;
                neck_state = NeckState::Free;
                mode = 'A';
                neck_cmd_deg = neck_actual;
                neck_target_deg = neck_actual;
                neck_vel_deg_s = 0.0f;
                neck_key_dir = 0;
                // 从实测保持力矩渐变到模型，积分只负责残差，避免重力项重复叠加。
                support_blend = 1.f;
                neck_integral = 0.f;
            }
        }

        // 反馈过期时撤掉超前位置和积分，保留重力与预紧。
        if (stale && (neck_state == NeckState::Free || neck_state == NeckState::Approach)) {
            neck_target_deg = neck_cmd_deg = neck_actual;
            neck_integral = 0.f;
        }
        const bool approaching = neck_state == NeckState::Approach;
        if (was_approaching || approaching) neck_vel_deg_s = approach_plan;
        neck_plan_deg_s = neck_vel_deg_s;
#ifndef GKD_MATCH
        neck_plan_accel = (neck_plan_deg_s - previous_plan) / dt;
#endif
        // DM4340 的 MIT 位置和速度目标恒为 0，驱动器 Kd 只提供阻尼。
        InfantryTunnelPitch::MitCommand neck_out;
        if (neck_state == NeckState::Hold || neck_state == NeckState::Release) {
            neck_model_nm = gravity_hold_nm + preload_nm;
            neck_integral = 0.f;
            neck_out = InfantryTunnelPitch::mit_command(0.f, neck_fb.data.velocity, neck_motor.kd_,
                neck_model_nm, tune.neck_max_torque_nm, neck_integral, 0.f);
        } else {
            const float err = (neck_cmd_deg - neck_actual) * InfantryTunnelYaw::rad;
            const float gravity = tune.neck_gravity_scale * InfantryTunnelPitch::neck_gravity(neck_fb.data.position);
            neck_model_nm = gravity + support_blend * (gravity_hold_nm - gravity);
            support_blend = std::max(0.f, support_blend - dt / .15f);
            const bool low = neck_actual <= neck_min_deg;
            if (low) neck_integral = std::max(0.f, neck_integral);
            const bool probing = approaching && neck_baseline_valid &&
                (neck_actual >= neck_max_deg || (neck_actual >= contact_window_low_deg && approach_plan == 0.f));
            const float limit = probing ? std::min(tune.neck_max_torque_nm,
                neck_baseline_torque + contact_torque_margin_nm + contact_cap_margin_nm)
                : tune.neck_max_torque_nm;
            // 巡航跟踪误差随速度产生，避免把它积累成端点持续推力。
            // 顶位附近启动时目标可能先到上界。确认接触前仍允许 PI 在限矩内建立预紧。
            const bool freeze_i = stale || std::abs(neck_plan_deg_s) > neck_approach_deg_s ||
                                  (low && err < 0.f) || (approaching && (!can_move || contact_since_s >= 0.));
            neck_out = InfantryTunnelPitch::mit_command(0.f, neck_fb.data.velocity, neck_motor.kd_,
                neck_model_nm + tune.neck_pos_kp * err, limit, neck_integral,
                freeze_i ? 0.f : tune.neck_ki * err * dt, low);
        }

        // A 模式回平并跟随实测颈速，B 模式保持世界 Pitch。
        const bool manual = mode == 'B' && neck_state == NeckState::Hold && !homing;
        const float kd_max = head_motor.ranges_.kd_max;
        const auto kd_raw = Hardware::DMProtocol::to_uint(tune.head_motor_kd, 0.f, kd_max, 12);
        const float head_kd = Hardware::DMProtocol::to_float(kd_raw, 0.f, kd_max, 12);
        const bool position_control = manual && robot_set->infantry_tunnel_normal_controls();
        const float step = head_kd > 0.f && !position_control ? pitch_target_delta_pending : 0.f;
        pitch_target_delta_pending = 0.f;
        if (position_control) {
            if (!pitch_target.manual) pitch_target.integral_deg_s = 0.f;
            pitch_target.manual = true;
            pitch_target.deg = pitch_request_deg;
            pitch_target.rate = 0.f;
        } else {
            pitch_target.update(manual, pitch_now, head_kd > 0.f ? pitch_request_deg_s : 0.f, step, dt);
        }
        const float error = pitch_sign * (pitch_target.deg - pitch_now);
        auto &i = pitch_target.integral_deg_s;
        const bool init_leveling = initializing && !stale && std::abs(neck_vel_deg) <= 5.f;
        const bool hold = pitch_target.rate == 0.f && step == 0.f && head_kd > 0.f &&
                          head_kd == head_command_kd &&
                          tune.head_pos_kp > 0.f && tune.head_pos_ki > 0.f &&
                          (init_leveling || std::abs(error) <= 4.f);
        const bool leveling = position_control && !auto_aim_active && pitch_target.deg == 0.f;
        if (!hold || (!position_control && i * error < 0.f)) i = 0.f;
        const float feedback = tune.head_pos_kp * error + i;
        const float desired = manual ? pitch_sign * pitch_target.rate + feedback
            : tune.neck_head_ff * neck_vel_deg + std::clamp(feedback, -50.f, 50.f);
        const float speed = manual && tune.head_jog_speed_deg_s > 0.f ?
            tune.head_jog_speed_deg_s : head_jog_speed_deg_s;
        const float max_speed = pitch_slow ? std::min(speed, head_filtered_speed_deg_s) : speed;
        head_plan_deg_s = head_kd > 0.f ? std::clamp(desired, -max_speed, max_speed) : 0.f;
        const float measured = head_fb.data.velocity * kInfantryTunnelRad2Deg;
        const bool still = manual ? std::abs(measured) <= 5.f :
            std::abs(pitch_rate_deg_s) <= 5.f && std::abs(neck_vel_deg) <= 5.f &&
            std::abs(neck_vel_deg - measured) <= 5.f;
        if (hold && (leveling || still) && std::abs(desired) < max_speed && (manual || std::abs(feedback) < 50.f))
            i = std::clamp(i + tune.head_pos_ki * error * dt, -head_pos_i_max_deg_s, head_pos_i_max_deg_s);

        head_model_nm = tune.head_gravity_scale * InfantryTunnelPitch::head_gravity(neck_fb.data.position);
        // 到界只允许向内修正，保持重力补偿和驱动器阻尼连续。
        if (manual && (head_now <= head_min_deg || head_now >= head_max_deg)) {
            const float inward = head_now <= head_min_deg ? 1.f : -1.f;
            if (inward * i < 0.f) i = 0.f;
            if (inward * head_plan_deg_s < 0.f) head_plan_deg_s = 0.f;
        }
        neck_tff_log = neck_out.tff;
        head_tff_log = head_model_nm;
        neck_mit_vel_rad_s = neck_out.velocity;
        head_mit_vel_rad_s = head_plan_deg_s * InfantryTunnelYaw::rad;
        head_command_kd = head_kd;
        neck_tau_est_nm = neck_out.estimated;
        head_tau_est_nm = head_tff_log + head_kd * (head_mit_vel_rad_s - head_fb.data.velocity);
        if (!std::isfinite(neck_tau_est_nm) || !std::isfinite(head_tau_est_nm)) {
            infantry_tunnel_lock("Invalid pitch torque");
            return;
        }
        neck_motor.set_pos_vel(0.f, neck_mit_vel_rad_s, neck_tff_log);
        head_motor.set_pos_vel(0.f, head_mit_vel_rad_s, head_tff_log, head_command_kd);
    }

#ifndef GKD_MATCH
    void GimbalT::infantry_tunnel_publish_telemetry() {
        const auto nfb = neck_motor.feedback();
        const auto hfb = head_motor.feedback();
        float pitch_deg = 0.f;
        const bool iok = infantry_tunnel_imu_pitch_deg(pitch_deg);
        const auto yfb = yaw_motor.feedback();
        const float pitch_rate_deg = sample.has_gyro && sample.has_euler ? pitch_rate_deg_s : 0.0f;
        const float roll_deg = sample.roll * kInfantryTunnelRad2Deg;
        const float imu_yaw_deg = sample.yaw * kInfantryTunnelRad2Deg;
        {
            std::lock_guard lock(robot_set->infantry_tunnel_mtx);
            robot_set->infantry_tunnel_state = static_cast<int>(infantry_tunnel_state);
            robot_set->infantry_tunnel_neck_state = static_cast<int>(neck_state);
            robot_set->infantry_tunnel_homing_step = static_cast<int>(homing_step);
            const auto &rc = robot_set->infantry_tunnel_rc;
            robot_set->infantry_tunnel_rc_ok = rc.fresh(RefereeRuntime::now_ms(), Config::InfantryTunnel::rc_timeout_ms);
            robot_set->infantry_tunnel_rc_ch[0] = static_cast<float>(rc.ch0);
            robot_set->infantry_tunnel_rc_ch[1] = static_cast<float>(rc.ch1);
            robot_set->infantry_tunnel_rc_ch[2] = static_cast<float>(rc.ch2);
            robot_set->infantry_tunnel_rc_ch[3] = static_cast<float>(rc.ch3);
            robot_set->infantry_tunnel_rc_ch[4] = static_cast<float>(rc.ch4);
            robot_set->infantry_tunnel_rc_s1 = rc.s1;
            robot_set->infantry_tunnel_rc_s2 = rc.s2;
            robot_set->infantry_tunnel_neck_actual_deg = nfb.data.position * kInfantryTunnelRad2Deg;
            robot_set->infantry_tunnel_neck_target_deg = neck_target_deg;
            robot_set->infantry_tunnel_neck_cmd_deg = neck_cmd_deg;
            robot_set->infantry_tunnel_neck_torque = nfb.data.torque;
            robot_set->infantry_tunnel_neck_status = nfb.raw.status;
            robot_set->infantry_tunnel_head_actual_deg = hfb.data.position * kInfantryTunnelRad2Deg;
            robot_set->infantry_tunnel_head_target_deg = robot_set->infantry_tunnel_head_actual_deg +
                Config::InfantryTunnel::pitch_sign * (pitch_target.deg - pitch_deg);
            robot_set->pitch_target_deg = pitch_target.deg;
            robot_set->infantry_tunnel_head_cmd_deg = robot_set->infantry_tunnel_head_target_deg;
            robot_set->infantry_tunnel_head_torque = hfb.data.torque;
            robot_set->neck_plan_deg_s = neck_plan_deg_s;
            robot_set->head_plan_deg_s = head_plan_deg_s;
            robot_set->pitch_plan_deg_s = pitch_target.rate;
            robot_set->head_mit_vel_deg_s = head_mit_vel_rad_s * kInfantryTunnelRad2Deg;
            robot_set->neck_velocity_deg_s = nfb.data.velocity * kInfantryTunnelRad2Deg;
            robot_set->head_velocity_deg_s = hfb.data.velocity * kInfantryTunnelRad2Deg;
            robot_set->neck_tff_nm = neck_tff_log;
            robot_set->head_tff_nm = head_tff_log;
            robot_set->neck_tau_est_nm = neck_tau_est_nm;
            robot_set->head_tau_est_nm = head_tau_est_nm;
            robot_set->infantry_tunnel_head_status = hfb.raw.status;
            robot_set->infantry_tunnel_yaw_actual_deg = yfb.data.position * kInfantryTunnelRad2Deg;
            robot_set->infantry_tunnel_yaw_rel_deg = robot_set->infantry_tunnel_yaw_actual_deg - Config::InfantryTunnel::yaw_zero_deg;
            robot_set->infantry_tunnel_yaw_target_deg = yaw_target_deg;
            robot_set->infantry_tunnel_yaw_cmd_deg = yaw_cmd_deg;
            robot_set->infantry_tunnel_yaw_torque = yfb.data.torque;
            robot_set->infantry_tunnel_yaw_status = yfb.raw.status;
            robot_set->infantry_tunnel_yaw_world_deg = yaw_world_deg;
            robot_set->infantry_tunnel_yaw_world_target_deg = yaw_world_target_deg;
            robot_set->infantry_tunnel_yaw_world_control = yaw_world_control;
            robot_set->yaw_velocity_deg_s = yfb.data.velocity * kInfantryTunnelRad2Deg;
            robot_set->yaw_world_rate_deg_s = yaw_rate_sensor.filtered * kInfantryTunnelRad2Deg;
            robot_set->yaw_target_rate_deg_s = yaw_loop.rate;
            robot_set->yaw_error_deg = yaw_loop.error_deg;
            robot_set->yaw_tff_nm = yaw_loop.tff;
            robot_set->yaw_integral_nm = yaw_loop.integral;
            robot_set->yaw_rate_ff_nm = yaw_loop.rate_ff_nm;
            robot_set->yaw_world_raw_deg_s = yaw_rate_sensor.raw * kInfantryTunnelRad2Deg;
            robot_set->rearm_blocked = rearm.blocked;
            robot_set->infantry_tunnel_imu_ok = iok;
            robot_set->infantry_tunnel_imu_pitch_deg = iok ? pitch_deg : 0.0f;
            robot_set->infantry_tunnel_imu_pitch_rate_deg_s = iok ? pitch_rate_deg : 0.0f;
            robot_set->infantry_tunnel_imu_roll_deg = iok ? roll_deg : 0.0f;
            robot_set->infantry_tunnel_imu_yaw_deg = iok ? imu_yaw_deg : 0.0f;
            robot_set->infantry_tunnel_gravity_hold_nm = gravity_hold_nm;
            robot_set->infantry_tunnel_preload_nm = preload_nm;
            robot_set->infantry_tunnel_neck_frozen = neck_frozen;
            robot_set->infantry_tunnel_level_paused = level_paused;
        }
    }
#endif

    void GimbalT::infantry_tunnel_publish_shared() {
        const auto yaw_sample = yaw_motor.feedback();
        const float rel_rad = yaw_sample.data.position - Config::InfantryTunnel::yaw_zero_deg * InfantryTunnelYaw::rad;
        {
            std::lock_guard lock(robot_set->infantry_tunnel_mtx);
            const auto &rc = robot_set->infantry_tunnel_rc;
            const bool rc_ok = rc.fresh(RefereeRuntime::now_ms(), Config::InfantryTunnel::rc_timeout_ms);
            const bool normal = robot_set->infantry_tunnel_normal_controls();
            const bool drive = rc_ok && (normal || rc.s2 != S2_UP) &&
                               infantry_tunnel_state == InfantryTunnelState::Drive && armed && !homing;
            robot_set->infantry_tunnel_armed = armed;
            robot_set->infantry_tunnel_homing = homing;
#ifdef GKD_MATCH
            robot_set->infantry_tunnel_drive = !robot_set->infantry_tunnel_fault && drive;
#else
            const bool sweep_drive = rc_ok && rc.s2 == S2_MIDDLE && armed && !homing &&
                yaw_world_control && robot_set->yaw_sweep.allow_follow(InfantryTunnelYaw::Sweep::Clock::now());
            robot_set->infantry_tunnel_drive = !robot_set->infantry_tunnel_fault &&
                ((!robot_set->yaw_sweep.enabled && drive) || sweep_drive);
#endif
            robot_set->infantry_tunnel_shoot_allowed = normal && drive && !robot_set->infantry_tunnel_fault;
            if (!robot_set->infantry_tunnel_shoot_allowed) {
                robot_set->infantry_tunnel_shoot = {};
                robot_set->auto_aim_status = false;
                robot_set->clear_vision();
            }
            // Publish one coherent follow sample with the drive flag.
            *yaw_rela = rel_rad;
            robot_set->infantry_tunnel_mode = mode;
            robot_set->infantry_tunnel_yaw_world_control = yaw_world_control;
#ifndef GKD_MATCH
            robot_set->follow_rotor_rad_s = yaw_sample.data.velocity;
            robot_set->yaw_target_rate_deg_s = yaw_loop.rate;
#endif
        }
    }

    void GimbalT::infantry_tunnel_control_tick(
        float dt, const Robot::Robot_set::InfantryTunnel_rc_snapshot &rc) {
#ifdef GKD_MATCH
        const auto &tune = robot_set->infantry_tunnel_tune;
#else
        Robot::Robot_set::InfantryTunnel_tune tune;
#endif
        {
            std::lock_guard lock(robot_set->infantry_tunnel_mtx);
            if (robot_set->infantry_tunnel_fault) return;
#ifndef GKD_MATCH
            tune = robot_set->infantry_tunnel_tune;
#endif
        }
        infantry_tunnel_apply_controls(rc.ch0, rc.ch1, rc.s1, rc.s2, dt, tune);
        if (!armed) {
            return;
        }
#ifdef GKD_MATCH
        infantry_tunnel_yaw_tick(dt, rc);
#else
        const bool bench = robot_set->yaw_sweep.enabled || robot_set->wheel_bench.enabled;
        if (!bench) infantry_tunnel_yaw_tick(dt, rc);
#endif
        infantry_tunnel_pitch_tick(dt, tune);
#ifndef GKD_MATCH
        if (bench && armed) infantry_tunnel_yaw_tick(dt, rc, &tune);
#endif
    }

    void GimbalT::infantry_tunnel_tick(float state_dt, float dt) {
        using namespace Config::InfantryTunnel;
        update_data();
        // 其他线程请求的故障保护
        bool fault = false;
        std::string fault_reason;
        {
            std::lock_guard lock(robot_set->infantry_tunnel_mtx);
            fault = robot_set->infantry_tunnel_fault;
            // 保留故障直到 infantry_tunnel_lock 同时撤销驾驶授权，避免提前恢复输出。
            if (fault) fault_reason = robot_set->infantry_tunnel_fault_reason;
        }
        if (fault) {
            infantry_tunnel_lock(fault_reason.empty() ? "Safety stop" : fault_reason.c_str());
            return;
        }
        if (armed) {
            if (!sample.has_gyro || !sample.has_euler) {
                infantry_tunnel_lock(!sample.has_gyro ? "IMU gyro feedback lost" : "IMU Euler feedback lost");
                return;
            }
            infantry_tunnel_update_world_yaw(dt);
            infantry_tunnel_update_pitch_rate(state_dt);
        }

        auto rc = infantry_tunnel_read_rc();
        const bool normal = robot_set->infantry_tunnel_normal_controls();
        const int s1 = rc.s1, s2 = rc.s2;
        const auto rc_now_ms = RefereeRuntime::now_ms();
        const bool rc_ok = rc.fresh(rc_now_ms, rc_timeout_ms);
        const bool centered = rc.centered(rc_deadband);
        if (InfantryTunnelSafety::stop_requested.load()) {
            if (!armed) return;
            if (!rc_ok && !(normal && infantry_tunnel_state == InfantryTunnelState::Hold)) {
                infantry_tunnel_lock("RC offline during parking");
                return;
            }
            if (park_deadline_s < 0.) infantry_tunnel_park();
            if (!armed) return;
        }
#ifndef GKD_MATCH
        if (robot_set->yaw_sweep.enabled) {
            const auto fb = yaw_motor.feedback();
            if (robot_set->yaw_sweep.local && armed &&
                (!rc_ok || !centered || s1 != S1_MIDDLE || s2 == S2_DOWN)) {
                infantry_tunnel_lock(!rc_ok ? "ID7 invalid RC signal" : !centered ? "ID7 sticks not centered" :
                           s1 != S1_MIDDLE ? "ID7 S1 not centered" : "ID7 S2 down");
                return;
            }
            const bool safe = armed && !homing && !rearm.blocked && rc_ok && centered &&
                s1 == S1_MIDDLE && mode == 'B' && neck_state == NeckState::Hold &&
                yaw_world_control && yaw_world_valid && !yaw_motor.offline() && fb.raw.status == 1 &&
                std::max<int>(fb.raw.tmos, fb.raw.trot) < 60;
            const char *reason;
            {
                std::lock_guard lock(robot_set->infantry_tunnel_mtx);
                // A stop in this dedicated process cannot be undone by returning S2 to middle.
                if (robot_set->yaw_sweep.phase == InfantryTunnelYaw::Sweep::aborted) return;
                float wheel_peak = 0, wheel_mean = 0, current_sq = 0;
                for (auto cur : robot_set->wheel_feedback)
                    current_sq += .25f * static_cast<float>(cur) * cur;
                for (float speed : robot_set->infantry_tunnel_chassis_meas) {
                    if (!std::isfinite(speed)) { wheel_peak = INFINITY; break; }
                    wheel_peak = std::max(wheel_peak, std::abs(speed));
                    wheel_mean += .25f * speed;
                }
                reason = robot_set->yaw_sweep.tick(InfantryTunnelYaw::Sweep::Clock::now(), {
                    safe && robot_set->infantry_tunnel_chassis_ok && !robot_set->infantry_tunnel_fault,
                    s2 == S2_UP, s2 == S2_MIDDLE, yaw_world_deg,
                    infantry_tunnel_yaw_rel_deg(fb.data.position),
                    fb.data.velocity * kInfantryTunnelRad2Deg, yaw_rate_sensor.filtered * kInfantryTunnelRad2Deg,
                    fb.data.torque, yaw_world_target_deg, wheel_peak, wheel_mean, std::sqrt(current_sq),
#ifdef __DEBUG__
                    robot_set->infantry_tunnel_rc.valid ? robot_set->infantry_tunnel_rc.rx_ms : 0, csv_log.healthy()});
#else
                    robot_set->infantry_tunnel_rc.valid ? robot_set->infantry_tunnel_rc.rx_ms : 0, true});
#endif
                if (reason && !robot_set->yaw_sweep.cancel) {
                    if (!rc_ok) reason = "ID7 invalid RC signal";
                    else if (!centered) reason = "ID7 sticks not centered";
                    else if (s1 != S1_MIDDLE) reason = "ID7 S1 not centered";
                    else if (!robot_set->infantry_tunnel_chassis_ok) reason = "ID7 chassis feedback timeout";
                    else if (std::max<int>(fb.raw.tmos, fb.raw.trot) >= 60) reason = "ID7 temperature reached 60 C";
                }
            }
            if (reason) {
                infantry_tunnel_lock(reason);
                return;
            }
            // Never fall back to stick-driven yaw or pitch in this process.
            rc.ch0 = rc.ch1 = 0;
        }
#endif
        if (rearm.blocked) {
            if (!rearm.allow(now_s, rc_ok && centered && s1 == S1_MIDDLE,
                             s2 == S2_UP, s2 == S2_MIDDLE)) {
                neutral_hold = {};
                infantry_tunnel_reset_bias_accum();
                return;
            }
        }

        const bool neutral = rc_ok && centered &&
            (normal ? rc.s1 == S1_MIDDLE && s2 == S2_MIDDLE : s2 != S2_UP);
        if (!armed) {
            const bool startup = normal && !rearm.blocked;
            if (startup) {
                if (!sample.has_gyro || !sample.has_euler) {
                    infantry_tunnel_reset_bias_accum();
                    return;
                }
                infantry_tunnel_collect_bias();
                if (gyro_bias_n * state_period < std::chrono::milliseconds(400)) return;
            } else {
                const auto state = neutral_hold.update(rc, neutral, neutral_hold_ms);
                if (state == InfantryTunnelSafety::NeutralHold::idle || state == InfantryTunnelSafety::NeutralHold::started)
                    infantry_tunnel_reset_bias_accum();
                if (state != InfantryTunnelSafety::NeutralHold::idle) infantry_tunnel_collect_bias();
                if (state != InfantryTunnelSafety::NeutralHold::ready) return;
            }
            infantry_tunnel_finish_bias();
            if (!infantry_tunnel_try_arm()) {
                if (rearm.blocked) rearm.trip();
                neutral_hold = {};
                infantry_tunnel_reset_bias_accum();
                return;
            }
            armed = true;
            rearm = {};
            neutral_hold = {};
            infantry_tunnel_state = normal ? InfantryTunnelState::Hold : InfantryTunnelState::Drive;
        }
        if (normal && infantry_tunnel_state == InfantryTunnelState::Hold) {
            if (!homing && park_deadline_s < 0. && rc.unlocked && std::abs(rc.ch4) <= rc_deadband &&
                neutral_hold.update(rc, neutral, neutral_hold_ms) == InfantryTunnelSafety::NeutralHold::ready) {
                infantry_tunnel_state = InfantryTunnelState::Drive;
                LOG_INFO("RC: ready\n");
            } else {
                rc = {};
            }
        } else if (!rc_ok || (normal && !rc.unlocked && park_deadline_s < 0.)) {
            infantry_tunnel_lock("RC offline or invalid");
            return;
        } else if (!normal) {
            infantry_tunnel_state = s2 == S2_UP ? InfantryTunnelState::Hold : InfantryTunnelState::Drive;
        }
        infantry_tunnel_control_tick(dt, rc);
        if (!armed) {
            return;
        }
        if (infantry_tunnel_state == InfantryTunnelState::Drive && !homing) {
            bool chassis_ok = true;
            {
                std::lock_guard lock(robot_set->infantry_tunnel_mtx);
                chassis_ok = robot_set->infantry_tunnel_chassis_ok;
            }
            if (!chassis_ok) {
                infantry_tunnel_lock("Wheel feedback timeout");
                return;
            }
        }
        infantry_tunnel_publish_shared();
    }

    void GimbalT::infantry_tunnel_report_position(HeadPosition position) {
        if (last_position == position) return;
        last_position = position;
#ifdef __DEBUG__
        std::fprintf(stderr, "%s\n", position == HeadPosition::Up ? "UP" : "DOWN");
#endif
    }

#ifndef GKD_MATCH
    void GimbalT::infantry_tunnel_show() {
        using namespace Config::InfantryTunnel;
        if (now_s - last_show_s < show_period_s) {
            return;
        }
        last_show_s = now_s;
        {
            InfantryTunnelYaw::Sweep s;
            {
                std::lock_guard lock(robot_set->infantry_tunnel_mtx);
                s = robot_set->yaw_sweep;
            }
            using S = InfantryTunnelYaw::Sweep;
            const int state = s.phase == S::idle ? (s.saw_middle ? -4 : armed ? -3 : -2) :
                s.phase == S::running ? 10 + s.completed : static_cast<int>(s.phase);
            if (last_sweep_state == state) return;
            last_sweep_state = state;
            if (s.phase == S::aborted) std::printf("ID7: locked\n");
            else if (s.phase == S::done) std::printf("ID7: done, selected %d\n", s.search.winner_id);
            else if (s.phase == S::running) std::printf("ID7: run %d/20, move S2 to stop\n", s.completed + 1);
            else if (s.phase == S::waiting) std::printf("ID7: center S2 within 10 s to start rotation\n");
            else if (s.saw_middle) std::printf("ID7: hold S2 up for 1 s and wait\n");
            else if (!armed) std::printf("ID7: center S1 and sticks, hold S2 up for 1 s then center\n");
            else std::printf("ID7: keep S2 centered until ready\n");
        }
        std::fflush(stdout);
    }

    void GimbalT::infantry_tunnel_write_csv() {
        if (!csv_log.ready()) {
            return;
        }
        Robot::Robot_set::InfantryTunnel_rc_snapshot rc{};
        bool armed_snap = false, homing_snap = false;
        float ctgt[4], cmea[4];
        int16_t ccur[4];
        float fmea[2];
        int16_t fcur[2];
        int ftmp[2];
        float ttgt, tvel, ttor;
        int tstat, ttmos, ttrot;
        bool friction_ready_snap;
        std::string last_lock;
        float lock_yaw_velocity = 0, follow_ff = 0, follow_w = 0;
        float lock_trip = 0, lock_world = 0, lock_pred = 0, lock_diff = 0;
        bool lock_diff_valid = false;
        int lock_count = 0;
        InfantryTunnelYaw::Sweep sweep;
        InfantryTunnelYaw::Cascade cascade;
        Robot::Robot_set::InfantryTunnel_tune tune{};
        {
            std::lock_guard lock(robot_set->infantry_tunnel_mtx);
            rc = robot_set->infantry_tunnel_rc;
            armed_snap = robot_set->infantry_tunnel_armed;
            homing_snap = robot_set->infantry_tunnel_homing;
            for (int i = 0; i < 4; ++i) {
                ctgt[i] = robot_set->infantry_tunnel_chassis_tgt[i];
                cmea[i] = robot_set->infantry_tunnel_chassis_meas[i];
                ccur[i] = robot_set->infantry_tunnel_chassis_cur[i];
            }
            for (int i = 0; i < 2; ++i) {
                fmea[i] = robot_set->infantry_tunnel_fric_meas[i];
                fcur[i] = robot_set->infantry_tunnel_fric_cur[i];
                ftmp[i] = robot_set->infantry_tunnel_fric_temp[i];
            }
            ttgt = robot_set->infantry_tunnel_trigger_target;
            tvel = robot_set->infantry_tunnel_trigger_vel;
            ttor = robot_set->infantry_tunnel_trigger_torque;
            tstat = robot_set->infantry_tunnel_trigger_status;
            ttmos = robot_set->infantry_tunnel_trigger_temp_mos;
            ttrot = robot_set->infantry_tunnel_trigger_temp_rot;
            friction_ready_snap = robot_set->infantry_tunnel_friction_ready;
            last_lock = robot_set->last_lock_reason;
            lock_yaw_velocity = robot_set->lock_yaw_velocity_deg_s;
            lock_count = robot_set->lock_count;
            lock_trip = robot_set->lock_yaw_trip_deg_s;
            lock_world = robot_set->lock_yaw_world_deg_s;
            lock_pred = robot_set->lock_yaw_pred_deg_s;
            lock_diff = robot_set->lock_yaw_diff_deg_s;
            lock_diff_valid = robot_set->lock_yaw_diff_valid;
            follow_ff = robot_set->follow_ff_mps;
            follow_w = robot_set->infantry_tunnel_follow_w_mps;
            tune = robot_set->infantry_tunnel_tune;
            sweep = robot_set->yaw_sweep;
            cascade = robot_set->yaw_cascade;
            if (cascade.mode_a_mit || (armed_snap && !yaw_world_control))
                tune.use_relative_yaw(cascade.mode_a_mit);
            sweep.override_gains(tune);
        }
        const auto nfb = neck_motor.feedback();
        const auto hfb = head_motor.feedback();
        const auto yfb = yaw_motor.feedback();
        float pitch_deg = 0.0f;
        const bool pv = infantry_tunnel_imu_pitch_deg(pitch_deg);
        const float pitch_rate_deg = sample.has_gyro && sample.has_euler ? pitch_rate_deg_s : 0.0f;
        const char *state_txt = infantry_tunnel_state == InfantryTunnelState::Locked ? "locked" :
                                infantry_tunnel_state == InfantryTunnelState::Drive ? "drive" : "hold";
        const float yaw_actual_deg = yfb.data.position * kInfantryTunnelRad2Deg;
        const float head_display_deg = hfb.data.position * kInfantryTunnelRad2Deg +
            Config::InfantryTunnel::pitch_sign * (pitch_target.deg - pitch_deg);
        std::ostringstream infantry_tunnel_csv;
        infantry_tunnel_csv << std::fixed << std::setprecision(6) << now_s << ",," << state_txt << "," << (armed_snap ? 1 : 0) << ","
                  << (homing_snap ? 1 : 0) << "," << mode << "," << static_cast<int>(neck_state)
                  << "," << rc.ch0 << "," << rc.ch1 << "," << rc.ch2 << "," << rc.ch3
                  << "," << rc.ch4 << "," << rc.s1 << "," << rc.s2;
        infantry_tunnel_csv << std::fixed << std::setprecision(4);
        for (int i = 0; i < 4; ++i) {
            infantry_tunnel_csv << "," << ctgt[i] << "," << cmea[i] << "," << ccur[i];
        }
        infantry_tunnel_csv << std::setprecision(2) << "," << fmea[0] << "," << fcur[0] << "," << ftmp[0]
                  << "," << fmea[1] << "," << fcur[1] << "," << ftmp[1];
        infantry_tunnel_csv << std::setprecision(3) << "," << ttgt << "," << tvel << "," << ttor
                  << "," << tstat << "," << ttmos << "," << ttrot;
        infantry_tunnel_csv << std::setprecision(3)
                  << "," << nfb.data.position * kInfantryTunnelRad2Deg
                  << "," << neck_target_deg << "," << neck_cmd_deg
                  << "," << nfb.data.torque << "," << static_cast<int>(nfb.raw.status)
                  << "," << hfb.data.position * kInfantryTunnelRad2Deg
                  << "," << head_display_deg << "," << head_display_deg
                  << "," << hfb.data.torque << "," << static_cast<int>(hfb.raw.status)
                  << "," << yaw_actual_deg
                  << "," << (yaw_actual_deg - Config::InfantryTunnel::yaw_zero_deg)
                  << "," << yaw_target_deg << "," << yaw_cmd_deg << "," << yfb.data.torque
                  << "," << (pv ? pitch_deg : 0.0f)
                  << "," << gravity_hold_nm << "," << preload_nm << "," << 0.f
                  << "," << (friction_ready_snap ? 1 : 0)
                  << "," << yaw_world_deg << "," << yaw_world_target_deg
                  << "," << yaw_world_control << "," << yfb.data.velocity * kInfantryTunnelRad2Deg
                  << "," << yaw_rate_sensor.filtered * kInfantryTunnelRad2Deg << "," << yaw_loop.rate
                  << "," << yaw_loop.error_deg << "," << yaw_loop.tff << "," << yaw_loop.integral
                  << "," << tune.yaw_pos_kp << "," << tune.yaw_ki << "," << tune.yaw_damp_nm_s_per_rad
                  << "," << tune.yaw_speed_deg_s << "," << tune.yaw_accel_deg_s2
                  << "," << tune.yaw_rel_kp << "," << tune.yaw_rel_damp << "," << tune.yaw_rel_limit_nm
                  << "," << tune.yaw_max_torque_nm << "," << rearm.blocked << "," << lock_yaw_velocity
                  << "," << pitch_rate_deg
                  << "," << sweep.enabled << "," << sweep.follow << "," << sweep.phase << "," << sweep.completed
                  << "," << sweep.last_score << "," << sweep.best_score
                  << "," << sweep.best_kp << "," << sweep.best_damp
                  << "," << sweep.fine << "," << sweep.search.checked
                  << "," << sweep.search.elapsed << "," << sweep.search.winner_id
                  << "," << sweep.search.accepted << "," << sweep.search.previous.kp
                  << "," << sweep.search.previous.damp << "," << sweep.search.previous.ff
                  << "," << sweep.search.previous.follow << "," << sweep.search.previous.kd
                  << "," << sweep.search.previous.lead << "," << sweep.search.previous.accel
                  << "," << sweep.search.winner.ff << "," << sweep.search.winner.follow
                  << "," << sweep.search.winner.kd << "," << sweep.search.winner.lead
                  << "," << sweep.search.winner.accel << "," << sweep.search.result.rms
                  << "," << sweep.search.result.overshoot << "," << sweep.search.result.rebound
                  << "," << sweep.search.result.settling << "," << sweep.search.result.angle
                  << "," << sweep.search.result.effort
                  << "," << yaw_rate_sensor.raw * kInfantryTunnelRad2Deg << "," << yaw_loop.rate_ff_nm
                  << "," << follow_ff << "," << tune.yaw_rate_ff << "," << tune.follow_rate_ff
                  << std::setprecision(6) << "," << tune.follow_kp << "," << tune.follow_ki
                  << "," << tune.follow_kd << std::setprecision(3)
                  << "," << pitch_target.deg << ",0" << "," << level_paused
                  << "," << neck_plan_deg_s << "," << neck_plan_accel
                  << "," << nfb.data.velocity * kInfantryTunnelRad2Deg << "," << hfb.data.velocity * kInfantryTunnelRad2Deg
                  << "," << neck_integral << ",0," << neck_tff_log << "," << head_tff_log
                  << ",1" << "," << pitch_target.rate << "," << csv_log.dropped()
                  << "," << head_plan_deg_s << "," << tune.neck_head_ff << "," << 0.f
                  << "," << tune.neck_speed_deg_s << "," << tune.neck_accel_deg_s2
                  << "," << 0.f
                  << "," << neck_mit_vel_rad_s * kInfantryTunnelRad2Deg << "," << head_mit_vel_rad_s * kInfantryTunnelRad2Deg
                  << "," << neck_tau_est_nm << "," << head_tau_est_nm
                  << "," << neck_model_nm << "," << head_model_nm
                  << "," << 0.f << "," << tune.neck_gravity_scale
                  << "," << 0.f << "," << 0.f
                  << ",1," << tune.head_gravity_scale
                  << ",0,0,0"  // 已移除的头部前馈与积分字段在旧 CSV 中保留为零
                  << "," << tune.neck_speed_deg_s << "," << tune.neck_accel_deg_s2
                  << "," << sweep.local << "," << (!sweep.enabled && !robot_set->wheel_bench.enabled)
                  << "," << cascade.active << "," << cascade.ready << "," << cascade.phase
                  << "," << cascade.goal
                  << "," << cascade.stick_rate << "," << cascade.rate_error << "," << cascade.saturated
                  << std::setprecision(6) << "," << tune.yaw_angle_kp << "," << tune.yaw_angle_ki << "," << tune.yaw_angle_kd
                  << "," << tune.yaw_rate_kp << "," << tune.yaw_rate_ki << "," << tune.yaw_rate_kd
                  << "," << tune.yaw_rate_limit << "," << tune.yaw_tau_limit
                  // Retired brake, prediction and scaling fields keep the old CSV order.
                  << ",0," << follow_w << ",0,0"
                  << "," << cascade.angle_integral << "," << cascade.angle_d << "," << cascade.rate_d_nm
                  << ",0," << cascade.osc_amp << "," << cascade.osc_period << "," << cascade.osc_center
                  << "," << cascade.osc_ff << ",0"
                  << "," << cascade.rotor.diff << "," << cascade.rotor.diff_valid
                  << "," << yfb.data.velocity * kInfantryTunnelRad2Deg << ",0,1," << cascade.output_limit << ",0,1"
                  << "," << lock_trip << "," << lock_world << "," << lock_pred
                  << "," << lock_diff << "," << lock_diff_valid << "," << lock_count
                  << "," << pitch_request_deg_s << "," << tune.head_jog_speed_deg_s
                  << ",0,0"
                  << "," << head_command_kd << "," << pitch_slow
                  << ",1," << pitch_target.integral_deg_s << "," << tune.head_pos_ki
                  << "," << (!sweep.enabled && !robot_set->wheel_bench.enabled)
                  << "," << tune.yaw_mode_a_mit_kp << "," << tune.yaw_mode_a_mit_kd
                  << "," << std::quoted(last_lock, '"', '"') << "\n";
        csv_log.push(std::move(infantry_tunnel_csv).str());
    }
#endif

#endif  // CONFIG_INFANTRY_TUNNEL

    [[noreturn]] void GimbalT::task() {
#if defined(CONFIG_INFANTRY_TUNNEL) && !defined(GKD_MATCH)
        if (robot_set->yaw_sweep.enabled) rearm.trip();
#endif
        std::jthread shoot_thread(&Shoot::Shoot::task, &shoot);
        auto *socket = IO::io<SOCKET>["AUTO_AIM_CONTROL"];
#ifdef CONFIG_INFANTRY_TUNNEL
        const auto t0 = std::chrono::steady_clock::now();
        now_s = 0.0;
#ifdef __DEBUG__
        last_show_s = -1e9;
        last_csv_s = -1e9;
        {
            ::mkdir("build", 0755);
            char fname[96];
            const std::time_t tt = std::time(nullptr);
            std::tm tm_buf{};
            if (const std::tm *lt = std::localtime(&tt)) {
                tm_buf = *lt;
            }
            std::strftime(fname, sizeof(fname), "build/infantry_tunnel_robot_%Y%m%d_%H%M%S.csv", &tm_buf);
            if (csv_log.open(fname)) {
                std::ostringstream infantry_tunnel_csv;
                infantry_tunnel_csv << "t_s,event,state,armed,homing,mode,neck_state,ch0,ch1,ch2,ch3,ch4,s1,s2,"
                             "chassis_tgt0,chassis_meas0,chassis_cur0,"
                             "chassis_tgt1,chassis_meas1,chassis_cur1,"
                             "chassis_tgt2,chassis_meas2,chassis_cur2,"
                             "chassis_tgt3,chassis_meas3,chassis_cur3,"
                             "friction_rotor0,friction_cur0,friction_temp0,"
                             "friction_rotor1,friction_cur1,friction_temp1,"
                             "trigger_target,trigger_vel,trigger_torque,trigger_status,"
                             "trigger_temp_mos,trigger_temp_rot,"
                             "neck_actual_deg,neck_target_deg,neck_cmd_deg,neck_torque,neck_status,"
                             "head_actual_deg,head_target_deg,head_cmd_deg,head_torque,head_status,"
                             "yaw_actual_deg,yaw_rel_deg,yaw_target_deg,yaw_cmd_deg,yaw_torque,"
                             "imu_pitch_deg,gravity_hold_nm,preload_nm,neck_hold_trim_nm,friction_ready,"
                             "yaw_world_deg,yaw_world_target_deg,yaw_world_control,yaw_velocity_deg_s,"
                             "yaw_world_rate_deg_s,yaw_target_rate_deg_s,yaw_error_deg,yaw_tff_nm,yaw_integral_nm,"
                             "yaw_pos_kp,yaw_ki,yaw_damp_nm_s_per_rad,yaw_speed_deg_s,yaw_accel_deg_s2,"
                             "yaw_rel_kp,yaw_rel_damp,yaw_rel_limit_nm,yaw_max_torque_nm,rearm_blocked,"
                             "lock_yaw_velocity_deg_s,imu_pitch_rate_deg_s,"
                             "ys_enabled,ys_follow,ys_phase,ys_completed,ys_score,ys_best,ys_kp,ys_damp,"
                             "ys_fine,yf_checked,yf_time,yf_winner,yf_accepted,"
                             "yf_last_kp,yf_last_damp,yf_last_ff,yf_last_follow,yf_last_kd,"
                             "yf_last_lead,yf_last_accel,yf_best_ff,yf_best_follow,yf_best_kd,"
                             "yf_best_lead,yf_best_accel,yf_rms,yf_overshoot,yf_rebound,"
                             "yf_settling,yf_angle,yf_effort,"
                             "yaw_world_raw_deg_s,yaw_rate_ff_nm,follow_ff_mps,yaw_rate_ff,follow_rate_ff,"
                             "follow_kp,follow_ki,follow_kd,pitch_target_deg,pitch_suspended,level_paused,"
                             "neck_plan_deg_s,neck_plan_accel_deg_s2,neck_velocity_deg_s,head_velocity_deg_s,"
                             "neck_integral_nm,head_integral_nm,neck_tff_nm,head_tff_nm,"
                             "pitch_weight,pitch_plan_deg_s,csv_dropped,head_plan_deg_s,neck_head_ff,neck_damp_nm_s_per_rad,"
                             "neck_down_speed_deg_s,neck_down_accel_deg_s2,neck_bottom_zone_deg,"
                             "neck_mit_vel_deg_s,head_mit_vel_deg_s,neck_tau_est_nm,head_tau_est_nm,"
                             "neck_model_nm,head_model_nm,neck_vel_ff,neck_gravity_scale,neck_accel_ff,neck_friction_ff,"
                             "head_vel_ff,head_gravity_scale,head_accel_ff,head_friction_ff,head_neck_accel_ff,"
                             "neck_speed_deg_s,neck_accel_deg_s2,ys_local,yc_enabled,yc_active,yc_ready,yc_phase,"
                             "yc_goal_deg,yc_stick_deg_s,yc_rate_error_deg_s,yc_saturated,yaw_angle_kp,"
                             "yaw_angle_ki,yaw_angle_kd,yaw_rate_kp,yaw_rate_ki,yaw_rate_kd,"
                             "yaw_rate_limit,yaw_tau_limit,yaw_release_brake,follow_w_mps,"
                             "yaw_rel_trip_deg_s,yaw_over_ms,yc_angle_i_deg_s,yc_angle_d_deg_s,yc_rate_d_nm,yaw_rel_base_deg_s,"
                             "yc_osc_amp,yc_osc_period,yc_osc_center_deg,yc_osc_ff_deg_s,yc_rel_limited,"
                             "yc_id7_diff_deg_s,yc_id7_diff_valid,yc_id7_pred_deg_s,yc_rel_budget_deg_s,"
                             "yc_torque_scale,yc_output_limit_nm,yc_reverse_brake,yc_follow_scale,"
                             "lock_yaw_trip_deg_s,lock_yaw_world_deg_s,lock_yaw_pred_deg_s,"
                             "lock_yaw_diff_deg_s,lock_yaw_diff_valid,lock_count,pitch_request_deg_s,"
                             "head_jog_speed_deg_s,head_accel_deg_s2,head_decel_deg_s2,head_command_kd,"
                             "pitch_slow,yc_simple,pitch_i_deg_s,head_pos_ki,yc_continuous,yaw_mode_a_mit_kp,yaw_mode_a_mit_kd,last_lock_reason\n";
                csv_log.push(std::move(infantry_tunnel_csv).str());
            }
        }
#endif
        using Clock = std::chrono::steady_clock;
        using namespace Config::InfantryTunnel;
#ifdef GKD_MATCH
        constexpr bool bench = false;
#else
        const bool bench = robot_set->yaw_sweep.enabled || robot_set->wheel_bench.enabled;
#endif
        static_assert(pitch_period == yaw_period);
        InfantryTunnelYaw::ControlSchedule schedule(Clock::now(), bench ? state_period : yaw_period, state_period);
#ifdef __DEBUG__
        auto next_vision_log = t0;
#endif
#else
        Types::ROBOT_MODE last_mode = robot_set->mode;
        int init_time = 0;
#endif
        while (true) {
#ifdef CONFIG_INFANTRY_TUNNEL
            std::this_thread::sleep_until(schedule.next);
            const auto tic = Clock::now();
            const bool state_tick = schedule.advance(tic);
            now_s = std::chrono::duration<double>(tic - t0).count();
            if (state_tick) {
                infantry_tunnel_tick(schedule.state_dt, schedule.gimbal_dt);
            } else {
                update_data();
                if (armed && sample.has_gyro && sample.has_euler) {
                    auto rc = infantry_tunnel_read_rc();
                    const bool hold = robot_set->infantry_tunnel_normal_controls() &&
                                      infantry_tunnel_state == InfantryTunnelState::Hold;
                    if (hold) rc = {};
                    if (hold || rc.fresh(RefereeRuntime::now_ms(), rc_timeout_ms)) {
                        infantry_tunnel_update_world_yaw(schedule.gimbal_dt);
                        infantry_tunnel_control_tick(schedule.gimbal_dt, rc);
                    }
                }
            }
            if (sample.has_euler && std::isfinite(sample.yaw) && std::isfinite(sample.pitch) &&
                std::isfinite(sample.roll)) {
                const Robot::SendAutoAimInfo pose{config.header, sample.yaw, sample.pitch, sample.roll, auto_aim_red};
                [[maybe_unused]] const bool sent = socket->send(pose);
#ifdef __DEBUG__
                if (sent && auto_aim_active && tic >= next_vision_log) {
                    LOG_INFO("Vision TX: yaw=%.6f pitch=%.6f roll=%.6f gimbal=%d\n",
                             sample.yaw, sample.pitch, sample.roll, config.gimbal_id);
                    next_vision_log = tic + std::chrono::milliseconds(100);
                }
#endif
            }
            if (!state_tick) continue;
            if (!armed && InfantryTunnelSafety::stop_requested.load()) {
                InfantryTunnelSafety::stopped.store(true);
                for (;;) std::this_thread::sleep_for(std::chrono::seconds(1));
            }
#ifndef GKD_MATCH
            infantry_tunnel_publish_telemetry();
#endif
            {
                std::lock_guard lock(robot_set->infantry_tunnel_mtx);
#ifdef GKD_MATCH
                // The chassis and RC still need these when the yaw step returns early.
                robot_set->infantry_tunnel_yaw_world_deg = yaw_world_deg;
                robot_set->infantry_tunnel_yaw_world_control = yaw_world_control;
#endif
                if (!robot_set->infantry_tunnel_rc.fresh(RefereeRuntime::now_ms(), rc_timeout_ms))
                    robot_set->auto_aim_status = false;
                if (!robot_set->auto_aim_status || robot_set->infantry_tunnel_fault) robot_set->clear_vision();
                else robot_set->expire_vision(Clock::now());
            }
#else
            update_data();

            if(last_mode != Types::ROBOT_INIT && robot_set->mode == Types::ROBOT_INIT){
                init_time = 0;
            }

            last_mode = robot_set->mode;

            if (robot_set->mode == Types::ROBOT_MODE::ROBOT_NO_FORCE) {
                yaw_motor.give_current = 0;
                pitch_motor.give_current = 0;
            } else if (robot_set->mode == Types::ROBOT_MODE::ROBOT_INIT) {
                robot_set->fric_led_open = false;
                0 >> yaw_relative_pid >> yaw_motor;
                0 >> pitch_absolute_pid >> pitch_motor;
                yaw_absolute_pid.clean();
                pitch_absolute_pid.clean();

                if (RefereeRuntime::chassis_output_enabled(
                        *robot_set,
                        RefereeRuntime::is_connected(*robot_set)))
                    init_time ++;

                // LOG_INFO("init time : %d\n",init_time);

                if(init_time > 3000){
                    *yaw_set = imu_yaw.yaw;
                    *pitch_set = imu_pitch.pitch;
                    robot_set->mode = Types::ROBOT_MODE::ROBOT_FOLLOW_GIMBAL;
                }

            }
            else if (robot_set->mode == Types::ROBOT_MODE::ROBOT_SEARCH) {
                static float delta = 0;
                static float delta_1 = 0;

                float yaw = (sin(delta) - 1) * (M_PIf / 2);
                float pitch = sin(delta_1) * 0.30 + 0.165;
                delta += 0.001;
                delta_1 += 0.003;

                if (config.gimbal_id == 1) {
                    yaw >> yaw_relative_pid >> yaw_motor;
                } else {
                    -yaw >> yaw_relative_pid >> yaw_motor;
                }
                *pitch_set = std::clamp((double)pitch, -0.18, 0.51);
                *pitch_set >> pitch_absolute_pid >> pitch_motor;
            } else {
                // NOTE: 抽象双头限位
                MUXDEF(
                    CONFIG_SENTRY, static float yr; static flz
                    if (config.gimbal_id == 1 && (yr < -2.6 || yr > 0.5)) {
                        if (yr > 0)
                            ty = robot_set->gimbal_sentry_yaw - (0.5);
                        else
                            ty = robot_set->gimbal_sentry_yaw - (-2.6);
                    } else if (config.gimbal_id == 2 && (yr < -0.5 || yr > 2.6)) {
                        if (yr > 0)
                            ty = robot_set->gimbal_sentry_yaw - 2.6;
                        else
                            ty = robot_set->gimbal_sentry_yaw - (-0.5);
                    } else { ty = *yaw_set; }

                    ty >>
                    yaw_absolute_pid >> yaw_motor;
                    , *yaw_set >> yaw_absolute_pid >> yaw_motor;)
                // LOG_INFO("yaw set %f, imu yaw %f\n", *yaw_set, imu_yaw.yaw);
                //LOG_INFO("mode:%d\n", robot_set->mode);
                // LOG_INFO("%f\n", *pitch_set);
#ifdef CONFIG_INFANTRY
                *pitch_set = std::clamp(*pitch_set, -0.2f, 0.275f);
#endif
                *pitch_set >> pitch_absolute_pid >> pitch_motor;
                //LOG_INFO("status::%d\n", robot_set->auto_aim_status);
            }
            Robot::SendAutoAimInfo pkg;
            pkg.header = config.header;
            MUXDEF(CONFIG_SENTRY, pkg.yaw = fake_yaw_abs, pkg.yaw = imu_yaw.yaw);
            pkg.pitch = imu_pitch.pitch;
            pkg.roll = imu_yaw.roll;
            pkg.red = robot_set->referee_info.game_robot_status_data.robot_id < 100;
            socket->send(pkg);
#endif

#ifdef CONFIG_INFANTRY_TUNNEL
#ifdef __DEBUG__
            if (robot_set->yaw_sweep.local) infantry_tunnel_show();
            if (now_s - last_csv_s >= Config::InfantryTunnel::log_period_s) {
                // 以绝对周期调度，控制线程偶尔延迟时不补写重复样本。
                last_csv_s = now_s - last_csv_s >= 2 * Config::InfantryTunnel::log_period_s
                    ? now_s : last_csv_s + Config::InfantryTunnel::log_period_s;
                infantry_tunnel_write_csv();
            }
#endif
#else
            UserLib::sleep_ms(config.ControlTime);
#endif
        }
    }

}  // namespace Gimbal
