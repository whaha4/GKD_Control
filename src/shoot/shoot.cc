#include "shoot.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <iostream>

#include "logger.hpp"
#include "macro_helpers.hpp"
#include "pid_controller.hpp"
#include "referee_runtime.hpp"
#include "robot_type_config.hpp"
#include "types.hpp"
#include "user_lib.hpp"
#include "utils.hpp"

namespace Shoot
{
    namespace {
        constexpr uint8_t REF_GAME_TYPE_INFANTRY_DUEL = 5U;
        constexpr float INFANTRY_DUEL_HEAT_BLOCK_RATIO = 0.55f;

        enum class HeatMode : uint8_t
        {
            Unknown = 0,
            Burst = 1,
            Cooling = 2
        };

        HeatMode infer_heat_mode(uint16_t heat_limit, uint16_t cooling_rate) {
            if (heat_limit >= 200U && cooling_rate <= 16U) {
                return HeatMode::Burst;
            }
            if (heat_limit <= 120U && cooling_rate >= 20U) {
                return HeatMode::Cooling;
            }
            return HeatMode::Unknown;
        }

        const char* heat_mode_to_cstr(HeatMode mode) {
            switch (mode) {
                case HeatMode::Burst:
                    return "burst";
                case HeatMode::Cooling:
                    return "cooling";
                default:
                    return "unknown";
            }
        }

        int32_t heat_block_margin(HeatMode mode) {
            switch (mode) {
                case HeatMode::Burst:
                    return 45;
                case HeatMode::Cooling:
                    return 30;
                default:
                    return 40;
            }
        }

        int32_t heat_release_margin(HeatMode mode) {
            switch (mode) {
                case HeatMode::Burst:
                    return 70;
                case HeatMode::Cooling:
                    return 50;
                default:
                    return 60;
            }
        }

        bool is_infantry_duel_mode(const Robot::Robot_set& robot) {
            return robot.referee_info.game_status_data.game_type == REF_GAME_TYPE_INFANTRY_DUEL;
        }
    }  // namespace

    Shoot::Shoot(const ShootConfig& config)
#ifdef CONFIG_BUBIN
        : friction_ramp(Config::FRICTION_ADD_SPEED, Config::SHOOT_CONTROL_TIME * 1e-3f),
          left_friction(config.left_friction_motor_config),
          right_friction(config.right_friction_motor_config),
          dm_trigger(config.dm_trigger_motor_config.value()),
          gimbal_id(config.gimbal_id) {
    }
#else
        : friction_ramp(Config::FRICTION_ADD_SPEED, Config::SHOOT_CONTROL_TIME * 1e-3f),
          left_friction(config.left_friction_motor_config),
          right_friction(config.right_friction_motor_config),
          trigger(config.trigger_motor_config),
          gimbal_id(config.gimbal_id) {
        left_friction.setCtrl(
            Pid::PidPosition(
                config.friction_speed_pid_config, left_friction.data_.output_linear_velocity));
        right_friction.setCtrl(
            Pid::PidPosition(
                config.friction_speed_pid_config, right_friction.data_.output_linear_velocity));
        trigger.setCtrl(
            Pid::PidPosition(
                config.trigger_speed_pid_config, trigger.data_.output_angular_velocity));
    }
#endif

    void Shoot::init(const std::shared_ptr<Robot::Robot_set>& robot) {
        robot_set = robot;
#ifdef CONFIG_BUBIN
        left_friction.set_offline_time(static_cast<uint32_t>(Config::Bubin::friction_timeout_s * 1000.0f));
        right_friction.set_offline_time(static_cast<uint32_t>(Config::Bubin::friction_timeout_s * 1000.0f));
        left_friction.enable();
        right_friction.enable();
        Hardware::DMMotorManager::register_motor(dm_trigger);
        if (!dm_trigger.registered()) {
            LOG_ERR("Shoot bubin: dm_trigger register failed\n");
        }
#else
        left_friction.enable();
        right_friction.enable();
        trigger.enable();
#endif
    }

    [[noreturn]] void Shoot::task() {
#ifdef CONFIG_BUBIN
        bubin_task();
#else
        static int delta = 0;
        static uint16_t heat_log_div = 0U;
        static bool heat_blocked = false;
        static bool last_shoot_heat = true;
        static HeatMode last_heat_mode = HeatMode::Unknown;
        auto timest = std::chrono::steady_clock::now();
        bool isJamFlag = false;
        while (true) {
            const uint64_t now_ms = RefereeRuntime::now_ms();
            const bool referee_connected = RefereeRuntime::is_connected(*robot_set, now_ms);
            const bool shooter_output_enabled =
                RefereeRuntime::shooter_output_enabled(*robot_set, referee_connected);

            if(!shooter_output_enabled) {
                trigger.set_zero();
                trigger.controller.clean();
                left_friction.set_zero();
                right_friction.set_zero();
                friction_ramp.out = 0.f;
                robot_set->friction_real_state = false;
                robot_set->fric_led_open = false;
                UserLib::sleep_ms(Config::SHOOT_CONTROL_TIME);
                continue;
            }
            if (robot_set->mode == Types::ROBOT_MODE::ROBOT_NO_FORCE) {
                left_friction.set(0);
                right_friction.set(0);
                trigger.set(0);
            }
            // LOG_INFO("open?:%d\n", robot_set->friction_open);
            friction_ramp.update(robot_set->friction_open ? Config::FRICTION_MAX_SPEED : 0.f);

            // friction really open?
            robot_set->friction_real_state =
                left_friction.data_.output_linear_velocity < 0.5 &&
                        right_friction.data_.output_linear_velocity < 0.5
                    ? false
                    : true;
            robot_set->fric_led_open = left_friction.motor_measure_.speed_rpm < -4000.0 && 
                    right_friction.motor_measure_.speed_rpm > 4000.0;
            // LOG_INFO(
            //     "ramp %f %f\n", friction_ramp.out, right_friction.data_.output_linear_velocity);

            left_friction.set(-friction_ramp.out);
            right_friction.set(friction_ramp.out);

            // if(left_friction.data_.output_linear_velocity ||
            // right_friction.data_.output_linear_velocity )
            // {
            //     LOG_INFO("set: %f,left: %f, right: %f\n", friction_ramp.out,
            //     left_friction.data_.output_linear_velocity,
            //     right_friction.data_.output_linear_velocity); std::stringstream ss;
            //      ss << "set: " << friction_ramp.out
            //     << ", left: " << left_friction.data_.output_linear_velocity
            //     << ", right: " << right_friction.data_.output_linear_velocity
            //     << "\n";
            //     std::string log_content = ss.str();
            //     logger.into_txt("../../../../log/fric_log.txt", log_content);

            // }
            
            const uint16_t heat_limit =
                robot_set->referee_info.game_robot_status_data.shooter_cooling_limit;
            const uint16_t cooling_rate =
                robot_set->referee_info.game_robot_status_data.shooter_cooling_rate;
            const uint16_t current_heat = MUXDEF(
                CONFIG_HERO,
                robot_set->referee_info.power_heat_data.shooter_id_1_42_mm_cooling_heat,
                robot_set->referee_info.power_heat_data.shooter_id_1_17_mm_cooling_heat);
            const int32_t heat_margin =
                static_cast<int32_t>(heat_limit) - static_cast<int32_t>(current_heat);
            const HeatMode heat_mode = infer_heat_mode(heat_limit, cooling_rate);
            int32_t block_margin = heat_block_margin(heat_mode);
            int32_t release_margin = heat_release_margin(heat_mode);
            const bool infantry_duel_mode =
                referee_connected && is_infantry_duel_mode(*robot_set);
            if (infantry_duel_mode && heat_limit > 0U) {
                 const int32_t duel_margin = std::max(
                    1,
                    static_cast<int32_t>(
                        static_cast<float>(heat_limit) * (1.0f - INFANTRY_DUEL_HEAT_BLOCK_RATIO)));
                block_margin = duel_margin;
                release_margin = duel_margin;
            }

            if (referee_connected && heat_limit > 0U) {
                if (heat_blocked) {
                    if (heat_margin >= release_margin) {
                        heat_blocked = false;
                    }
                } else if (heat_margin <= block_margin) {
                    heat_blocked = true;
                }
            } else {
                heat_blocked = false;
            }
            const bool shoot_heat = !heat_blocked;

            bool remain_bullet = referee_connected
                                     ? MUXDEF(
                                           CONFIG_HERO,
                                           robot_set->referee_info.bullet_allowance_data
                                                   .bullet_allowance_num_42_mm > 0,
                                           MUXDEF(
                                               CONFIG_INFANTRY,
                                               robot_set->referee_info.bullet_allowance_data
                                                       .bullet_allowance_num_17_mm > 0,
                                               robot_set->referee_info.bullet_allowance_data
                                                       .bullet_allowance_num_17_mm > 0))
                                     : true;

            bool referee_fire_allowance = referee_connected
                                              ? ((shoot_heat && remain_bullet) ||
                                                 (!((robot_set->referee_info.game_status_data
                                                         .game_progress &
                                                     0x0f) == 4) &&
                                                  (robot_set->auto_aim_status != 1 ||
                                                   robot_set->cv_fire == 1)))
                                              : true;
            const bool friction_ok = isFrictionOK();

            if (last_shoot_heat != shoot_heat || last_heat_mode != heat_mode) {
                LOG_INFO(
                    "[HEAT_CTRL] allow:%s match:%s mode:%s heat:%u/%u margin:%d blk:%d rel:%d ref:%s\n",
                    shoot_heat ? "on" : "off",
                    infantry_duel_mode ? "1v1" : "3v3",
                    heat_mode_to_cstr(heat_mode),
                    current_heat,
                    heat_limit,
                    static_cast<int>(heat_margin),
                    static_cast<int>(block_margin),
                    static_cast<int>(release_margin),
                    referee_connected ? "on" : "off");
                last_shoot_heat = shoot_heat;
                last_heat_mode = heat_mode;
            }

            if (++heat_log_div >= 100U) {
                heat_log_div = 0U;

                // LOG_INFO(
                //     "[HEAT_MON] ref:%s mode:%s heat:%u/%u margin:%d cool:%u bullet:%u allow:%s prog:%u fric:%s fric_ok:%s shoot:%s no_force:%s\n",
                //     referee_connected ? "on" : "off",
                //     heat_mode_to_cstr(heat_mode),
                //     current_heat,
                //     heat_limit,
                //     static_cast<int>(heat_margin),
                //     cooling_rate,
                //     remain_bullets,
                //     referee_fire_allowance ? "on" : "off",
                //     static_cast<unsigned>(robot_set->referee_info.game_status_data.game_progress & 0x0FU),
                //     robot_set->friction_real_state ? "on" : "off",
                //     friction_ok ? "on" : "off",
                //     (robot_set->shoot_open & gimbal_id) ? "on" : "off",
                //     robot_set->mode == Types::ROBOT_MODE::ROBOT_NO_FORCE ? "on" : "off");
            }

            // LOG_INFO(
            //     "referee fire allowance %d %d %d %d %d\n",
            //     referee_fire_allowance,
            //     remain_bullet,
            //     shoot_heat,
            //     robot_set->referee_info.power_heat_data.shooter_id_1_17_mm_cooling_heat,
            //     robot_set->referee_info.game_robot_status_data.shooter_cooling_limit);

            // if(robot_set->shoot_open)
            // {
            //     LOG_INFO("set: %f,left: %f, right: %f\n", friction_ramp.out,
            //     left_friction.data_.output_linear_velocity,
            //     right_friction.data_.output_linear_velocity); std::stringstream ss; ss << "set: "
            //     << Config::CONTINUE_TRIGGER_SPEED
            //     << ", trigger: " << trigger.data_.output_angular_velocity
            //     << "\n";
            //     std::string log_content = ss.str();
            //     logger.into_txt("../../../../log/trigger_log.txt", log_content);
            // }

            if (robot_set->mode == Types::ROBOT_MODE::ROBOT_NO_FORCE ||
                !(robot_set->shoot_open & gimbal_id) || !referee_fire_allowance ||
                !robot_set->friction_real_state || !friction_ok) {
                trigger.set_zero();
            } else {
                if (isJamFlag) {
                    LOG_INFO("%d\n", trigger.motor_measure_.given_current);
                    LOG_INFO("jam%d\n", delta++);
                    if (std::chrono::duration_cast<std::chrono::milliseconds>(
                            std::chrono::steady_clock::now() - timest)
                            .count() > 50) {
                        isJamFlag = false;
                    }
                } else if (isJam()) {
                    trigger.set_zero();
                    LOG_INFO("%d\n", trigger.motor_measure_.given_current);
                    LOG_INFO("jam%d\n", delta++);

                    isJamFlag = true;
                    timest = std::chrono::steady_clock::now();

                } else {
                    trigger.set(Config::CONTINUE_TRIGGER_SPEED);
                }
            }
            // LOG_INFO("friic velo:%d\n", left_friction.motor_measure_.speed_rpm);
            UserLib::sleep_ms(Config::SHOOT_CONTROL_TIME);
        }
#endif  // CONFIG_BUBIN
    }

#ifdef CONFIG_BUBIN
    void Shoot::set_bubin_fault(const char *reason) {
        std::lock_guard lock(robot_set->bubin_mtx);
        if (!robot_set->bubin_fault) {
            robot_set->bubin_fault = true;
            robot_set->bubin_fault_reason = reason;
        }
        robot_set->bubin_fire = false;
        robot_set->bubin_shoot_allowed = false;
    }

    [[noreturn]] void Shoot::bubin_task() {
        using namespace Config::Bubin;
        const fp32 dt = control_period_s;
        bool last_fire = false;
        while (true) {
            const auto tic = std::chrono::steady_clock::now();
            bool armed = false, allowed = false, fire = false, fault = false;
            Robot::Robot_set::Bubin_tune tune{};
            {
                std::lock_guard lock(robot_set->bubin_mtx);
                armed = robot_set->bubin_armed && !robot_set->yaw_sweep.enabled;
                allowed = robot_set->bubin_shoot_allowed;
                fire = robot_set->bubin_fire;
                fault = robot_set->bubin_fault;
                tune = robot_set->bubin_tune;
            }
            if (fault) {
                allowed = false;
                fire = false;
            }
            {
                std::lock_guard lock(robot_set->bubin_mtx);
                robot_set->bubin_friction_ok = !left_friction.offline() && !right_friction.offline();
            }
            if (fire && !last_fire) {
                LOG_INFO("开始射击(S1上) bubin: 摩擦轮 +/-%.1f rad/s，等待摩擦轮达到目标速度后启动拨弹 %.1f rad/s\n",
                         tune.friction_speed_rad_s,
                         trigger_sign * tune.trigger_speed_rad_s);
            } else if (!fire && last_fire) {
                LOG_INFO("停止射击 bubin（拨弹4310失能）\n");
            }
            last_fire = fire;

            // ---- 摩擦轮 3508 速度环 ----
            for (int i = 0; i < 2; ++i) {
                Hardware::DJIMotor &m = (i == 0) ? left_friction : right_friction;
                if (!armed) {
                    friction_integral[i] = 0.0f;
                    friction_currents[i] = 0.0f;
                    m.give_current = 0;
                    std::lock_guard lock(robot_set->bubin_mtx);
                    robot_set->bubin_fric_meas[i] = m.data_.rotor_angular_velocity;
                    robot_set->bubin_fric_cur[i] = 0;
                    robot_set->bubin_fric_temp[i] = m.motor_measure_.temperate;
                    continue;
                }
                if (m.offline()) {
                    friction_integral[i] = 0.0f;
                    friction_currents[i] = 0.0f;
                    m.give_current = 0;
                    if (fire) {
                        set_bubin_fault("摩擦轮反馈超时");
                        fire = false;
                    }
                    continue;
                }
                if (fire && m.motor_measure_.temperate > friction_temp_limit) {
                    set_bubin_fault("摩擦轮温度超限");
                    fire = false;
                }
                const fp32 dir = (i == 0) ? 1.0f : -1.0f;
                const fp32 target_out = fire ? dir * tune.friction_speed_rad_s : 0.0f;
                const fp32 target_rotor = target_out * friction_gear;
                if (target_out == 0.0f) {
                    friction_integral[i] = 0.0f;
                }
                const fp32 measured = m.data_.rotor_angular_velocity;
                const fp32 err = target_rotor - measured;
                const fp32 p = friction_kp * err;
                const fp32 raw = p + friction_integral[i];
                if (target_out != 0.0f && (std::abs(raw) <= friction_max_out || raw * err <= 0.0f)) {
                    friction_integral[i] = std::clamp(
                        friction_integral[i] + friction_ki * err * (dt / 0.005f),
                        -friction_max_i, friction_max_i);
                }
                const fp32 out = std::clamp(p + friction_integral[i],
                                            -friction_max_out, friction_max_out);
                friction_currents[i] = out;
                m.give_current = static_cast<int16_t>(out);
                std::lock_guard lock(robot_set->bubin_mtx);
                robot_set->bubin_fric_meas[i] = measured;
                robot_set->bubin_fric_cur[i] = m.give_current;
                robot_set->bubin_fric_temp[i] = m.motor_measure_.temperate;
            }

            // ---- 摩擦轮升速判定：两侧都达到目标速度后才允许拨弹启动 ----
            // 达标后 shot_friction_ready 在本次 fire 期间锁存，之后摩擦轮速度波动
            // 不会让拨弹停转；换档/松开 S1 后复位，下次射击重新等待升速。
            if (!armed || !allowed || !fire || fault) {
                shot_friction_ready = false;
            } else if (!shot_friction_ready) {
                const fp32 left_target = tune.friction_speed_rad_s * friction_gear;
                const fp32 right_target = -tune.friction_speed_rad_s * friction_gear;
                const fp32 left_meas = left_friction.data_.rotor_angular_velocity;
                const fp32 right_meas = right_friction.data_.rotor_angular_velocity;
                const fp32 ratio = std::clamp(tune.friction_ready_ratio, 0.3f, 1.05f);
                const bool left_ok =
                    std::abs(left_target) < 1.0f ||
                    (left_meas * left_target > 0.0f &&
                     std::abs(left_meas) >= std::abs(left_target) * ratio);
                const bool right_ok =
                    std::abs(right_target) < 1.0f ||
                    (right_meas * right_target > 0.0f &&
                     std::abs(right_meas) >= std::abs(right_target) * ratio);
                if (left_ok && right_ok) {
                    shot_friction_ready = true;
                    LOG_INFO("摩擦轮达到目标速度 bubin: 左%.0f/右%.0f rad/s（目标 %.0f），启动拨弹 %.1f rad/s\n",
                             left_meas, right_meas, std::abs(left_target),
                             trigger_sign * tune.trigger_speed_rad_s);
                }
            }

            // ---- 拨弹 DM4310 速度模式 ----
            // 只在真正开火(fire)且摩擦轮已升速达标后使能；S1 不在射击位时立即失能。
            // 之前 allowed 就使能并用速度 0 保持，机构负载让电机长期输出约 -7 N·m，
            // 导致线圈过热、反馈状态变成 12，进而使能超时循环锁机。
            bool want_trigger = allowed && fire && !fault && shot_friction_ready;
            bool trigger_faulted = false;
            float pub_target = 0.0f;
            if (want_trigger) {
                if (!trigger_ready) {
                    if (!trigger_deadline_set) {
                        dm_trigger.set_velocity(0.0f);
                        dm_trigger.enable();
                        trigger_jam.reset();
                        trigger_enable_deadline = std::chrono::steady_clock::now() +
                            std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                                std::chrono::duration<double>(trigger_enable_timeout_s));
                        trigger_deadline_set = true;
                        LOG_INFO("射击档 bubin：使能拨弹4310\n");
                    } else {
                        dm_trigger.set_velocity(0.0f);
                        const auto fb = dm_trigger.feedback();
                        if (!dm_trigger.offline() && fb.raw.status > Hardware::DMProtocol::kEnabled) {
                            char reason[64];
                            std::snprintf(reason, sizeof(reason), "拨弹4310状态异常 %u",
                                          static_cast<unsigned>(fb.raw.status));
                            set_bubin_fault(reason);
                            trigger_faulted = true;
                        } else if (!dm_trigger.offline() && fb.raw.status == Hardware::DMProtocol::kEnabled) {
                            trigger_ready = true;
                            trigger_deadline_set = false;
                            LOG_INFO("拨弹4310已使能 bubin\n");
                        } else if (std::chrono::steady_clock::now() > trigger_enable_deadline) {
                            set_bubin_fault("拨弹4310使能超时");
                            trigger_faulted = true;
                        }
                    }
                } else {
                    const auto fb = dm_trigger.feedback();
                    if (dm_trigger.offline()) {
                        set_bubin_fault("拨弹4310反馈掉线");
                        trigger_faulted = true;
                    } else if (fb.raw.status != Hardware::DMProtocol::kEnabled) {
                        char reason[64];
                        std::snprintf(reason, sizeof(reason), "拨弹4310状态异常 %u",
                                      static_cast<unsigned>(fb.raw.status));
                        set_bubin_fault(reason);
                        trigger_faulted = true;
                    } else if (std::max<int>(fb.raw.tmos, fb.raw.trot) > temp_limit_c) {
                        set_bubin_fault("拨弹4310温度超限");
                        trigger_faulted = true;
                    } else {
                        const fp32 forward = std::clamp(trigger_sign * tune.trigger_speed_rad_s,
                                                        -trigger_max_speed * 3.0f,
                                                        trigger_max_speed * 3.0f);
                        const TriggerJam::Config jam_cfg{
                            .speed_threshold = std::max(0.0f, tune.trigger_jam_speed_rad_s),
                            .torque_threshold = std::max(0.0f, tune.trigger_jam_torque_nm),
                            .detect_time = std::max(0.02f, tune.trigger_jam_detect_s),
                            .back_speed = std::max(0.0f, tune.trigger_jam_back_speed_rad_s),
                            .back_time = std::max(0.0f, tune.trigger_jam_back_time_s),
                            .cooldown_time = trigger_jam_cooldown_s,
                            .clear_time = trigger_jam_clear_s,
                            .max_retries = trigger_jam_max_retries,
                        };
                        const fp32 target = trigger_jam.step(jam_cfg, forward, fb.data.velocity,
                                                             fb.data.torque, dt);
                        if (trigger_jam.just_tripped) {
                            LOG_INFO("拨弹卡弹：速度 %.2f rad/s 力矩 %.2f N·m，反转 %.1f rad/s 脱困"
                                     "（第 %d/%d 次）\n",
                                     fb.data.velocity, fb.data.torque,
                                     tune.trigger_jam_back_speed_rad_s,
                                     trigger_jam.retries, trigger_jam_max_retries);
                        } else if (trigger_jam.just_cleared) {
                            LOG_INFO("拨弹恢复正常转动，重置脱困计数\n");
                        }
                        const fp32 speed_limit =
                            std::max({std::abs(forward), trigger_max_speed,
                                      std::max(0.0f, tune.trigger_jam_back_speed_rad_s)}) + 7.0f;
                        if (trigger_jam.fault) {
                            set_bubin_fault("拨弹卡弹无法解除");
                            trigger_faulted = true;
                        } else if (std::abs(fb.data.velocity) > speed_limit) {
                            set_bubin_fault("拨弹4310速度超限");
                            trigger_faulted = true;
                        } else if (std::abs(fb.data.torque) > trigger_guard_torque) {
                            set_bubin_fault("拨弹4310力矩超限");
                            trigger_faulted = true;
                        } else {
                            dm_trigger.set_velocity(target);
                            pub_target = target;
                        }
                    }
                }
            }
            if (trigger_faulted) {
                dm_trigger.disable();
                trigger_ready = false;
                trigger_deadline_set = false;
                shot_friction_ready = false;
                trigger_jam.reset();
                pub_target = 0.0f;
            } else if (!want_trigger) {
                dm_trigger.set_velocity(0.0f);
                dm_trigger.disable();
                trigger_ready = false;
                trigger_deadline_set = false;
                trigger_jam.reset();
            }
            {
                const auto tfb = dm_trigger.feedback();
                std::lock_guard lock(robot_set->bubin_mtx);
                robot_set->bubin_trigger_target = pub_target;
                robot_set->bubin_trigger_vel = tfb.data.velocity;
                robot_set->bubin_trigger_torque = tfb.data.torque;
                robot_set->bubin_trigger_status = tfb.raw.status;
                robot_set->bubin_trigger_temp_mos = tfb.raw.tmos;
                robot_set->bubin_trigger_temp_rot = tfb.raw.trot;
                robot_set->bubin_trigger_jam_state = static_cast<int>(trigger_jam.state);
                robot_set->bubin_trigger_jam_retries = trigger_jam.retries;
                robot_set->bubin_friction_ready = shot_friction_ready;
            }

            const auto period = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                std::chrono::duration<double>(dt));
            const auto elapsed = std::chrono::steady_clock::now() - tic;
            if (elapsed < period) {
                std::this_thread::sleep_for(period - elapsed);
            }
        }
    }
#endif

#ifndef CONFIG_BUBIN
    bool Shoot::isJam() {
        return trigger.motor_measure_.given_current > 4000 && trigger.motor_measure_.speed_rpm < 1;
    }

    bool Shoot::isFrictionOK() {
        return std::abs(left_friction.data_.output_linear_velocity) > 1.7 &&
               std::abs(right_friction.data_.output_linear_velocity) > 1.7;
    }
#endif

}  // namespace Shoot
