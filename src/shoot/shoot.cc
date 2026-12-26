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
        : gimbal_id(config.gimbal_id),
          left_friction(config.left_friction_motor_config),
          right_friction(config.right_friction_motor_config),
#ifdef CONFIG_INFANTRY_TUNNEL
          dm_trigger(config.dm_trigger_motor_config.value()),
#else
          trigger(config.trigger_motor_config),
#endif
          friction_ramp(Config::FRICTION_ADD_SPEED, Config::SHOOT_CONTROL_TIME * 1e-3f) {
        left_friction.setCtrl(
            Pid::PidPosition(
                config.friction_speed_pid_config, left_friction.data_.output_linear_velocity));
        right_friction.setCtrl(
            Pid::PidPosition(
                config.friction_speed_pid_config, right_friction.data_.output_linear_velocity));
#ifndef CONFIG_INFANTRY_TUNNEL
        trigger.setCtrl(
            Pid::PidPosition(
                config.trigger_speed_pid_config, trigger.data_.output_angular_velocity));
#endif
    }

    void Shoot::update_friction(float left_target) {
        friction_ramp.update(left_target);
        left_friction.set(friction_ramp.out);
        right_friction.set(-friction_ramp.out);
    }

    void Shoot::init(const std::shared_ptr<Robot::Robot_set>& robot) {
        robot_set = robot;
        left_friction.enable();
        right_friction.enable();
#ifdef CONFIG_INFANTRY_TUNNEL
        Hardware::DMMotorManager::register_motor(dm_trigger);
        if (!dm_trigger.registered()) {
            LOG_ERR("Shoot infantry_tunnel: dm_trigger register failed\n");
        }
#else
        trigger.enable();
#endif
    }

    [[noreturn]] void Shoot::task() {
#ifdef CONFIG_INFANTRY_TUNNEL
        infantry_tunnel_task();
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
            update_friction(robot_set->friction_open ? -Config::FRICTION_MAX_SPEED : 0.f);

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
#endif  // CONFIG_INFANTRY_TUNNEL
    }

#ifdef CONFIG_INFANTRY_TUNNEL
    void Shoot::set_infantry_tunnel_fault(const char *reason) {
        std::lock_guard lock(robot_set->infantry_tunnel_mtx);
        if (!robot_set->infantry_tunnel_fault) {
            robot_set->infantry_tunnel_fault = true;
            robot_set->infantry_tunnel_fault_reason = reason;
        }
        robot_set->infantry_tunnel_shoot = {};
        robot_set->infantry_tunnel_shoot_allowed = false;
    }

    void Shoot::infantry_tunnel_step() {
        using namespace Config::InfantryTunnel;
        const fp32 dt = control_period_s;
        bool standby, armed, spin, fire;
        Robot::Robot_set::InfantryTunnel_tune tune{};
        {
            std::lock_guard lock(robot_set->infantry_tunnel_mtx);
            const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                std::chrono::steady_clock::now().time_since_epoch()).count();
            standby = robot_set->infantry_tunnel_armed && robot_set->infantry_tunnel_normal_controls() &&
                      !robot_set->infantry_tunnel_fault && !InfantryTunnelSafety::stop_requested.load();
            armed = standby && robot_set->infantry_tunnel_rc.fresh(ms, rc_timeout_ms) &&
                    !robot_set->infantry_tunnel_homing && robot_set->infantry_tunnel_shoot_allowed;
            spin = armed && robot_set->infantry_tunnel_shoot.friction;
            robot_set->expire_vision(std::chrono::steady_clock::now());
            const bool manual = robot_set->infantry_tunnel_rc.s1 == S1_MIDDLE && !robot_set->auto_aim_status;
            const bool vision = robot_set->auto_aim_status && robot_set->infantry_tunnel_auto_aim_active &&
                                robot_set->is_aiming && robot_set->cv_fire;
            fire = feeder_output_enabled && spin && robot_set->infantry_tunnel_shoot.trigger && (manual || vision);
            if (robot_set->infantry_tunnel_shoot.check_speed) {
                shot_friction_ready = false;
                robot_set->infantry_tunnel_shoot.check_speed = false;
            }
            tune = robot_set->infantry_tunnel_tune;
        }

        const float target = std::clamp(tune.friction_speed_rad_s * left_friction.data_.radius,
                                        0.f, Config::FRICTION_MAX_SPEED);
        float speed[2];
        int temp[2];
        bool online, at_speed, overtemperature;
        {
            std::scoped_lock lock(left_friction.feedback_mutex, right_friction.feedback_mutex);
            speed[0] = left_friction.data_.rotor_angular_velocity;
            speed[1] = right_friction.data_.rotor_angular_velocity;
            temp[0] = left_friction.motor_measure_.temperate;
            temp[1] = right_friction.motor_measure_.temperate;
            const float left = left_friction.data_.output_linear_velocity;
            const float right = right_friction.data_.output_linear_velocity;
            online = !left_friction.offline() && !right_friction.offline() &&
                     std::isfinite(left) && std::isfinite(right);
            overtemperature = std::max(temp[0], temp[1]) > friction_temp_limit;
            if (!armed || !online || overtemperature || !std::isfinite(target)) {
                friction_ramp.clear();
                left_friction.controller.clean();
                right_friction.controller.clean();
                left_friction.set_zero();
                right_friction.set_zero();
            } else {
                update_friction(spin ? target : 0.f);
            }
            at_speed = spin && online && !overtemperature &&
                       InfantryTunnelSafety::friction_at_speed(target, tune.friction_ready_ratio, left, right);
        }
        if (spin && overtemperature) {
            set_infantry_tunnel_fault("Friction wheel overtemperature");
            standby = fire = false;
        }
        shot_friction_ready = fire && online && std::isfinite(target) && target > 0.f &&
                              (shot_friction_ready || at_speed);

        // ---- 拨弹 DM4310 速度模式 ----
        bool trigger_faulted = false;
        float pub_target = 0.0f;
        const bool enable_trigger = feeder_output_enabled && standby;
        if (enable_trigger) {
            if (!trigger_ready) {
                if (!trigger_deadline_set) {
                    dm_trigger.enable();
                    dm_trigger.set_velocity(0.0f);
                    trigger_jam.reset();
                    trigger_enable_deadline = std::chrono::steady_clock::now() +
                        std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                            std::chrono::duration<double>(trigger_enable_timeout_s));
                    trigger_deadline_set = true;
                } else {
                    dm_trigger.set_velocity(0.0f);
                    const auto fb = dm_trigger.feedback();
                    if (!dm_trigger.offline() && fb.raw.status > Hardware::DMProtocol::kEnabled) {
                        char reason[64];
                        std::snprintf(reason, sizeof(reason), "Trigger 4310 fault %u",
                                      static_cast<unsigned>(fb.raw.status));
                        set_infantry_tunnel_fault(reason);
                        trigger_faulted = true;
                    } else if (!dm_trigger.offline() && fb.raw.status == Hardware::DMProtocol::kEnabled) {
                        trigger_ready = true;
                        trigger_deadline_set = false;
                    } else if (std::chrono::steady_clock::now() > trigger_enable_deadline) {
                        set_infantry_tunnel_fault("Trigger 4310 enable timeout");
                        trigger_faulted = true;
                    }
                }
            } else {
                const auto fb = dm_trigger.feedback();
                if (dm_trigger.offline()) {
                    set_infantry_tunnel_fault("Trigger 4310 offline");
                    trigger_faulted = true;
                } else if (fb.raw.status != Hardware::DMProtocol::kEnabled) {
                    char reason[64];
                    std::snprintf(reason, sizeof(reason), "Trigger 4310 fault %u",
                                  static_cast<unsigned>(fb.raw.status));
                    set_infantry_tunnel_fault(reason);
                    trigger_faulted = true;
                } else if (std::max<int>(fb.raw.tmos, fb.raw.trot) > temp_limit_c) {
                    set_infantry_tunnel_fault("Trigger 4310 overtemperature");
                    trigger_faulted = true;
                } else if (std::abs(fb.data.torque) > trigger_guard_torque) {
                    set_infantry_tunnel_fault("Trigger 4310 torque limit");
                    trigger_faulted = true;
                } else if (!shot_friction_ready) {
                    dm_trigger.set_velocity(0.0f);
                    trigger_jam.reset();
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
                        LOG_INFO("Trigger jam: %.2f rad/s, %.2f Nm, reverse %.1f rad/s"
                                 " (attempt %d/%d)\n",
                                 fb.data.velocity, fb.data.torque,
                                 tune.trigger_jam_back_speed_rad_s,
                                 trigger_jam.retries, trigger_jam_max_retries);
                    } else if (trigger_jam.just_cleared) {
                        LOG_INFO("Trigger recovered\n");
                    }
                    const fp32 speed_limit =
                        std::max({std::abs(forward), trigger_max_speed,
                                  std::max(0.0f, tune.trigger_jam_back_speed_rad_s)}) + 7.0f;
                    if (trigger_jam.fault) {
                        set_infantry_tunnel_fault("Trigger jammed");
                        trigger_faulted = true;
                    } else if (std::abs(fb.data.velocity) > speed_limit) {
                        set_infantry_tunnel_fault("Trigger 4310 overspeed");
                        trigger_faulted = true;
                    } else {
                        dm_trigger.set_velocity(target);
                        pub_target = target;
                    }
                }
            }
        }
        if (!enable_trigger || trigger_faulted) {
            dm_trigger.disable();
            trigger_ready = false;
            trigger_deadline_set = false;
            shot_friction_ready = false;
            trigger_jam.reset();
            pub_target = 0.0f;
        }
        {
            const auto tfb = dm_trigger.feedback();
            std::lock_guard lock(robot_set->infantry_tunnel_mtx);
            robot_set->infantry_tunnel_fric_meas[0] = speed[0];
            robot_set->infantry_tunnel_fric_meas[1] = speed[1];
            robot_set->infantry_tunnel_fric_temp[0] = temp[0];
            robot_set->infantry_tunnel_fric_temp[1] = temp[1];
            robot_set->infantry_tunnel_fric_cur[0] = left_friction.give_current.load();
            robot_set->infantry_tunnel_fric_cur[1] = right_friction.give_current.load();
            robot_set->infantry_tunnel_trigger_target = pub_target;
            robot_set->infantry_tunnel_trigger_vel = tfb.data.velocity;
            robot_set->infantry_tunnel_trigger_torque = tfb.data.torque;
            robot_set->infantry_tunnel_trigger_status = tfb.raw.status;
            robot_set->infantry_tunnel_trigger_temp_mos = tfb.raw.tmos;
            robot_set->infantry_tunnel_trigger_temp_rot = tfb.raw.trot;
            robot_set->infantry_tunnel_trigger_jam_state = static_cast<int>(trigger_jam.state);
            robot_set->infantry_tunnel_trigger_jam_retries = trigger_jam.retries;
            robot_set->infantry_tunnel_friction_ready = at_speed && !trigger_faulted;
        }
    }

    [[noreturn]] void Shoot::infantry_tunnel_task() {
        const fp32 dt = Config::InfantryTunnel::control_period_s;
        while (true) {
            const auto tic = std::chrono::steady_clock::now();
            infantry_tunnel_step();
            const auto period = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                std::chrono::duration<double>(dt));
            const auto elapsed = std::chrono::steady_clock::now() - tic;
            if (elapsed < period) {
                std::this_thread::sleep_for(period - elapsed);
            }
        }
    }
#endif

#ifndef CONFIG_INFANTRY_TUNNEL
    bool Shoot::isJam() {
        return trigger.motor_measure_.given_current > 4000 && trigger.motor_measure_.speed_rpm < 1;
    }

    bool Shoot::isFrictionOK() {
        return std::abs(left_friction.data_.output_linear_velocity) > 1.7 &&
               std::abs(right_friction.data_.output_linear_velocity) > 1.7;
    }
#endif

}  // namespace Shoot
