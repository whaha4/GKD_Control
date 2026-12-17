#include "chassis/chassis.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <mutex>
#include <string>
#include <thread>
#include "logger.hpp"
#include "referee_runtime.hpp"
#include "socket_interface.hpp"
#include "robot_type_config.hpp"
#include "types.hpp"
#include "user_lib.hpp"
#include "utils.hpp"

namespace Chassis
{
    Chassis::Chassis(const ChassisConfig &config)
        : config(config),
          motors(config.wheels_config.begin(), config.wheels_config.end()),
          power_manager(motors, resolvePowerDivision()) {
    }

    Power::Division Chassis::resolvePowerDivision() {
#if defined(CONFIG_SENTRY)
        return Power::Division::SENTRY;
#elif defined(CONFIG_HERO)
        return Power::Division::HERO;
#else
        return Power::Division::INFANTRY;
#endif
    }

    void Chassis::setAllMotorsZero() {
        for (auto &motor : motors) {
            motor.set_zero();
        }
    }

    void Chassis::cleanWheelControllers(bool resetWheelSpeed) {
        for (int i = 0; i < 4; ++i) {
            wheels_pid[i].clean();
            if (resetWheelSpeed) {
                wheel_speed[i] = 0.f;
            }
        }
    }

    void Chassis::init(const std::shared_ptr<Robot::Robot_set> &robot) {
        robot_set = robot;
#ifdef CONFIG_BUBIN
        for (auto &motor : motors) {
            motor.set_offline_time(Config::Bubin::chassis_feedback_timeout_ms);
            motor.enable();
            motor.set_zero();
        }
        for (int i = 0; i < 4; ++i) {
            wheels_pid[i] = Pid::PidPosition(
                config.wheel_speed_pid_config, motors[i].data_.output_linear_velocity);
        }
        return;
#else
        power_manager.init(robot);
        power_manager.setMode(1);

        chassis_angle_pid = Pid::PidRad(
                                config.chassis_follow_gimbal_pid_config,
                                MUXDEF(
                                    CONFIG_SENTRY,
                                    robot_set->gimbal_sentry_yaw_reletive,
                                    robot_set->gimbalT_1_yaw_reletive)) >>
                            Pid::Invert(config.follow_dir);

        for (auto &motor : motors) {
            motor.setCtrl(Pid::PidPosition(
                config.wheel_speed_pid_config, motor.data_.output_linear_velocity));
            motor.enable();
        }

        for (int i = 0; i < 4; i++) {
            wheels_pid[i] = Pid::PidPosition(
                config.wheel_speed_pid_config, motors[i].data_.output_linear_velocity);
        }
#endif
    }

    [[noreturn]] void Chassis::task() {
#ifdef CONFIG_BUBIN
        bubin_task();
#else
        std::jthread power_daemon(&Power::Manager::powerDaemon, &power_manager);
        while (true) { 
            const bool referee_connected = RefereeRuntime::is_connected(*robot_set);
            const bool chassis_output_enabled =
                RefereeRuntime::chassis_output_enabled(*robot_set, referee_connected);
            if (!chassis_output_enabled) {
                setAllMotorsZero();
                cleanWheelControllers(true);
                chassis_angle_pid.clean();

                vx_set = 0.f;
                vy_set = 0.f;
                wz_set = 0.f;
                last_wz_direction = 0.f;
                robot_set->spin_state = false;

                robot_set->mode = Types::ROBOT_MODE::ROBOT_INIT;
                UserLib::sleep_ms(config.ControlTime);
                continue;
            }
            decomposition_speed();
            // LOG_INFO("chassis.wheel_speed: %f, %f, %f, %f\n", wheel_speed[0], wheel_speed[1], wheel_speed[2], wheel_speed[3]);
            if (robot_set->mode == Types::ROBOT_MODE::ROBOT_NO_FORCE) {
                setAllMotorsZero();
                cleanWheelControllers(false);
                chassis_angle_pid.clean();
                robot_set->spin_state = false;
            } else {
                fp32 max_speed = 0.f;
                for (int i = 0; i < 4; i++) {
                    max_speed = std::max(max_speed, fabsf(wheel_speed[i]));
                }
                //TODO 增加加速度限制
                if (max_speed > max_wheel_speed) {
                    fp32 speed_rate = max_wheel_speed / max_speed;
                    for (int i = 0; i < 4; i++) {
                        wheel_speed[i] *= speed_rate;
                    }
                }

                for (int i = 0; i < 4; i++) {
                    wheels_pid[i].set(wheel_speed[i]);
                }

                robot_set->spin_state = robot_set->wz_set < 0.1 ? false : true;
                // LOG_INFO("spin?: %d\n", robot_set->spin_state);

                // Power Limit
                for (int i = 0; i < 4; ++i) {
                    objs[i].curAv = motors[i].motor_measure_.speed_rpm * M_PIf / 30;
                    objs[i].pidOutput = wheels_pid[i].out;
                    objs[i].setAv = wheel_speed[i];
                    objs[i].pidMaxOutput = 14000;
                }
                static Power::PowerObj *pObjs[4] = { &objs[0], &objs[1], &objs[2], &objs[3] };
                std::array<float, 4> cmd_power = power_manager.getControlledOutput(pObjs);

                //logger
                // for (int i = 0; i < 4; ++i) {
                //    logger.push_value("chassis." + std::to_string(i), cmd_power[i]);
                //    logger.push_console_message("<h1>111</h1>");
                // }

                for (int i = 0; i < 4; ++i) {
                    // motors[i].give_current = wheels_pid[i].out;
                    motors[i].give_current = cmd_power[i];
                }
            }
            // LOG_INFO("chassis mode: %d, vx_set: %f, vy_set: %f, wz_set: %f\n", robot_set->mode, vx_set, vy_set, wz_set);
            UserLib::sleep_ms(config.ControlTime);
        }
#endif
    }

#ifdef CONFIG_BUBIN
    void Chassis::bubin_task() {
        using namespace Config::Bubin;
        const fp32 dt = static_cast<fp32>(config.ControlTime) * 0.001f;
        auto axis = [](int value) -> fp32 {
            const fp32 mag = std::clamp((std::abs(value) - rc_deadband) / (660.0f - rc_deadband), 0.0f, 1.0f);
            return std::copysign(mag, static_cast<fp32>(value));
        };
        while (true) {
            const auto tic = std::chrono::steady_clock::now();
            Robot::Robot_set::Bubin_rc_snapshot rc{};
            bool drive = false;
            bool fault = false;
            fp32 rel_rad = 0.0f;
            {
                std::lock_guard lock(robot_set->bubin_mtx);
                rc = robot_set->bubin_rc;
                drive = robot_set->bubin_drive;
                fault = robot_set->bubin_fault;
                rel_rad = robot_set->gimbalT_1_yaw_reletive;
            }
            bool wheels_ok = true;
            for (auto &motor : motors) {
                if (motor.offline()) {
                    wheels_ok = false;
                    break;
                }
            }
            {
                std::lock_guard lock(robot_set->bubin_mtx);
                robot_set->bubin_chassis_ok = wheels_ok;
            }
            const bool active = drive && wheels_ok && !fault &&
                                robot_set->mode != Types::ROBOT_MODE::ROBOT_NO_FORCE;
            if (!active) {
                for (int i = 0; i < 4; ++i) {
                    motors[i].give_current = 0;
                    bubin_target[i] = 0.0f;
                    wheels_pid[i].clean();
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(config.ControlTime));
                continue;
            }

            // 平移（按当前 yaw 相对角旋转到云台坐标系）+ ch0 直接转向 + 极小 follow 残差
            const fp32 x0 = config.max_wheel_mps * axis(rc.ch3);
            const fp32 y0 = config.max_wheel_mps * config.lateral_sign * axis(rc.ch2);
            const fp32 rel = UserLib::rad_format(rel_rad);
            const fp32 c = std::cos(rel);
            const fp32 s = std::sin(rel);
            const fp32 x = c * x0 - s * y0;
            const fp32 y = s * x0 + c * y0;

            fp32 w_turn = 0.0f;
            if (rc.ch0 != 0) {
                const fp32 omega = static_cast<fp32>(M_PIf / 180.0f) * yaw_ch0_sign *
                                   axis(rc.ch0) * config.turn_rate_deg_s;
                w_turn = std::clamp(omega / config.yaw_rate_per_mps,
                                    -turn_mps, turn_mps);
            }
            fp32 w_follow = 0.0f;
            if (std::abs(rel) * (180.0f / static_cast<fp32>(M_PIf)) >= config.follow_deadband_deg) {
                const fp32 wz = std::clamp(config.follow_kp * rel,
                                           -config.follow_max_wz, config.follow_max_wz);
                w_follow = wz * config.follow_wz_to_mps;
            }
            const fp32 w = std::clamp(w_turn + w_follow, -turn_mps, turn_mps);

            fp32 request[4] = {
                -x + y + w,
                x + y + w,
                x - y + w,
                -x - y + w,
            };
            fp32 peak = config.max_wheel_mps;
            for (fp32 v : request) {
                peak = std::max(peak, std::abs(v));
            }
            if (peak > config.max_wheel_mps) {
                const fp32 scale = config.max_wheel_mps / peak;
                for (fp32 &v : request) {
                    v *= scale;
                }
            }

            fp32 max_delta = 0.0f;
            if (config.accel_mps2 > 0.0f) {
                const fp32 step = config.accel_mps2 * dt;
                max_delta = step;
                for (int i = 0; i < 4; ++i) {
                    max_delta = std::max(max_delta, std::abs(request[i] - bubin_target[i]));
                }
                for (int i = 0; i < 4; ++i) {
                    bubin_target[i] += (request[i] - bubin_target[i]) * (step / max_delta);
                }
            } else {
                for (int i = 0; i < 4; ++i) {
                    bubin_target[i] = request[i];
                }
            }

            const fp32 current_limit = config.wheel_speed_pid_config.max_out;
            for (int i = 0; i < 4; ++i) {
                if (std::abs(bubin_target[i]) < 0.01f) {
                    wheels_pid[i].clean();
                    motors[i].give_current = 0;
                } else {
                    wheels_pid[i].set(bubin_target[i]);
                    const fp32 out = std::clamp(wheels_pid[i].out, -current_limit, current_limit);
                    motors[i].give_current = static_cast<int16_t>(out);
                }
            }
            {
                std::lock_guard lock(robot_set->bubin_mtx);
                for (int i = 0; i < 4; ++i) {
                    robot_set->bubin_chassis_tgt[i] = bubin_target[i];
                    robot_set->bubin_chassis_meas[i] = motors[i].data_.output_linear_velocity;
                    robot_set->bubin_chassis_cur[i] = motors[i].give_current;
                }
            }
            const auto elapsed = std::chrono::steady_clock::now() - tic;
            const auto period = std::chrono::milliseconds(config.ControlTime);
            if (elapsed < period) {
                std::this_thread::sleep_for(period - elapsed);
            }
        }
    }
#endif

    void Chassis::decomposition_speed() {
        if (robot_set->mode != Types::ROBOT_MODE::ROBOT_NO_FORCE) {
            fp32 sin_yaw, cos_yaw;
            MUXDEF(
                CONFIG_SENTRY,
                sincosf(robot_set->gimbal_sentry_yaw_reletive, &sin_yaw, &cos_yaw),
                sincosf(robot_set->gimbalT_1_yaw_reletive, &sin_yaw, &cos_yaw));
            vx_set = cos_yaw * robot_set->vx_set + sin_yaw * robot_set->vy_set;
            vy_set = -sin_yaw * robot_set->vx_set + cos_yaw * robot_set->vy_set;

            if (robot_set->wz_set == 0.f) {
                if (last_wz_direction != 0.f) {
                    const fp32 current_angle = MUXDEF(
                        CONFIG_SENTRY,
                        robot_set->gimbal_sentry_yaw_reletive,
                        robot_set->gimbalT_1_yaw_reletive);
                    if (fabs(current_angle) > 0.1f && fabs(current_angle) < 0.6f) {
                        wz_set = last_wz_direction - 0.5;
                    } else if (fabs(current_angle) > 0.6f) {
                        wz_set = last_wz_direction;
                    } else {
                        chassis_angle_pid.set(0.f);
                        wz_set = chassis_angle_pid.out;
                        last_wz_direction = 0.f;
                    }
                } else {
                    chassis_angle_pid.set(0.f);
                    wz_set = chassis_angle_pid.out;
                }
            } else {
                wz_set = robot_set->wz_set;
                last_wz_direction = wz_set > 0 ? 1.0f : -1.0f;
            }
        }

        if (robot_set->mode == Types::ROBOT_INIT) {
            wz_set = 0;
        }
           

        wheel_speed[1] = -vx_set - vy_set + wz_set;
        wheel_speed[3] = -vx_set + vy_set + wz_set;
        wheel_speed[0] = vx_set - vy_set + wz_set;
        wheel_speed[2] = vx_set + vy_set + wz_set;
        
    }
}  // namespace Chassis
