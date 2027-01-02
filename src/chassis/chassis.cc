#include "chassis/chassis.hpp"
#include "chassis/infantry_tunnel_follow.hpp"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <mutex>
#include <optional>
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

#ifndef CONFIG_INFANTRY_TUNNEL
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

#endif

    void Chassis::init(const std::shared_ptr<Robot::Robot_set> &robot) {
        robot_set = robot;
#ifdef CONFIG_INFANTRY_TUNNEL
        for (auto &motor : motors) {
            motor.set_offline_time(Config::InfantryTunnel::chassis_feedback_timeout_ms);
            motor.enable();
            motor.set_zero();
        }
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
#ifdef CONFIG_INFANTRY_TUNNEL
        infantry_tunnel_task();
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

#ifdef CONFIG_INFANTRY_TUNNEL
    fp32 infantry_tunnel_follow(Pid::PidRad &pid, const Robot::Robot_set::InfantryTunnel_tune &tune,
                                bool world, int8_t direction) {
        if (!world) {
            pid.err = pid.Iout = 0.f;
            return 0.f;
        }
        pid.kp = tune.follow_kp;
        pid.ki = tune.follow_ki;
        pid.kd = tune.follow_kd;
        pid.max_out = tune.follow_max_out;
        pid.max_iout = tune.follow_max_iout;
        pid.set(0.f);
        return direction * pid.out;
    }

    std::array<fp32, 4> infantry_tunnel_mix(fp32 heading, fp32 forward, fp32 lateral, fp32 turn) {
        const fp32 cosine = std::cos(heading), sine = std::sin(heading);
        const fp32 longitudinal = cosine * forward + sine * lateral;
        const fp32 transverse = -sine * forward + cosine * lateral;
        return {-longitudinal - transverse + turn, longitudinal - transverse + turn,
                 longitudinal + transverse + turn, -longitudinal + transverse + turn};
    }

    void infantry_tunnel_wheel_control(Pid::PidPosition &loop, fp32 target, bool enabled, fp32 friction) {
        // Smooth the friction sign through zero for small follow corrections (target in m/s).
        if (enabled) loop.set_with_feedforward(target, friction * std::tanh(target / 0.10f));
        else loop.clean();
    }

    void infantry_tunnel_wheel_targets(std::array<fp32, 4> request, fp32 limit, fp32 accel, fp32 dt,
                             std::array<fp32, 4> &target) {
        fp32 peak = limit;
        for (fp32 v : request) {
            peak = std::max(peak, std::abs(v));
        }
        if (peak > limit) {
            const fp32 scale = limit / peak;
            for (fp32 &v : request) {
                v *= scale;
            }
        }

        if (accel > 0.0f) {
            const fp32 step = accel * dt;
            fp32 max_delta = step;
            for (int i = 0; i < 4; ++i) {
                max_delta = std::max(max_delta, std::abs(request[i] - target[i]));
            }
            for (int i = 0; i < 4; ++i) {
                target[i] += (request[i] - target[i]) * (step / max_delta);
            }
        } else {
            target = request;
        }
    }

    void Chassis::infantry_tunnel_task() {
        using namespace Config::InfantryTunnel;
        const fp32 dt = static_cast<fp32>(config.ControlTime) * 0.001f;
#ifndef GKD_MATCH
        int last_test = -1;
        InfantryTunnelFollow sweep_follow;
#endif
        std::optional<fp32> chassis_goal_deg;
        fp32 rel_rad = 0.f;
        Pid::PidRad follow(config.chassis_follow_gimbal_pid_config, rel_rad);
        auto previous = std::chrono::steady_clock::now();
        // Use the locked feedback snapshot for the same PidPosition loop as the old chassis.
        fp32 measured[4] = {};
        const auto &pid = config.wheel_speed_pid_config;
        Pid::PidPosition wheel[4] = {
            Pid::PidPosition{pid, measured[0]}, Pid::PidPosition{pid, measured[1]},
            Pid::PidPosition{pid, measured[2]}, Pid::PidPosition{pid, measured[3]}
        };
        while (true) {
            const auto tic = std::chrono::steady_clock::now();
            Robot::Robot_set::InfantryTunnel_rc_snapshot rc{};
#ifdef GKD_MATCH
            const auto &tune = robot_set->infantry_tunnel_tune;
#else
            Robot::Robot_set::InfantryTunnel_tune tune{};
            Hardware::DJIMotor::Message feedback[4];
            WheelBench bench;
            fp32 rotor_rad_s = 0, target_deg_s = 0;
            const bool yaw_test = robot_set->yaw_sweep.enabled;
#endif
            bool wheels_ok = true;
            for (int i = 0; i < 4; ++i) {
                std::lock_guard lock(motors[i].feedback_mutex);
                wheels_ok &= !motors[i].offline();
#ifndef GKD_MATCH
                feedback[i] = motors[i].motor_measure_;
#endif
                measured[i] = motors[i].data_.output_linear_velocity;
            }
            bool active;
            bool yaw_world_follow = false;
            bool normal_controls = false;
            bool follow_gimbal = false;
            fp32 world_deg = 0.f;
            bool spin = false;
            const float follow_dt = std::chrono::duration<float>(tic - previous).count();
            previous = tic;
            {
                std::lock_guard lock(robot_set->infantry_tunnel_mtx);
                rc = robot_set->infantry_tunnel_rc;
#ifdef GKD_MATCH
                // Pitch uses measured wheel speeds to detect standstill.
                std::copy_n(measured, 4, robot_set->infantry_tunnel_chassis_meas);
#else
                tune = robot_set->infantry_tunnel_tune;
#endif
                rel_rad = robot_set->gimbalT_1_yaw_reletive;
                yaw_world_follow = robot_set->infantry_tunnel_yaw_world_control;
                normal_controls = robot_set->infantry_tunnel_normal_controls();
                follow_gimbal = normal_controls ? robot_set->infantry_tunnel_mode == 'B' : yaw_world_follow;
                world_deg = robot_set->infantry_tunnel_yaw_world_deg;
                spin = robot_set->spin_state;
                vx_set = robot_set->vx_set;
                vy_set = robot_set->vy_set;
                wz_set = robot_set->wz_set;
                robot_set->infantry_tunnel_chassis_ok = wheels_ok;
                const auto now = std::chrono::steady_clock::now();
                const auto ms = static_cast<uint64_t>(std::chrono::duration_cast<
                    std::chrono::milliseconds>(now.time_since_epoch()).count());
                const bool rc_ok = rc.fresh(ms, rc_timeout_ms);
                const bool drive_switch = normal_controls || rc.s2 != S2_UP;
                active = InfantryTunnelSafety::drive_allowed(*robot_set, rc_ok, drive_switch) &&
                         wheels_ok && robot_set->mode != Types::ROBOT_MODE::ROBOT_NO_FORCE;
#ifndef GKD_MATCH
                const bool neutral = rc_ok && rc.s1 != S1_UP && rc.s2 != S2_UP &&
                                     rc.centered(rc_deadband);
                robot_set->wheel_bench.update(now, active && neutral && robot_set->infantry_tunnel_armed &&
                    !robot_set->infantry_tunnel_homing && !robot_set->infantry_tunnel_shoot.friction,
                    std::min(bench_wheel_mps, tune.chassis_max_wheel_mps));
                bench = robot_set->wheel_bench;
                if (bench.enabled) active = bench.wheel >= 0;
                if (yaw_test) {
                    rotor_rad_s = robot_set->follow_rotor_rad_s;
                    target_deg_s = robot_set->yaw_target_rate_deg_s;
                    if (robot_set->yaw_sweep.fine) robot_set->yaw_sweep.override_gains(tune);
                    active = active && robot_set->yaw_sweep.allow_follow(now) && !bench.enabled &&
                             yaw_world_follow && neutral && rc.s1 == S1_MIDDLE && rc.s2 == S2_MIDDLE &&
                             robot_set->infantry_tunnel_armed && !robot_set->infantry_tunnel_homing;
                    for (float speed : measured) {
                        if (!std::isfinite(speed) || std::abs(speed) >= .25f) {
                            robot_set->yaw_sweep.stop(std::isfinite(speed) ?
                                "ID7 wheel speed reached 0.25 m/s" : "ID7 invalid wheel speed");
                            active = false;
                        }
                    }
                }
                for (int i = 0; i < 4; ++i) {
                    robot_set->wheel_feedback[i] = feedback[i].given_current;
                    robot_set->wheel_rpm[i] = feedback[i].speed_rpm;
                    robot_set->wheel_temp[i] = feedback[i].temperate;
                }
#endif
            }
            active = active && Config::InfantryTunnel::chassis_output_enabled;
#ifdef GKD_MATCH
            const bool following = active && !spin;
#else
            if (bench.wheel != last_test) {
                wheel_speed.fill(0.f);
                for (auto &loop : wheel) loop.clean();
                last_test = bench.wheel;
            }
            const bool following = active && !spin && !bench.enabled && !yaw_test &&
                                   (normal_controls || yaw_world_follow);
#endif
            const bool chassis_follow = following && !follow_gimbal;
            if (chassis_follow != chassis_goal_deg.has_value()) {
                follow.err = follow.Iout = 0.f;
            }
            if (chassis_follow) {
                using namespace Gimbal::InfantryTunnelYaw;
                const float heading = wrap(world_deg - rel_rad / rad);
                if (!chassis_goal_deg) chassis_goal_deg = heading;
                const float rate = tune.yaw_ch0_sign * infantry_tunnel_axis(rc.ch0) * tune.yaw_rate_limit;
                advance_heading(*chassis_goal_deg, heading, rate, follow_dt, tune.yaw_rate_limit, chassis_heading_kp);
                rel_rad = wrap(*chassis_goal_deg - heading) * rad;
            } else {
                chassis_goal_deg.reset();
            }
            fp32 w_follow = infantry_tunnel_follow(follow, tune, following, config.follow_dir);
            if (!active) {
                wheel_speed.fill(0.f);
#ifndef GKD_MATCH
                sweep_follow.reset();
#endif
            } else {
                std::array<fp32, 4> request{};
#ifndef GKD_MATCH
                if (bench.enabled) {
                    request[bench.wheel] = bench.speed;
                } else if (yaw_test) {
                    w_follow = sweep_follow.step(tune, UserLib::rad_format(rel_rad), rotor_rad_s,
                                                 target_deg_s, follow_dt, config.follow_dir, true);
                    request.fill(w_follow);
                } else
#endif
                {
                    // Spin already supplies wheel speed (m/s). Only manual yaw uses rad/s.
                    const fp32 turn = spin ? (yaw_world_follow ? wz_set : 0.f) :
                        following ? w_follow : wz_set / yaw_rate_per_mps;
                    request = infantry_tunnel_mix(follow_gimbal ? rel_rad : 0.f, vx_set, vy_set, turn);
                }
                infantry_tunnel_wheel_targets(request, tune.chassis_max_wheel_mps,
                                               tune.chassis_accel_mps2, dt, wheel_speed);
            }
            for (int i = 0; i < 4; ++i) {
                auto &loop = wheel[i];
                loop.kp = tune.chassis_kp;
                loop.ki = tune.chassis_ki;
                loop.max_out = tune.chassis_max_out;
                loop.max_iout = tune.chassis_max_iout;
#ifdef GKD_MATCH
                const bool enabled = active;
#else
                const bool enabled = active && (!bench.enabled || bench.wheel == i) &&
                                     (!yaw_test || std::abs(wheel_speed[i]) >= .01f);
#endif
                infantry_tunnel_wheel_control(loop, wheel_speed[i], enabled, tune.chassis_ff[i]);
                motors[i].give_current = static_cast<int16_t>(loop.out);
            }
#ifndef GKD_MATCH
            {
                std::lock_guard lock(robot_set->infantry_tunnel_mtx);
                for (int i = 0; i < 4; ++i) {
                    robot_set->infantry_tunnel_chassis_tgt[i] = wheel_speed[i];
                    robot_set->infantry_tunnel_chassis_meas[i] = measured[i];
                    robot_set->wheel_p[i] = wheel[i].Pout;
                    robot_set->wheel_i[i] = wheel[i].Iout;
                    robot_set->infantry_tunnel_chassis_cur[i] = motors[i].give_current;
                }
                robot_set->infantry_tunnel_follow_rel_deg = active ? UserLib::rad_format(rel_rad) * 180.f / M_PIf : 0.f;
                robot_set->infantry_tunnel_follow_w_mps = w_follow;
                robot_set->follow_ff_mps = sweep_follow.ff_mps;
            }
#endif
            const auto elapsed = std::chrono::steady_clock::now() - tic;
            const auto period = std::chrono::milliseconds(config.ControlTime);
            if (elapsed < period) {
                std::this_thread::sleep_for(period - elapsed);
            }
        }
    }
#else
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
#endif
}  // namespace Chassis
