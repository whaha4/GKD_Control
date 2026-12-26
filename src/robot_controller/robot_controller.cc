#include "robot_controller.hpp"

#include "io.hpp"
#include "logger.hpp"
#include "macro_helpers.hpp"
#include "referee.hpp"
#include "robot_type_config.hpp"
#include <cstdlib>

#ifdef CONFIG_INFANTRY_TUNNEL
#include <csignal>
namespace InfantryTunnelCfg = Config::InfantryTunnel;
#endif

namespace Robot
{
    Robot_ctrl::Robot_ctrl()
        : rc_controller(Config::rc_controller_serial),
          gimbal(Config::gimbal_config),
          chassis(Config::chassis_config) IFDEF(
            CONFIG_SENTRY, 
            ,
            gimbal_sentry(Config::gimbal_config)) {
        robot_set = std::make_shared<Robot_set>();
#ifdef CONFIG_INFANTRY_TUNNEL
#ifndef __DEBUG__
        if (std::getenv("GKD_WHEEL_TEST") || std::getenv("GKD_YAW_TEST")) {
            LOG_ERR("Bench mode requires a debug build. Refusing startup.\n");
            std::exit(EXIT_FAILURE);
        }
#else
        const char *bench = std::getenv("GKD_WHEEL_TEST");
        robot_set->wheel_bench.enabled = bench && std::string(bench) == "1";
        const char *yaw_test = std::getenv("GKD_YAW_TEST");
        if (yaw_test && std::string(yaw_test) == "cascade") {
            robot_set->cascade_test = true;
            robot_set->wheel_bench.enabled = false;
            LOG_INFO("GKD_YAW_TEST=cascade: S2 up holds, shooting inhibited\n");
        } else if (yaw_test && *yaw_test) {
            robot_set->yaw_sweep.local = std::string(yaw_test) == "local";
            if (!robot_set->yaw_sweep.local && std::string(yaw_test) != "1" &&
                std::string(yaw_test) != "follow" && std::string(yaw_test) != "fine") {
                LOG_ERR("Invalid GKD_YAW_TEST, expected 1, follow, fine, local or cascade. Refusing startup.\n");
                std::exit(EXIT_FAILURE);
            }
            robot_set->yaw_sweep.enabled = true;
            robot_set->yaw_sweep.fine = robot_set->yaw_sweep.local || std::string(yaw_test) == "fine";
            robot_set->yaw_sweep.follow = robot_set->yaw_sweep.fine || std::string(yaw_test) == "follow";
            robot_set->wheel_bench.enabled = false;
            LOG_INFO("GKD_YAW_TEST: follow=%d, translation and shooting inhibited, manual arming required\n",
                     static_cast<int>(robot_set->yaw_sweep.follow));
        }
        if (robot_set->wheel_bench.enabled)
            LOG_INFO("GKD_WHEEL_TEST: chassis RC mixing disabled, waiting for timed wheel tests\n");
#endif
        auto &t = robot_set->infantry_tunnel_tune;
        const bool bench_mode = robot_set->wheel_bench.enabled || robot_set->yaw_sweep.enabled;
        if (bench_mode) {
            t.chassis_accel_mps2 = InfantryTunnelCfg::bench_accel_mps2;
            t.chassis_max_wheel_mps = InfantryTunnelCfg::bench_wheel_mps;
        }
        const auto &sweep_base = robot_set->yaw_sweep.search.base;
        if (robot_set->yaw_sweep.enabled) {
            t.follow_kp = sweep_base.follow;
            t.follow_kd = sweep_base.kd;
            t.follow_rate_ff = sweep_base.lead;
        }
        t.yaw_rate_ff = InfantryTunnelCfg::yaw_rate_ff;
        t.head_pos_kp = InfantryTunnelCfg::head_pos_kp;
        t.head_pos_ki = InfantryTunnelCfg::head_pos_ki;
        t.head_motor_kd = InfantryTunnelCfg::head_motor_kd;
        t.head_jog_speed_deg_s = InfantryTunnelCfg::head_jog_speed_deg_s;
        t.neck_pos_kp = InfantryTunnelCfg::neck_pos_kp;
        t.neck_ki = InfantryTunnelCfg::neck_ki;
        t.neck_max_torque_nm = InfantryTunnelCfg::neck_max_torque_nm;
        t.neck_speed_deg_s = InfantryTunnelCfg::neck_speed_deg_s;
        t.neck_accel_deg_s2 = InfantryTunnelCfg::neck_accel_deg_s2;
        t.neck_head_ff = InfantryTunnelCfg::neck_head_ff;
        t.neck_gravity_scale = InfantryTunnelCfg::neck_gravity_scale;
        t.head_gravity_scale = InfantryTunnelCfg::head_gravity_scale;
        t.neck_default_gravity_nm = InfantryTunnelCfg::neck_default_gravity_nm;
        t.yaw_pos_kp = InfantryTunnelCfg::yaw_pos_kp;
        t.yaw_angle_kp = InfantryTunnelCfg::yaw_angle_kp;
        t.yaw_angle_ki = InfantryTunnelCfg::yaw_angle_ki;
        t.yaw_angle_kd = InfantryTunnelCfg::yaw_angle_kd;
        t.yaw_rate_kp = InfantryTunnelCfg::yaw_rate_kp;
        t.yaw_rate_ki = InfantryTunnelCfg::yaw_rate_ki;
        t.yaw_rate_kd = InfantryTunnelCfg::yaw_rate_kd;
        t.yaw_mode_a_angle_kp = InfantryTunnelCfg::yaw_mode_a_angle_kp;
        t.yaw_mode_a_angle_ki = InfantryTunnelCfg::yaw_mode_a_angle_ki;
        t.yaw_mode_a_angle_kd = InfantryTunnelCfg::yaw_mode_a_angle_kd;
        t.yaw_mode_a_rate_kp = InfantryTunnelCfg::yaw_mode_a_rate_kp;
        t.yaw_mode_a_rate_ki = InfantryTunnelCfg::yaw_mode_a_rate_ki;
        t.yaw_mode_a_rate_kd = InfantryTunnelCfg::yaw_mode_a_rate_kd;
        t.yaw_mode_a_limit_nm = InfantryTunnelCfg::yaw_mode_a_limit_nm;
        t.yaw_rate_limit = InfantryTunnelCfg::yaw_rate_limit;
        t.yaw_tau_limit = InfantryTunnelCfg::yaw_tau_limit;
        t.yaw_ki = InfantryTunnelCfg::yaw_ki;
        t.yaw_max_torque_nm = bench_mode
            ? InfantryTunnelCfg::yaw_bench_torque_nm : InfantryTunnelCfg::yaw_max_torque_nm;
        t.yaw_speed_deg_s = InfantryTunnelCfg::yaw_speed_deg_s;
        t.yaw_accel_deg_s2 = bench_mode
            ? InfantryTunnelCfg::yaw_bench_accel_deg_s2 : InfantryTunnelCfg::yaw_accel_deg_s2;
        t.yaw_rel_kp = InfantryTunnelCfg::yaw_rel_kp;
        t.yaw_rel_damp = InfantryTunnelCfg::yaw_rel_damp;
        t.yaw_rel_limit_nm = InfantryTunnelCfg::yaw_rel_limit_nm;
        t.yaw_damp_nm_s_per_rad = InfantryTunnelCfg::yaw_damp_nm_s_per_rad;
        t.yaw_ch0_sign = InfantryTunnelCfg::yaw_ch0_sign;
        t.friction_speed_rad_s = InfantryTunnelCfg::friction_speed_rad_s;
        t.friction_ready_ratio = InfantryTunnelCfg::friction_ready_ratio;
        t.trigger_speed_rad_s = InfantryTunnelCfg::trigger_speed_rad_s;
        t.trigger_jam_speed_rad_s = InfantryTunnelCfg::trigger_jam_speed_rad_s;
        t.trigger_jam_torque_nm = InfantryTunnelCfg::trigger_jam_torque_nm;
        t.trigger_jam_detect_s = InfantryTunnelCfg::trigger_jam_detect_s;
        t.trigger_jam_back_speed_rad_s = InfantryTunnelCfg::trigger_jam_back_speed_rad_s;
        t.trigger_jam_back_time_s = InfantryTunnelCfg::trigger_jam_back_time_s;
#ifdef __DEBUG__
        if (robot_set->yaw_sweep.fine) {
            if (t.yaw_pos_kp != sweep_base.kp || t.yaw_ki != 0 || t.yaw_damp_nm_s_per_rad != sweep_base.damp ||
                t.yaw_rate_ff != sweep_base.ff ||
                t.yaw_accel_deg_s2 != sweep_base.accel || t.yaw_speed_deg_s < 20) {
                LOG_ERR("ID7 fine: unexpected baseline, refusing startup.\n");
                std::exit(EXIT_FAILURE);
            }
            LOG_INFO("ID7 fine: supervised, 43 deg follow travel. Manual confirmation required.\n");
        }
#endif
#endif
    }

    Robot_ctrl::~Robot_ctrl() = default;

    void Robot_ctrl::start_init() {
        // NOTE: register motors here

        rc_controller.init(robot_set);
#ifndef CONFIG_INFANTRY_TUNNEL
        referee.init(robot_set);
#if !defined(CONFIG_SENTRY)
        super_cap.init(Config::super_cap_can_interface, robot_set);
        super_cap.set(true, 30);
#endif
#endif
        chassis.init(robot_set);
        gimbal.init(robot_set);
        IFDEF(CONFIG_SENTRY, gimbal_sentry.init(robot_set));

#ifndef CONFIG_INFANTRY_TUNNEL
        for (const auto &name : Config::SocketInitList) {
            IO::io<SOCKET>.start(*IO::io<SOCKET>[name]);
        }
#endif

        // start DJIMotorManager thread
        Hardware::DJIMotorManager::start();
#ifdef CONFIG_INFANTRY_TUNNEL
        // gimbal.init()/shoot.init() 已注册 DM4310/DM4340，再启动 DM 发送线程
        Hardware::DMMotorManager::start();
#endif

        threads.emplace_back(&Config::GimbalType::init_task, &gimbal);
        IFDEF(CONFIG_SENTRY, threads.emplace_back(&Gimbal::GimbalT::init_task, &gimbal_sentry));
    }

    void Robot_ctrl::init_join() {
        threads.clear();
#ifndef CONFIG_INFANTRY_TUNNEL
        LOG_INFO("init finished!\n");
#endif
    }

    void Robot_ctrl::start() {
#ifdef CONFIG_INFANTRY_TUNNEL
        const auto request_stop = [](int) { InfantryTunnelSafety::stop_requested.store(true); };
        std::signal(SIGINT, request_stop);
        std::signal(SIGTERM, request_stop);
        std::signal(SIGHUP, request_stop);
#endif
        threads.emplace_back(&Config::GimbalType::task, &gimbal);
        threads.emplace_back(&Chassis::Chassis::task, &chassis);
#if defined(CONFIG_INFANTRY_TUNNEL) && defined(__DEBUG__)
        if (!robot_set->infantry_tunnel_normal_controls() && !robot_set->yaw_sweep.local)
            threads.emplace_back(&IO::ScopeServer::task, &scope_server, robot_set);
#endif
#ifndef CONFIG_INFANTRY_TUNNEL
        threads.emplace_back(&Device::Dji_referee::task, &referee);
        threads.emplace_back(&Device::Dji_referee::task_ui, &referee);
#endif
        IFDEF(CONFIG_SENTRY, threads.emplace_back(&Gimbal::GimbalT::task, &gimbal_sentry));
        IFDEF(__DEBUG__, threads.emplace_back(&Logger::task, &logger));
    }

    void Robot_ctrl::join() {
#ifdef CONFIG_INFANTRY_TUNNEL
        using namespace std::chrono_literals;
        while (!InfantryTunnelSafety::stop_requested.load()) std::this_thread::sleep_for(10ms);
        const auto deadline = std::chrono::steady_clock::now() +
                              std::chrono::seconds(InfantryTunnelSafety::park_timeout_s) + 500ms;
        while (!InfantryTunnelSafety::stopped.load()) {
            if (std::chrono::steady_clock::now() >= deadline) std::_Exit(EXIT_FAILURE);
            std::this_thread::sleep_for(5ms);
        }
        std::this_thread::sleep_for(150ms);
        std::_Exit(EXIT_SUCCESS);
#else
        for (auto &thread : threads) {
            thread.join();
        }
#endif
    }

    void Robot_ctrl::load_hardware() {
        for (auto& name : Config::CanInitList) {
            IO::io<CAN>.insert(name);
        }
        for (const auto &port : Config::SerialInitList) {
            std::apply([](const auto &...args) { IO::io<SERIAL>.insert(args...); }, port);
        }
        for (const auto &name : Config::SocketInitList) {
            IO::io<SOCKET>.create(name);
        }
    }
};  // namespace Robot
