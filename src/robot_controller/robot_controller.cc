#include "robot_controller.hpp"

#include "io.hpp"
#include "logger.hpp"
#include "macro_helpers.hpp"
#include "referee.hpp"
#include "robot_type_config.hpp"
#include <cstdlib>
#include <mutex>

#ifdef CONFIG_BUBIN
namespace BubinCfg = Config::Bubin;
#endif

namespace Robot
{
    std::atomic<bool> bubin_stop_requested{false};

    Robot_ctrl::Robot_ctrl()
        : rc_controller(Config::rc_controller_serial),
          gimbal(Config::gimbal_config),
          chassis(Config::chassis_config) IFDEF(
            CONFIG_SENTRY, 
            ,
            gimbal_sentry(Config::gimbal_config)) {
        robot_set = std::make_shared<Robot_set>();
#ifdef CONFIG_BUBIN
        const char *bench = std::getenv("GKD_WHEEL_TEST");
        robot_set->wheel_bench.enabled = bench && std::string(bench) == "1";
        const char *yaw_test = std::getenv("GKD_YAW_TEST");
        if (yaw_test && *yaw_test) {
            robot_set->yaw_sweep.local = std::string(yaw_test) == "local";
            if (!robot_set->yaw_sweep.local && std::string(yaw_test) != "1" &&
                std::string(yaw_test) != "follow" && std::string(yaw_test) != "fine") {
                LOG_ERR("Invalid GKD_YAW_TEST, expected 1, follow, fine or local. Refusing startup.\n");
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
        auto &t = robot_set->bubin_tune;
        t.chassis_kp = BubinCfg::chassis_kp;
        t.chassis_ki = BubinCfg::chassis_ki;
        t.chassis_max_out = BubinCfg::chassis_current_limit;
        t.chassis_max_iout = BubinCfg::chassis_integral_limit;
        t.chassis_accel_mps2 = BubinCfg::accel_mps2;
        t.chassis_max_wheel_mps = BubinCfg::follow_wheel_limit_mps;
        // Preserve the baseline used by the independent legacy sweep.
        const bool sweep = robot_set->yaw_sweep.enabled;
        t.follow_kp = sweep ? 1.6f : BubinCfg::follow_kp;
        t.follow_ki = sweep ? 0.f : BubinCfg::follow_ki;
        t.follow_kd = sweep ? 10.f : BubinCfg::follow_kd;
        t.follow_rate_ff = BubinCfg::follow_rate_ff;
        t.yaw_rate_ff = BubinCfg::yaw_rate_ff;
        t.follow_max_out = BubinCfg::follow_max_out;
        t.follow_max_iout = sweep ? .2f : BubinCfg::follow_max_iout;
        t.head_pos_kp = BubinCfg::head_pos_kp;
        t.head_ki = BubinCfg::head_ki;
        t.head_imu_kp = BubinCfg::head_imu_kp;
        t.head_imu_max_deg_s = BubinCfg::head_imu_max_deg_s;
        t.head_max_torque_nm = BubinCfg::head_max_torque_nm;
        t.head_jog_speed_deg_s = BubinCfg::head_jog_speed_deg_s;
        t.head_accel_deg_s2 = BubinCfg::head_accel_deg_s2;
        t.head_decel_deg_s2 = BubinCfg::head_decel_deg_s2;
        t.head_damp_nm_s_per_rad = BubinCfg::head_damp_nm_s_per_rad;
        t.neck_pos_kp = BubinCfg::neck_pos_kp;
        t.neck_ki = BubinCfg::neck_ki;
        t.neck_max_torque_nm = BubinCfg::neck_max_torque_nm;
        t.neck_speed_deg_s = BubinCfg::neck_speed_deg_s;
        t.neck_accel_deg_s2 = BubinCfg::neck_accel_deg_s2;
        t.neck_down_speed_deg_s = BubinCfg::neck_down_speed_deg_s;
        t.neck_down_accel_deg_s2 = BubinCfg::neck_down_accel_deg_s2;
        t.neck_bottom_zone_deg = BubinCfg::neck_bottom_zone_deg;
        t.neck_damp_nm_s_per_rad = BubinCfg::neck_damp_nm_s_per_rad;
        t.neck_head_ff = BubinCfg::neck_head_ff;
        t.neck_vel_ff = BubinCfg::neck_vel_ff;
        t.neck_gravity_scale = BubinCfg::neck_gravity_scale;
        t.neck_accel_ff = BubinCfg::neck_accel_ff;
        t.neck_friction_ff = BubinCfg::neck_friction_ff;
        t.head_vel_ff = BubinCfg::head_vel_ff;
        t.head_gravity_scale = BubinCfg::head_gravity_scale;
        t.head_accel_ff = BubinCfg::head_accel_ff;
        t.head_friction_ff = BubinCfg::head_friction_ff;
        t.head_trigger_ff = BubinCfg::head_trigger_ff;
        t.head_neck_accel_ff = BubinCfg::head_neck_accel_ff;
        t.neck_hold_kp_nm_per_deg = BubinCfg::neck_hold_kp_nm_per_deg;
        t.neck_hold_trim_max_nm = BubinCfg::neck_hold_trim_max_nm;
        t.neck_default_gravity_nm = BubinCfg::neck_default_gravity_nm;
        t.yaw_pos_kp = BubinCfg::yaw_pos_kp;
        t.yaw_angle_kp = BubinCfg::yaw_angle_kp;
        t.yaw_angle_ki = BubinCfg::yaw_angle_ki;
        t.yaw_angle_kd = BubinCfg::yaw_angle_kd;
        t.yaw_rate_kp = BubinCfg::yaw_rate_kp;
        t.yaw_rate_ki = BubinCfg::yaw_rate_ki;
        t.yaw_rate_kd = BubinCfg::yaw_rate_kd;
        t.yaw_rate_limit = BubinCfg::yaw_rate_limit;
        t.yaw_tau_limit = BubinCfg::yaw_tau_limit;
        t.yaw_ki = BubinCfg::yaw_ki;
        t.yaw_max_torque_nm = (sweep || robot_set->wheel_bench.enabled)
            ? BubinCfg::yaw_bench_torque_nm : BubinCfg::yaw_max_torque_nm;
        t.yaw_speed_deg_s = BubinCfg::yaw_speed_deg_s;
        t.yaw_accel_deg_s2 = BubinCfg::yaw_accel_deg_s2;
        t.yaw_rel_kp = BubinCfg::yaw_rel_kp;
        t.yaw_rel_damp = BubinCfg::yaw_rel_damp;
        t.yaw_rel_limit_nm = BubinCfg::yaw_rel_limit_nm;
        t.yaw_damp_nm_s_per_rad = BubinCfg::yaw_damp_nm_s_per_rad;
        t.yaw_ch0_sign = BubinCfg::yaw_ch0_sign;
        t.friction_speed_rad_s = BubinCfg::friction_speed_rad_s;
        t.friction_ready_ratio = BubinCfg::friction_ready_ratio;
        t.trigger_speed_rad_s = BubinCfg::trigger_speed_rad_s;
        t.trigger_jam_speed_rad_s = BubinCfg::trigger_jam_speed_rad_s;
        t.trigger_jam_torque_nm = BubinCfg::trigger_jam_torque_nm;
        t.trigger_jam_detect_s = BubinCfg::trigger_jam_detect_s;
        t.trigger_jam_back_speed_rad_s = BubinCfg::trigger_jam_back_speed_rad_s;
        t.trigger_jam_back_time_s = BubinCfg::trigger_jam_back_time_s;
        if (robot_set->yaw_sweep.fine) {
            // The fixed local search window is qualified only for this baseline.
            if (t.yaw_pos_kp != 20 || t.yaw_ki != 0 || t.yaw_damp_nm_s_per_rad != .7f ||
                t.yaw_rate_ff != .6f || t.follow_kp != 1.6f || t.follow_ki != 0 ||
                t.follow_kd != 10 || t.follow_rate_ff != 1.0f || t.yaw_accel_deg_s2 != 350 ||
                t.yaw_speed_deg_s < 20) {
                LOG_ERR("ID7 fine: unexpected baseline, refusing startup.\n");
                std::exit(EXIT_FAILURE);
            }
            robot_set->yaw_sweep.search.base.read(t);
            LOG_INFO("ID7 fine: supervised, 43 deg follow travel. Manual confirmation required.\n");
        }
#endif
    }

    Robot_ctrl::~Robot_ctrl() = default;

    void Robot_ctrl::start_init() {
        // NOTE: register motors here

        rc_controller.init(robot_set);
#ifndef CONFIG_BUBIN
        referee.init(robot_set);
#if !defined(CONFIG_SENTRY)
        super_cap.init(Config::super_cap_can_interface, robot_set);
        super_cap.set(true, 30);
#endif
#endif
        chassis.init(robot_set);
        gimbal.init(robot_set);
        IFDEF(CONFIG_SENTRY, gimbal_sentry.init(robot_set));

        // start DJIMotorManager thread
        Hardware::DJIMotorManager::start();
#ifdef CONFIG_BUBIN
        // gimbal.init()/shoot.init() 已注册 DM4310/DM4340，再启动 DM 发送线程
        Hardware::DMMotorManager::start();
#endif

        threads.emplace_back(&Config::GimbalType::init_task, &gimbal);
        IFDEF(CONFIG_SENTRY, threads.emplace_back(&Gimbal::GimbalT::init_task, &gimbal_sentry));
    }

    void Robot_ctrl::init_join() {
        threads.clear();
    }

    void Robot_ctrl::start() {
        threads.emplace_back(&Config::GimbalType::task, &gimbal);
        threads.emplace_back(&Chassis::Chassis::task, &chassis);
#ifdef CONFIG_BUBIN
        // 在线调参/实时曲线 TCP 服务（默认 9001）
        if (!robot_set->yaw_sweep.local)
            threads.emplace_back(&IO::ScopeServer::task, &scope_server, robot_set);
#endif
#ifndef CONFIG_BUBIN
        threads.emplace_back(&Device::Dji_referee::task, &referee);
        threads.emplace_back(&Device::Dji_referee::task_ui, &referee);
#endif
        IFDEF(CONFIG_SENTRY, threads.emplace_back(&Gimbal::GimbalT::task, &gimbal_sentry));
        IFDEF(__DEBUG__, threads.emplace_back(&Logger::task, &logger));
    }

    void Robot_ctrl::join() {
#ifdef CONFIG_BUBIN
        while (!bubin_stop_requested.load()) {
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        // 请求 GimbalT 做保护锁定（失能 DM），Chassis/Shoot 同步停止输出
        {
            std::lock_guard lock(robot_set->bubin_mtx);
            robot_set->bubin_fault_reason = "程序退出";
            robot_set->bubin_fault = true;
        }
        can_frame zero{};
        zero.can_id = 0x200;
        zero.len = 8;
        for (int i = 0; i < 30; ++i) {
            if (auto can0 = IO::io<CAN>["can0"]) {
                can0->send(zero);
            }
            if (auto can1 = IO::io<CAN>["can1"]) {
                can1->send(zero);
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
        std::_Exit(0);
#else
        threads.clear();
        std::this_thread::sleep_for(std::chrono::seconds(1000));
#endif
    }

    void Robot_ctrl::load_hardware() {
        for (auto& name : Config::CanInitList) {
            IO::io<CAN>.insert(name);
        }
        for (auto& [name, baud_rate, simple_timeout] : Config::SerialInitList) {
            IO::io<SERIAL>.insert(name, baud_rate, simple_timeout);
        }
        for (auto& name : Config::SocketInitList) {
            IO::io<SOCKET>.insert(name);
        }
    }
};  // namespace Robot
