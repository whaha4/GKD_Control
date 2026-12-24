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
        auto &t = robot_set->bubin_tune;
        t.chassis_kp = BubinCfg::chassis_kp;
        t.chassis_ki = BubinCfg::chassis_ki;
        t.chassis_max_out = BubinCfg::chassis_current_limit;
        t.chassis_max_iout = BubinCfg::chassis_integral_limit;
        t.chassis_accel_mps2 = BubinCfg::accel_mps2;
        t.chassis_max_wheel_mps = BubinCfg::follow_wheel_limit_mps;
        t.head_pos_kp = BubinCfg::head_pos_kp;
        t.head_pos_ki = BubinCfg::head_pos_ki;
        t.head_motor_kd = BubinCfg::head_motor_kd;
        t.head_jog_speed_deg_s = BubinCfg::head_jog_speed_deg_s;
        t.neck_pos_kp = BubinCfg::neck_pos_kp;
        t.neck_ki = BubinCfg::neck_ki;
        t.neck_max_torque_nm = BubinCfg::neck_max_torque_nm;
        t.neck_speed_deg_s = BubinCfg::neck_speed_deg_s;
        t.neck_accel_deg_s2 = BubinCfg::neck_accel_deg_s2;
        t.neck_head_ff = BubinCfg::neck_head_ff;
        t.neck_gravity_scale = BubinCfg::neck_gravity_scale;
        t.head_gravity_scale = BubinCfg::head_gravity_scale;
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
