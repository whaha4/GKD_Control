#ifndef __CHASSIS_H__
#define __CHASSIS_H__

#include <deque>
#include <memory>

#include "chassis/chassis_config.hpp"
#include "controller.hpp"
#include "dji_motor.hpp"
#include "pid_controller.hpp"
#include "power_controller.hpp"
#include "robot.hpp"
#include "types.hpp"
#include "logger/logger.hpp"
namespace Chassis
{
#ifdef CONFIG_BUBIN
    struct BubinFollow;
    struct BubinYawFeedback {
        fp32 rel_rad, rotor_rad_s;
        bool world;
    };
    std::array<fp32, 4> bubin_mix(const ChassisConfig &config,
                                 const Robot::Robot_set::Bubin_tune &tune, BubinYawFeedback yaw, fp32 dt,
                                 BubinFollow &follow, fp32 &w_follow,
                                 fp32 vx_set, fp32 vy_set, fp32 wz_set);
    void bubin_wheel_targets(std::array<fp32, 4> request, fp32 limit, fp32 accel, fp32 dt,
                             std::array<fp32, 4> &target);
#endif

    class Chassis
    {
       public:
        Chassis(const ChassisConfig& config);
        ~Chassis() = default;
        // void update_data();
        void init(const std::shared_ptr<Robot::Robot_set>& robot);
        void decomposition_speed(); //速度分解
        [[noreturn]] void task();
        void power_daemon(void* pvParam);

       public:
        // chassis set vertical speed,positive means forward,unit m/s.底盘设定速度 前进方向
        // 前为正，单位 m/s
        fp32 vx_set = 0.f;
        // chassis set horizontal speed,positive means left,unit m/s.底盘设定速度 左右方向
        // 左为正，单位 m/s
        fp32 vy_set = 0.f;
        // chassis set rotation speed,positive means counterclockwise,unit
        // rad/s.底盘设定旋转角速度，逆时针为正 单位 rad/s
        fp32 wz_set = 0.f;

       private:
        static Power::Division resolvePowerDivision();
        void setAllMotorsZero();
        void cleanWheelControllers(bool resetWheelSpeed);

        ChassisConfig config;
        std::deque<Hardware::DJIMotor> motors;
        Power::Manager power_manager;

        // chassis vertical speed, positive means forward,unit m/s. 底盘速度 前进方向 前为正，单位
        // m/s
        fp32 vx = 0.f;
        // chassis horizontal speed, positive means letf,unit m/s.底盘速度 左右方向 左为正  单位 m/s
        fp32 vy = 0.f;
        // chassis rotation speed, positive means counterclockwise,unit
        // rad/s.底盘旋转角速度，逆时针为正
        fp32 wz = 0.f;
        fp32 wheel_speed[4] = {};
        fp32 last_wz_direction = 0.f;
        fp32 max_wheel_speed = 2.5f;
        ControllerList chassis_angle_pid;
        ControllerList wheels_pid[4];
        Power::PowerObj objs[4];
        std::shared_ptr<Robot::Robot_set> robot_set;
#ifdef CONFIG_BUBIN
        std::array<fp32, 4> bubin_target{};
        void bubin_task();
#endif
    };
}  // namespace Chassis

#endif
