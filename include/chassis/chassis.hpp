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
#ifdef CONFIG_INFANTRY_TUNNEL
    fp32 infantry_tunnel_follow(Pid::PidRad &pid, const Robot::Robot_set::InfantryTunnel_tune &tune,
                                bool world, int8_t direction);
    std::array<fp32, 4> infantry_tunnel_mix(fp32 heading, fp32 forward, fp32 lateral, fp32 turn);
    void infantry_tunnel_wheel_control(Pid::PidPosition &loop, fp32 target, bool enabled, fp32 friction = 0.f);
    void infantry_tunnel_wheel_targets(std::array<fp32, 4> request, fp32 limit, fp32 accel, fp32 dt,
                             std::array<fp32, 4> &target);
#endif

    class Chassis
    {
       public:
        Chassis(const ChassisConfig& config);
        ~Chassis() = default;
        // void update_data();
        void init(const std::shared_ptr<Robot::Robot_set>& robot);
#ifndef CONFIG_INFANTRY_TUNNEL
        void decomposition_speed(); //速度分解
#endif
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
#ifndef CONFIG_INFANTRY_TUNNEL
        void setAllMotorsZero();
        void cleanWheelControllers(bool resetWheelSpeed);
#endif

        ChassisConfig config;
        std::deque<Hardware::DJIMotor> motors;
        Power::Manager power_manager;

        std::array<fp32, 4> wheel_speed{};
#ifndef CONFIG_INFANTRY_TUNNEL
        fp32 last_wz_direction = 0.f;
        ControllerList chassis_angle_pid;
        ControllerList wheels_pid[4];
        Power::PowerObj objs[4];
#endif
        std::shared_ptr<Robot::Robot_set> robot_set;
#ifdef CONFIG_INFANTRY_TUNNEL
        void infantry_tunnel_task();
#endif
    };
}  // namespace Chassis

#endif
