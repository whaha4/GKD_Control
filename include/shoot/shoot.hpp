#pragma once

#include <chrono>
#include <memory>

#include "dji_motor.hpp"
#include "dm_motor.hpp"
#include "ramp.hpp"
#include "robot.hpp"
#include "shoot_config.hpp"

namespace Shoot
{
    class Shoot
    {
       public:
        Shoot(const ShootConfig& config);
        void init(const std::shared_ptr<Robot::Robot_set>& robot);
        ~Shoot() = default;
        [[noreturn]] void task();
        bool isJam();
        bool isFrictionOK();

       public:
        bool friction_finish = false;

        int jam_time = 0;
        int back_time = 0;
        int gimbal_id = 0;

        Hardware::DJIMotor left_friction;
        Hardware::DJIMotor right_friction;
#ifdef CONFIG_BUBIN
        Hardware::DMMotor dm_trigger;
        bool trigger_ready = false;
        bool trigger_deadline_set = false;
        std::chrono::steady_clock::time_point trigger_enable_deadline{};
        float friction_integral[2] = {0.0f, 0.0f};
        float friction_currents[2] = {0.0f, 0.0f};
        [[noreturn]] void bubin_task();
        void set_bubin_fault(const char *reason);
#else
        Hardware::DJIMotor trigger;
#endif

        std::shared_ptr<Robot::Robot_set> robot_set;

       private:
        UserLib::Ramp friction_ramp;
    };
}  // namespace Shoot
