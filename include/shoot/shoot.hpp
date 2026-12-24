#pragma once

#include <chrono>
#include <memory>

#include "dji_motor.hpp"
#include "dm_motor.hpp"
#include "ramp.hpp"
#include "robot.hpp"
#include "shoot_config.hpp"
#include "trigger_jam.hpp"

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
        // 本次开火期间摩擦轮是否已达到目标速度；一旦达标就锁存到本次 fire 结束，
        // 之后即使摩擦轮速度波动也不再阻止拨弹转动。
        bool shot_friction_ready = false;
        bool last_spin = false;
        uint64_t trigger_epoch = 0;
        TriggerJam trigger_jam;
        std::chrono::steady_clock::time_point trigger_enable_deadline{};
        float friction_integral[2] = {0.0f, 0.0f};
        float friction_currents[2] = {0.0f, 0.0f};
        [[noreturn]] void bubin_task();
        void bubin_step();
        void set_bubin_fault(const char *reason);
#else
        Hardware::DJIMotor trigger;
#endif

        std::shared_ptr<Robot::Robot_set> robot_set;

       private:
        UserLib::Ramp friction_ramp;
    };
}  // namespace Shoot
