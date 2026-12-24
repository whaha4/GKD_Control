#include "device/rc_controller.hpp"

#include <chrono>
#include <cmath>
#include <mutex>
#include "io.hpp"
#include "referee_runtime.hpp"
#ifdef CONFIG_BUBIN
#include "robot_type_config.hpp"
#endif
#include "serial_interface.hpp"
#include "types.hpp"
#include "utils.hpp"

namespace Device
{

    Rc_Controller::Rc_Controller(const std::string &serial_name) : serial_name(serial_name) {
    }

    void Rc_Controller::init(const std::shared_ptr<Robot::Robot_set> &robot) {
        robot_set = robot;
        auto serial_interface = IO::io<SERIAL>[serial_name];
        if (serial_interface == nullptr) {
            LOG_ERR("RC_CONTROLLER Error: no serial named %s\n", serial_name.c_str());
            return;
        }
        serial_interface->register_callback<Types::ReceivePacket_RC_CTRL>(
            [&](const Types::ReceivePacket_RC_CTRL &rp) { unpack(rp); });
        delta = 0;
    }

    void Rc_Controller::unpack(const Types::ReceivePacket_RC_CTRL &pkg) {
        static constexpr float MAX_SPIN_SPEED = 1.8f;
        static constexpr float MIN_SPIN_SPEED = 1.2f;
        static constexpr float spin_acc = 6.f;
        static bool spin_key_pressed_last = false;
        static const auto runtime_begin = std::chrono::steady_clock::now();
        const auto elapsed_seconds = std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now() - runtime_begin).count();
        const fp32 spin_speed = std::sin(elapsed_seconds / 1000.0f * spin_acc) *
            (MAX_SPIN_SPEED - MIN_SPIN_SPEED) / 2.f + (MAX_SPIN_SPEED + MIN_SPIN_SPEED) / 2.f;
#ifndef CONFIG_SENTRY
        // 两种步兵共用键盘速度和 R 键上升沿，摇杆映射及裁判系统权限仍按车型处理。
        const fp32 key_vx = ((pkg.key & KEY_D) != 0) - ((pkg.key & KEY_A) != 0);
        const fp32 key_vy = ((pkg.key & KEY_W) != 0) - ((pkg.key & KEY_S) != 0);
        const bool spin_pressed = (pkg.key & KEY_R) != 0;
        const bool toggle_spin = spin_pressed && !spin_key_pressed_last;
        const bool mouse_aim = pkg.mouse_r != 0;
        constexpr fp32 key_speed = 1.2f;
#endif
#ifdef CONFIG_BUBIN
        // 新步兵：记录每帧有效性和连续回中中断；
        // 武装/归位/模式/射击状态机由 GimbalT 的 CONFIG_BUBIN 分支统一处理。
        // 保持和 Python 版 Remote 相同的有效范围检查。
        const bool valid = pkg.ch0 >= -700 && pkg.ch0 <= 700 &&
                           pkg.ch1 >= -700 && pkg.ch1 <= 700 &&
                           pkg.ch2 >= -700 && pkg.ch2 <= 700 &&
                           pkg.ch3 >= -700 && pkg.ch3 <= 700 &&
                           pkg.ch4 >= -700 && pkg.ch4 <= 700 &&
                           pkg.s1 >= 1 && pkg.s1 <= 3 &&
                           pkg.s2 >= 1 && pkg.s2 <= 3;
        const uint64_t now_ms = static_cast<uint64_t>(
            std::chrono::duration_cast<std::chrono::milliseconds>(
                std::chrono::steady_clock::now().time_since_epoch()).count());
        {
            std::lock_guard lock(robot_set->bubin_mtx);
            auto &rc = robot_set->bubin_rc;
            // 间隔已超时的首帧不能掩盖掉线，即使底盘线程刚好错过了超时点。
            const bool continuous = valid && rc.fresh(now_ms, Config::Bubin::rc_timeout_ms);
            const bool normal = robot_set->bubin_normal_controls();
            BubinSafety::drive_allowed(*robot_set, continuous, normal || pkg.s2 != S2_UP);
            const bool was_trigger = robot_set->bubin_shoot.trigger;
            robot_set->bubin_shoot.update(normal && continuous && robot_set->bubin_shoot_allowed &&
                                          !robot_set->bubin_fault,
                                          pkg.s2 == S2_UP, pkg.s1 == S1_UP, pkg.s1 == S1_MIDDLE);
            if (!was_trigger && robot_set->bubin_shoot.trigger) ++robot_set->bubin_trigger_epoch;
            rc.ch0 = pkg.ch0;
            rc.ch1 = pkg.ch1;
            rc.ch2 = pkg.ch2;
            rc.ch3 = pkg.ch3;
            rc.ch4 = pkg.ch4;
            rc.s1 = pkg.s1;
            rc.s2 = pkg.s2;
            robot_set->auto_aim_status = valid && mouse_aim && (normal || pkg.s2 != S2_UP);
            if (!robot_set->auto_aim_status || !continuous) {
                robot_set->is_aiming = false;
                robot_set->cv_fire = false;
            }
            // 首次使能与复位仍要求 S2 离开上位。
            rc.stamp(now_ms, valid, pkg.s2 != S2_UP, Config::Bubin::rc_deadband,
                     Config::Bubin::rc_timeout_ms);

            const auto axis = [](int value) -> fp32 {
                const fp32 mag = std::clamp(
                    (std::abs(value) - Config::Bubin::rc_deadband) /
                    (660.0f - Config::Bubin::rc_deadband), 0.0f, 1.0f);
                return std::copysign(mag, static_cast<fp32>(value));
            };
            if (pkg.key & (KEY_W | KEY_A | KEY_S | KEY_D)) {
                robot_set->vx_set = key_vx * key_speed;
                robot_set->vy_set = key_vy * key_speed;
            } else {
                robot_set->vx_set = axis(pkg.ch3) * CHASSIS_SPEED_SCALE;
                robot_set->vy_set = axis(pkg.ch2) * CHASSIS_SPEED_SCALE;
            }

            if (toggle_spin) robot_set->spin_state = !robot_set->spin_state;
            spin_key_pressed_last = spin_pressed;
            robot_set->wz_set = robot_set->spin_state ? spin_speed :
                (M_PIf / 180.f) * Config::Bubin::yaw_ch0_sign * axis(pkg.ch0) * Config::Bubin::yaw_rc_speed_deg_s;
        }
#else
        static bool spin_enabled = false;
        const bool referee_connected = RefereeRuntime::is_connected(*robot_set);
        const bool chassis_output_enabled =
            RefereeRuntime::chassis_output_enabled(*robot_set, referee_connected);
        const bool shooter_output_enabled =
            RefereeRuntime::shooter_output_enabled(*robot_set, referee_connected);
       
        if (pkg.s1 == S1_DOWN && pkg.s2 == S2_DOWN && pkg.ch4 == ROLL_UP_MAX) {
            inited = true;
        } 

        if (!chassis_output_enabled) {
            robot_set->wz_set = 0;
            robot_set->spin_state = false;
            spin_key_pressed_last = false;
            spin_enabled = false;
        }

        if (!shooter_output_enabled) {
            robot_set->friction_open = false;
            robot_set->friction_real_state = false;
            robot_set->fric_led_open = false;
            robot_set->shoot_open = SHOOT_PERMISSION_NONE;
            robot_set->cv_fire = false;
        }

#ifndef CONFIG_SENTRY
        robot_set->vx_set = key_vx * key_speed;
        robot_set->vy_set = key_vy * key_speed;
        if (chassis_output_enabled) {
            if (toggle_spin) spin_enabled = !spin_enabled;
            spin_key_pressed_last = spin_pressed;
            robot_set->wz_set = spin_enabled ? spin_speed : 0.f;
        }

        if (shooter_output_enabled) robot_set->friction_open = true;
        robot_set->auto_aim_status = mouse_aim || (pkg.s1 == S1_DOWN && pkg.s2 == S2_UP);

        if (pkg.mouse_l || pkg.ch4 == ROLL_DOWN_MAX) {
            robot_set->shoot_open = SHOOT_PERMISSION_GIMBAL1;
        } else {
            robot_set->shoot_open = SHOOT_PERMISSION_NONE;
        }

        // LOG_INFO("mouse_y:%d robot_set->gimbalT_1_pitch_set:%f\n",pkg.mouse_y, robot_set->gimbalT_1_pitch_set);
        // LOG_INFO("mouse_x:%d\n", pkg.mouse_x);
        // LOG_INFO("pkg size: %lu\t real size: %lu\n", sizeof(Types::ReceivePacket_RC_CTRL), sizeof(pkg));
        if (!robot_set->auto_aim_status) {
            robot_set->gimbalT_1_yaw_set += pkg.mouse_x / 10000.;
            robot_set->gimbalT_1_pitch_set -= pkg.mouse_y / 10000.;
            robot_set->gimbalT_1_pitch_set =
                std::clamp(robot_set->gimbalT_1_pitch_set, -0.2f, 0.275f); 
        }




#endif

        static bool use_key = false;

        if (pkg.key & KEY_PRESS) {
            use_key = true;
        }

        if (use_key) {
            return; 
        }
            

        // auto-aim, disable control
        // if (pkg.s1 == S1_DOWN) {
        //     return; 
        // }
        if (inited) {
            // LOG_INFO("rc controller ch1 %d %d %d %d\n", pkg.s1, pkg.s2, pkg.ch1, pkg.ch3);
            robot_set->vx_set = ((float)pkg.ch3 / RC_SCALE) * CHASSIS_SPEED_SCALE;
            robot_set->vy_set = ((float)pkg.ch2 / RC_SCALE) * CHASSIS_SPEED_SCALE;

            if (robot_set->mode == Types::ROBOT_MODE::ROBOT_SEARCH) {
                robot_set->gimbal_sentry_yaw_set += ((float)pkg.ch0 / RC_SCALE) * GIMBAL_YAW_SENSITIVITY;
            } else if(!robot_set->auto_aim_status){
                robot_set->gimbalT_1_yaw_set += ((float)pkg.ch0 / RC_SCALE) * GIMBAL_YAW_SENSITIVITY;
                robot_set->gimbalT_1_pitch_set = ((float)pkg.ch1 / RC_SCALE) * GIMBAL_PITCH_SENSITIVITY;
                
                IFDEF(CONFIG_SENTRY, robot_set->gimbalT_2_yaw_set = robot_set->gimbalT_1_yaw_set;
                    robot_set->gimbalT_2_pitch_set = robot_set->gimbalT_1_pitch_set;)
            }

            if (pkg.s1 == S1_UP)
                robot_set->wz_set = spin_speed;
            else
                robot_set->wz_set = 0;

            // if (pkg.s2 == S2_UP)
            //     robot_set->friction_open = true;
            // else
            //     robot_set->friction_open = false;
            robot_set->friction_open = true;


            IFDEF(
                CONFIG_SENTRY,
                if (pkg.s2 == S2_DOWN) {
                    robot_set->sentry_follow_gimbal = true;
                    // robot_set->friction_open = true;
                    if (pkg.ch4 == ROLL_DOWN_MAX)
                        robot_set->shoot_open = SHOOT_PERMISSION_GIMBAL1s;
                    else
                        robot_set->shoot_open = SHOOT_PERMISSION_NONE;
                } else {
                    robot_set->sentry_follow_gimbal = false;
                    // robot_set->friction_open = false; // 所有相关fric注释是为了比赛一直开摩擦轮
                })
        }
#endif
        update_time();
    }
}  // namespace Device
