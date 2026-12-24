#include "gimbal/gimbal_temp.hpp"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <fstream>
#include <iomanip>
#include <mutex>
#include <sys/stat.h>

#include "UI.hpp"
#include "control/ramp.hpp"
#include "gimbal/gimbal_config.hpp"
#include "macro_helpers.hpp"
#include "referee_runtime.hpp"
#include "robot_controller.hpp"
#include "robot_type_config.hpp"
#include "serial/serial.h"
#include "types.hpp"
#include "user_lib.hpp"
#include "utils.hpp"
#include <cmath>
#include <cstdarg>
#include <ctime>
#include <cstring>

namespace {

std::mutex g_imu_log_mtx;
std::once_flag g_imu_log_once;
std::ofstream g_imu_log_ofs;
std::chrono::steady_clock::time_point g_imu_log_t0;
std::chrono::steady_clock::time_point g_imu_log_last;

void imu_log_init() {
    // Resolve relative to current working directory (normally project root when running).
    ::mkdir("../../../../log", 0755);  // ignore EEXIST and other non-fatal errors
    g_imu_log_ofs.open("../../../../log/imu.txt", std::ios::out | std::ios::trunc);
    if (g_imu_log_ofs.is_open()) {
        g_imu_log_ofs << "# t_s,id,pitch_set_rad,yaw_set_rad,pitch_rad,yaw_rad,"
                         "pitch_rate_rad_s,yaw_rate_rad_s\n";
        g_imu_log_ofs << std::fixed << std::setprecision(6);
    }
    g_imu_log_t0 = std::chrono::steady_clock::now();
    g_imu_log_last = g_imu_log_t0;
}

void imu_log_write(
    int gimbal_id,
    float pitch_set_rad,
    float yaw_set_rad,
    float pitch_rad,
    float yaw_rad,
    float pitch_rate_rad_s,
    float yaw_rate_rad_s) {
    std::call_once(g_imu_log_once, imu_log_init);
    if (!g_imu_log_ofs.is_open()) {
        return;
    }

    const auto now = std::chrono::steady_clock::now();
    std::lock_guard<std::mutex> lk(g_imu_log_mtx);
    // Default: ~100Hz logging (adjust if needed).
    if (now - g_imu_log_last < std::chrono::milliseconds(10)) {
        return;
    }
    g_imu_log_last = now;

    const double t_s =
        std::chrono::duration_cast<std::chrono::duration<double>>(now - g_imu_log_t0).count();
    g_imu_log_ofs << t_s << "," << gimbal_id << "," << pitch_set_rad << ","
                  << yaw_set_rad << "," << pitch_rad << "," << yaw_rad << ","
                  << pitch_rate_rad_s << "," << yaw_rate_rad_s << "\n";
    // Keep data visible even if the process exits unexpectedly during debug.
    g_imu_log_ofs.flush();
}

std::mutex g_yaw_speed_log_mtx;
std::once_flag g_yaw_speed_log_once;
std::ofstream g_yaw_speed_log_ofs;
std::chrono::steady_clock::time_point g_yaw_speed_log_t0;
std::chrono::steady_clock::time_point g_yaw_speed_log_last;

void yaw_speed_log_init() {
    ::mkdir("../../../../log", 0755);
    g_yaw_speed_log_ofs.open("../../../../log/yaw_speed.txt", std::ios::out | std::ios::trunc);
    if (g_yaw_speed_log_ofs.is_open()) {
        g_yaw_speed_log_ofs << "# t_s,id,target_rad_s,actual_rad_s,give_current\n";
        g_yaw_speed_log_ofs << std::fixed << std::setprecision(6);
    }
    g_yaw_speed_log_t0 = std::chrono::steady_clock::now();
    g_yaw_speed_log_last = g_yaw_speed_log_t0;
}

void yaw_speed_log_write(int gimbal_id, float target_rad_s, float actual_rad_s, int give_current) {
    std::call_once(g_yaw_speed_log_once, yaw_speed_log_init);
    if (!g_yaw_speed_log_ofs.is_open()) {
        return;
    }

    const auto now = std::chrono::steady_clock::now();
    std::lock_guard<std::mutex> lk(g_yaw_speed_log_mtx);
    if (now - g_yaw_speed_log_last < std::chrono::milliseconds(10)) {
        return;
    }
    g_yaw_speed_log_last = now;

    const double t_s =
        std::chrono::duration_cast<std::chrono::duration<double>>(now - g_yaw_speed_log_t0).count();
    g_yaw_speed_log_ofs << t_s << "," << gimbal_id << "," << target_rad_s << ","
                        << actual_rad_s << "," << give_current << "\n";
    g_yaw_speed_log_ofs.flush();
}
}  // namespace

namespace Gimbal
{
#ifdef CONFIG_BUBIN
    GimbalT::GimbalT(const GimbalConfig &config)
        : robot_set(nullptr),
          config(config),
          neck_motor(config.bubin_neck_motor_config.value()),
          head_motor(config.bubin_head_motor_config.value()),
          yaw_motor(config.bubin_yaw_motor_config.value()),
          imu(config.imu_serial_port),
          shoot(config.shoot_config) {
    }
#else
    GimbalT::GimbalT(const GimbalConfig &config)
        : config(config),
          imu_yaw(config.imu_serial_port),  
          imu_pitch(config.imu_serial_port_pitch.empty() ? config.imu_serial_port
                                                        : config.imu_serial_port_pitch),
#ifdef CONFIG_INFANTRY
          yaw_motor(config.yaw_motor_config.can_name_,
                    config.yaw_motor_config.id_,
                    config.yaw_command_header),
#else
          yaw_motor(config.yaw_motor_config),
#endif
          pitch_motor(config.pitch_motor_config),
          yaw_set(nullptr),
          another_yaw_set(nullptr),
          another_pitch_set(nullptr),
          pitch_set(nullptr),
          yaw_rela(nullptr),
          shoot(config.shoot_config) {
        receive_auto_aim = std::chrono::steady_clock::now();
    }
#endif

    void GimbalT::init(const std::shared_ptr<Robot::Robot_set> &robot) {
        robot_set = robot;
#ifdef CONFIG_BUBIN
        shoot.init(robot);
        imu.enable();
        bubin_init_auto_aim();
        Hardware::DMMotorManager::register_motor(neck_motor);
        Hardware::DMMotorManager::register_motor(head_motor);
        Hardware::DMMotorManager::register_motor(yaw_motor);
        if (!neck_motor.registered() || !head_motor.registered() || !yaw_motor.registered()) {
            LOG_ERR("Gimbal bubin: DM motor register failed (neck=%d head=%d yaw=%d)\n",
                    neck_motor.registered(), head_motor.registered(), yaw_motor.registered());
        }
        return;
#else
        shoot.init(robot);
        if (config.gimbal_id == 1) {
            yaw_set = &robot_set->gimbalT_1_yaw_set;
            another_yaw_set = &robot_set->gimbalT_2_yaw_set;
            another_pitch_set = &robot_set->gimbalT_2_pitch_set;
            pitch_set = &robot_set->gimbalT_1_pitch_set;
            yaw_rela = &robot_set->gimbalT_1_yaw_reletive;
        } else {
            yaw_set = &robot_set->gimbalT_2_yaw_set;
            another_yaw_set = &robot_set->gimbalT_1_yaw_set;
            another_pitch_set = &robot_set->gimbalT_1_pitch_set;
            pitch_set = &robot_set->gimbalT_2_pitch_set;
            yaw_rela = &robot_set->gimbalT_2_yaw_reletive;
        }

        yaw_motor.setCtrl(Pid::PidPosition(config.yaw_rate_pid_config, yaw_gyro)); //速度环     
        pitch_motor.setCtrl(
            Pid::PidPosition(config.pitch_rate_pid_config, pitch_gyro) >>
            Pid::Invert(config.gimbal_motor_dir));

        yaw_relative_pid = Pid::PidRad(config.yaw_relative_pid_config, yaw_relative);
        MUXDEF(
            CONFIG_SENTRY,
            yaw_absolute_pid =
                Pid::PidRad(config.yaw_absolute_pid_config, fake_yaw_abs) >> Pid::Invert(-1),
            yaw_absolute_pid =
                Pid::PidRad(config.yaw_absolute_pid_config, imu_yaw.yaw) ) >> Pid::Invert(-1);   //位置环

        pitch_absolute_pid = Pid::PidRad(config.pitch_absolute_pid_config, imu_pitch.pitch);

        imu_yaw.enable();
        imu_pitch.enable();
        yaw_motor.enable();
        pitch_motor.enable();

        IO::io<SOCKET>["AUTO_AIM_CONTROL"]->add_client(
            config.header, config.auto_aim_ip, config.auto_aim_port);

        IO::io<SOCKET>["AUTO_AIM_CONTROL"]->register_callback_key(
            config.header, [this](const Robot::Auto_aim_control &vc) {
                // LOG_INFO("socket recive %f %f %d %d\n",vc.yaw_set,vc.pitch_set,vc.fire,config.gimbal_id);
                receive_auto_aim = std::chrono::steady_clock::now();
                if (robot_set->auto_aim_status && robot_set->mode != Types::ROBOT_MODE::ROBOT_INIT) {
                    robot_set->set_mode(Types::ROBOT_MODE::ROBOT_FOLLOW_GIMBAL);
                    robot_set->cv_fire = vc.fire;
                    if (vc.fire && ISDEF(CONFIG_SENTRY)) {
                        robot_set->shoot_open |= config.gimbal_id;
                    }

                    if ((robot_set->shoot_open & (3 - config.gimbal_id)) == 0) {
                        *another_yaw_set = vc.yaw_set;
                        *another_pitch_set = vc.pitch_set;
                    }
                    // LOG_INFO("status:%d\n",robot_set->auto_aim_status);
                    // LOG_INFO("yaw:%f,pitch:%f\n",vc.yaw_set,vc.pitch_set);
                    // if (!ISDEF(CONFIG_SENTRY) && !robot_set->auto_aim_status)
                    //     return;
                    *yaw_set = vc.yaw_set;
                    *pitch_set = vc.pitch_set;
                }
            });

        std::thread check_auto_aim([this] {
            while (true) {
                if (robot_set->sentry_follow_gimbal) {
                    IFDEF(
                        CONFIG_SENTRY, robot_set->set_mode(Types::ROBOT_MODE::ROBOT_FOLLOW_GIMBAL));
                    continue;
                }
                if (std::chrono::steady_clock::now() - receive_auto_aim >
                    std::chrono::milliseconds(300)) {
                    if (robot_set->auto_aim_status || robot_set->cv_fire) {
                        robot_set->shoot_open &= ~config.gimbal_id;
                    }
                    robot_set->cv_fire = false;
                }
                // LOG_INFO("shoot open %d\n", robot_set->shoot_open);
                if (robot_set->shoot_open == 0) {
                    IFDEF(CONFIG_SENTRY, robot_set->set_mode(Types::ROBOT_MODE::ROBOT_SEARCH));
                }
                UserLib::sleep_ms(10);
            }
        });

        check_auto_aim.detach();
#endif
    }

    void GimbalT::init_task() {
#ifdef CONFIG_BUBIN
        const auto t0 = std::chrono::steady_clock::now();
        while (true) {
            sample = imu.snapshot(Config::Bubin::imu_timeout_s);
            if (sample.has_gyro && sample.has_quat && !neck_motor.offline() &&
                !head_motor.offline() && !yaw_motor.offline()) break;
            if (std::chrono::steady_clock::now() - t0 > std::chrono::seconds(3)) {
                LOG_ERR("Gimbal bubin init timeout: gyro=%d quat=%d neck=%d head=%d yaw=%d\n",
                        sample.has_gyro, sample.has_quat, neck_motor.offline(), head_motor.offline(),
                        yaw_motor.offline());
                break;
            }
            UserLib::sleep_ms(5);
        }
        LOG_INFO("Gimbal bubin ready: neck %.2f deg, head %.2f deg, yaw_rel %.2f deg\n",
                 bubin_neck_deg(), bubin_head_deg(), bubin_yaw_rel_deg());
        return;
#else
        static int delta = 0;
        while ((imu_yaw.offline() && imu_pitch.offline()) || yaw_motor.offline() || pitch_motor.offline()) {
#ifdef CONFIG_INFANTRY
            static auto last_yaw_probe = std::chrono::steady_clock::now() - std::chrono::milliseconds(100);
            const auto now = std::chrono::steady_clock::now();
            if (yaw_motor.offline() && now - last_yaw_probe >= std::chrono::milliseconds(50)) {
                yaw_motor.run();
                yaw_motor.request_status_2();
                last_yaw_probe = now;
            }
#endif
            UserLib::sleep_ms(Config::GIMBAL_CONTROL_TIME);
            LOG_INFO(
                "status: imu_yaw:%s | imu_pitch:%s | yaw:%s | pitch:%s\n",
                (imu_yaw.offline() == 1) ? "off" : "on",
                (imu_pitch.offline() == 1) ? "off" : "on",
                (yaw_motor.offline() == 1) ? "off" : "on",
                (pitch_motor.offline() == 1) ? "off" : "on");
            delta++;
            if (delta > 1000)
                exit(-1);
        }       
        static const auto runtime_begin = std::chrono::steady_clock::now();

        while (robot_set->inited != Types::Init_status::INIT_FINISH) {
             const auto elapsed_milliseconds = std::chrono::duration_cast<std::chrono::milliseconds>
            (std::chrono::steady_clock::now() - runtime_begin) .count();
            update_data();
            if (config.gimbal_id == 2) {
                robot_set->inited |= 1 << 1;
            }

            0.f >> yaw_relative_pid >> yaw_motor;
            0.f >> pitch_absolute_pid >> pitch_motor;

            // delta++;
            //  if (delta > 10000)
            //     exit(-1);

            // if ( elapsed_milliseconds % 4000 < 2000 ){
            //     -1.f >> yaw_absolute_pid >> yaw_motor;
            // } else if(  elapsed_milliseconds % 4000 > 2000){
            //     -1.8f >> yaw_absolute_pid >> yaw_motor;
            // }

            // if ( elapsed_milliseconds % 4000 < 2000 ){
            //     -0.2f >> yaw_motor;
            // } else if(  elapsed_milliseconds % 4000 > 2000){
            //     0.2f >> yaw_motor;
            // }

            // 测试速度环效果
            // static constexpr float max_speed = 2.f;
            //  float speed_target = 0;
            // if (elapsed_milliseconds % 3600*0.5 < 200*0.5) {
            //     yaw_motor.set(0);
            //     speed_target = 0;
            // } else if (elapsed_milliseconds % 3600*0.5 > 200*0.5 && elapsed_milliseconds % 3600*0.5 < 1200*0.5) {
            //     yaw_motor.set(max_speed);
            //     speed_target = max_speed;
            // } else if (elapsed_milliseconds % 3600*0.5 > 1200*0.5 && elapsed_milliseconds % 3600*0.5 < 1800*0.5) {
            //     yaw_motor.set(-max_speed);
            //     speed_target = -max_speed;
            // } else if (elapsed_milliseconds % 3600*0.5 > 1800*0.5 && elapsed_milliseconds % 3600*0.5 < 2000*0.5) {
            //     yaw_motor.set(0);
            //     speed_target = 0;
            // } else if (elapsed_milliseconds % 3600*0.5 > 2000*0.5 && elapsed_milliseconds % 3600*0.5 < 2800*0.5) {
            //     yaw_motor.set(max_speed*0.1);
            //     speed_target = max_speed*0.1;
            // } else if (elapsed_milliseconds % 3600*0.5 > 2800*0.5 && elapsed_milliseconds % 3600*0.5 < 3600*0.5) {
            //     yaw_motor.set(-max_speed*0.1);
            //     speed_target = -max_speed*0.1;
            // }
            // yaw_speed_log_write(config.gimbal_id, speed_target, yaw_gyro, yaw_motor.give_current);
            // printf("target: %f, actual: %f\n", speed_target, yaw_gyro);

          
            
            // 速度环 阶跃
            // 0-200ms 0A   
            // 200-1200ms 100
            // 1200-1800ms -100
            // 1800-2000ms 0
            // 2000-2800ms 50
            // 2800-3600ms -50
            // int max_current = 100;
            // if (elapsed_milliseconds % 3600 < 600) {
            //     yaw_motor.set(0);
            // } else if (elapsed_milliseconds % 3600 > 600 && elapsed_milliseconds % 3600 < 1200) {
            //     yaw_motor.set(max_current);
            // } else if (elapsed_milliseconds % 3600 > 1200 && elapsed_milliseconds % 3600 < 1800) {
            //     yaw_motor.set(-max_current);
            // } else if (elapsed_milliseconds % 3600 > 1800 && elapsed_milliseconds % 3600 < 2000) {
            //     yaw_motor.set(0);
            // } else if (elapsed_milliseconds % 3600 > 2000 && elapsed_milliseconds % 3600 < 2800) {
            //     yaw_motor.set(max_current*0.5);
            // } else if (elapsed_milliseconds % 3600 > 2800 && elapsed_milliseconds % 3600 < 3600) {
            //     yaw_motor.set(-max_current*0.5);
            // }

            

            // 速度环 正弦
            // yaw_motor.set(std::sin(2.0 * std::acos(-1.0) * elapsed_milliseconds / 1500.0) * max_current);


            // if (elapsed_milliseconds % 3600*0.5 < 200*0.5) {
            //     yaw_motor.set(0);
            //     speed_target = 0;
            // } else if (elapsed_milliseconds % 3600*0.5 > 200*0.5 && elapsed_milliseconds % 3600*0.5 < 1200*0.5) {
            //     yaw_motor.set(max_speed);
            //     speed_target = max_speed;
            // } else if (elapsed_milliseconds % 3600*0.5 > 1200*0.5 && elapsed_milliseconds % 3600*0.5 < 1800*0.5) {
            //     yaw_motor.set(-max_speed);
            //     speed_target = -max_speed;
            // } else if (elapsed_milliseconds % 3600*0.5 > 1800*0.5 && elapsed_milliseconds % 3600*0.5 < 2000*0.5) {
            //     yaw_motor.set(0);
            //     speed_target = 0;
            // } else if (elapsed_milliseconds % 3600*0.5 > 2000*0.5 && elapsed_milliseconds % 3600*0.5 < 2800*0.5) {
            //     yaw_motor.set(max_speed*0.1);
            //     speed_target = max_speed*0.1;
            // } else if (elapsed_milliseconds % 3600*0.5 > 2800*0.5 && elapsed_milliseconds % 3600*0.5 < 3600*0.5) {
            //     yaw_motor.set(-max_speed*0.1);
            //     speed_target = -max_speed*0.1;
            // }

            // if (elapsed_milliseconds % 600 < 300) {
            //     yaw_motor.set(max_speed);
            //     speed_target = max_speed;
            // } else{
            //     yaw_motor.set(-max_speed);
            //     speed_target = -max_speed;
            // }

            // YAW 速度环 科学调参采集
            // printf("%ld,%d,%f\n", elapsed_milliseconds, yaw_motor.give_current, yaw_gyro);

            // YAW 位置环
            // printf("%ld,%f,%f\n", elapsed_milliseconds, speed_target, imu_yaw.yaw);
            // printf("%d\n",yaw_motor.motor_measure_.ecd);
            // LOG_INFO(
            //    "imu : %6f %6f %6f %6d\n",
            //    imu.yaw,
            //    imu.pitch,
            //    imu.roll,
            //    yaw_motor.motor_measure_.ecd);

            if (fabs(yaw_relative) < Config::GIMBAL_INIT_EXP &&
                fabs(imu_pitch.pitch) < Config::GIMBAL_INIT_EXP) {
                init_stop_times += 1;
            } else {
                init_stop_times = 0;
            }

            MUXDEF(CONFIG_SENTRY, *yaw_set = robot_set->gimbal_sentry_yaw, *yaw_set = imu_yaw.yaw);
            *pitch_set = 0;

            if (init_stop_times >= Config::GIMBAL_INIT_STOP_TIME) {
                if (config.gimbal_id == 1)
                    robot_set->inited |= 1;
                else
                    robot_set->inited |= 1 << 1;
            }
            UserLib::sleep_ms(config.ControlTime);
        }
#endif
    }

    [[noreturn]] void GimbalT::task() {
#ifdef CONFIG_BUBIN
        bubin_task_run();
#else
        std::jthread shoot_thread(&Shoot::Shoot::task, &shoot);
        static const auto runtime_begin = std::chrono::steady_clock::now();
        Types::ROBOT_MODE last_mode = robot_set->mode;
        int init_time = 0;
        while (true) {
            const auto elapsed_milliseconds = std::chrono::duration_cast<std::chrono::milliseconds>
            (std::chrono::steady_clock::now() - runtime_begin) .count();
            update_data();

            if(last_mode != Types::ROBOT_INIT && robot_set->mode == Types::ROBOT_INIT){
                init_time = 0;
            }

            last_mode = robot_set->mode;

            // {                
            //     static constexpr float MAX_POINT = -0.1f;
            //     static constexpr float MIN_POINT = 0.1f;

            //     robot_set->gimbalT_1_yaw_set = std::sin(elapsed_milliseconds / 1000.0f * 24 ) * ( MAX_POINT - MIN_POINT) / 2 + (MAX_POINT + MIN_POINT) / 2;
            //     robot_set->gimbalT_1_yaw_set >> yaw_absolute_pid >> yaw_motor;
            //     UserLib::sleep_ms(config.ControlTime);

            //     continue;               
            // }

            // LOG_INFO("%d: yaw set %f, imu yaw %f\n", config.header, *yaw_set, imu.yaw);
            if (robot_set->mode == Types::ROBOT_MODE::ROBOT_NO_FORCE) {
                yaw_motor.give_current = 0;
                pitch_motor.give_current = 0;
            } else if (robot_set->mode == Types::ROBOT_MODE::ROBOT_INIT) {
                robot_set->fric_led_open = false;
                0 >> yaw_relative_pid >> yaw_motor;
                0 >> pitch_absolute_pid >> pitch_motor;
                yaw_absolute_pid.clean();
                pitch_absolute_pid.clean();

                if (RefereeRuntime::chassis_output_enabled(
                        *robot_set,
                        RefereeRuntime::is_connected(*robot_set)))
                    init_time ++;

                // LOG_INFO("init time : %d\n",init_time);

                if(init_time > 3000){
                    *yaw_set = imu_yaw.yaw;
                    *pitch_set = imu_pitch.pitch;
                    robot_set->mode = Types::ROBOT_MODE::ROBOT_FOLLOW_GIMBAL;
                }
                
            }           
            else if (robot_set->mode == Types::ROBOT_MODE::ROBOT_SEARCH) {
                static float delta = 0;
                static float delta_1 = 0;

                float yaw = (sin(delta) - 1) * (M_PIf / 2);
                float pitch = sin(delta_1) * 0.30 + 0.165;
                delta += 0.001;
                delta_1 += 0.003;

                if (config.gimbal_id == 1) {
                    yaw >> yaw_relative_pid >> yaw_motor;
                } else {
                    -yaw >> yaw_relative_pid >> yaw_motor;
                }
                *pitch_set = std::clamp((double)pitch, -0.18, 0.51);
                *pitch_set >> pitch_absolute_pid >> pitch_motor;
            } else {
                // NOTE: 抽象双头限位
                MUXDEF(
                    CONFIG_SENTRY, static float yr; static flz
                    if (config.gimbal_id == 1 && (yr < -2.6 || yr > 0.5)) {
                        if (yr > 0)
                            ty = robot_set->gimbal_sentry_yaw - (0.5);
                        else
                            ty = robot_set->gimbal_sentry_yaw - (-2.6);
                    } else if (config.gimbal_id == 2 && (yr < -0.5 || yr > 2.6)) {
                        if (yr > 0)
                            ty = robot_set->gimbal_sentry_yaw - 2.6;
                        else
                            ty = robot_set->gimbal_sentry_yaw - (-0.5);
                    } else { ty = *yaw_set; }

                    ty >>
                    yaw_absolute_pid >> yaw_motor;
                    , *yaw_set >> yaw_absolute_pid >> yaw_motor;)
                // LOG_INFO("yaw set %f, imu yaw %f\n", *yaw_set, imu_yaw.yaw);
                //LOG_INFO("mode:%d\n", robot_set->mode);
                // LOG_INFO("%f\n", *pitch_set);
#ifdef CONFIG_INFANTRY
                *pitch_set = std::clamp(*pitch_set, -0.2f, 0.275f);
#endif
                *pitch_set >> pitch_absolute_pid >> pitch_motor;
                //LOG_INFO("status::%d\n", robot_set->auto_aim_status);
            }
            // if (config.gimbal_id == 1)
            // LOG_INFO("%dpitch set %f\n", config.gimbal_id, *pitch_set);
            // LOG_INFO("robot id % d\n", robot_set->referee_info.game_robot_status_data.robot_id);
            Robot::SendAutoAimInfo pkg;
            pkg.header = config.header;
            MUXDEF(CONFIG_SENTRY, pkg.yaw = fake_yaw_abs, pkg.yaw = imu_yaw.yaw);
            pkg.pitch = imu_pitch.pitch;
            pkg.roll = imu_yaw.roll;
            pkg.red = robot_set->referee_info.game_robot_status_data.robot_id < 100;
            // LOG_INFO("%s\n", (pkg.red == 1) ? "red" : "blue" );
            // LOG_INFO("pkg.pitch:%f | pitch:%f | errr:%f\n", pkg.pitch, *pitch_set, pkg.pitch - *pitch_set);
            IO::io<SOCKET>["AUTO_AIM_CONTROL"]->send(pkg);



            UserLib::sleep_ms(config.ControlTime);
        }
#endif
    }

#ifndef CONFIG_BUBIN
    void GimbalT::update_data() {
        if (imu_yaw.offline() && !imu_pitch.offline()) {
        // if (true) {
            imu_yaw.yaw = imu_pitch.yaw;
            imu_yaw.pitch = imu_pitch.pitch;
            imu_yaw.roll = imu_pitch.roll;
            imu_yaw.yaw_rate = imu_pitch.yaw_rate;
            imu_yaw.pitch_rate = imu_pitch.pitch_rate;
            imu_yaw.roll_rate = imu_pitch.roll_rate;
        }
        yaw_relative = UserLib::rad_format(
        Config::M9025_ECD_TO_RAD *
        ((fp32)yaw_motor.motor_measure.ecd - Config::GIMBAL3_YAW_OFFSET_ECD));
        yaw_gyro = (std::cos(imu_pitch.pitch) * imu_yaw.yaw_rate -
                    std::sin(imu_pitch.pitch) * imu_yaw.roll_rate);
        pitch_gyro = imu_pitch.pitch_rate;

        // auto newYawOffSet = static_cast<uint16_t>(yaw_motor.motor_measure.ecd);
        // LOG_INFO("newYawOffSet: %u\n", newYawOffSet);
        // gimbal sentry follow needs
        // LOG_INFO("imu.pitch:%f | pitch_set:%f\n", imu_pitch.pitch, robot_set->gimbalT_1_pitch_set);        //  LOG_INFO("imu.yaw:%f\n", imu_yaw.yaw);
        // LOG_INFO("imu.yaw:%f | yaw_set:%f\n", imu_yaw.yaw, robot_set->gimbalT_1_yaw_set);
        // LOG_INFO("imu.pitch_rate:%f\n", imu.pitch_rate);
        // LOG_INFO("imu.yaw_rate:%f\n", imu_yaw.yaw_rate);
        // 画图脚本scripts/draw_imu.py
        imu_log_write(
            config.gimbal_id,
            *pitch_set,
            *yaw_set,
            imu_pitch.pitch,
            imu_yaw.yaw,
            imu_pitch.pitch_rate,
            imu_yaw.yaw_rate);
        *yaw_rela = yaw_relative;
        fake_yaw_abs = robot_set->gimbal_sentry_yaw - yaw_relative;
    }
#endif


#ifdef CONFIG_BUBIN
namespace
{
    constexpr float kBubinRad2Deg = 57.29577951308232f;
    constexpr float kBubinDeg2Rad = 0.017453292519943295f;

    float bubin_wrap180f(float deg) {
        float r = std::fmod(deg + 180.0f, 360.0f);
        if (r < 0.0f) {
            r += 360.0f;
        }
        return r - 180.0f;
    }

    float bubin_bench_axis(float value) {
        const float mag = std::clamp(
            (std::abs(value) - Config::Bubin::rc_deadband) / (660.0f - Config::Bubin::rc_deadband),
            0.0f, 1.0f);
        return std::copysign(mag, value);
    }

    uint64_t bubin_steady_ms() {
        return static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count());
    }
}  // namespace

    void GimbalT::bubin_init_auto_aim() {
        auto *socket = IO::io<SOCKET>["AUTO_AIM_CONTROL"];
        socket->add_client(config.header, config.auto_aim_ip, config.auto_aim_port);
        socket->register_callback_key(config.header, [this](const Robot::Auto_aim_control &vc) {
            if (!std::isfinite(vc.yaw_set) || !std::isfinite(vc.pitch_set)) return;
            std::lock_guard lock(robot_set->bubin_mtx);
            receive_auto_aim = std::chrono::steady_clock::now();
            if (!robot_set->auto_aim_status || robot_set->bubin_fault ||
                !robot_set->bubin_rc.fresh(bubin_steady_ms(), Config::Bubin::rc_timeout_ms)) return;

            // 直接复用老步兵字段（rad）。不写 Bubin 的运动目标和发射输出。
            robot_set->gimbalT_1_yaw_set = vc.yaw_set;
            robot_set->gimbalT_1_pitch_set = vc.pitch_set;
            robot_set->cv_fire = vc.fire;
            robot_set->is_aiming = true;
        });
        socket->start_auto_aim();
    }

    void GimbalT::bubin_update_auto_aim() {
        {
            std::lock_guard lock(robot_set->bubin_mtx);
            if (!robot_set->bubin_rc.fresh(bubin_steady_ms(), Config::Bubin::rc_timeout_ms))
                robot_set->auto_aim_status = false;
            if (!robot_set->auto_aim_status || robot_set->bubin_fault ||
                std::chrono::steady_clock::now() - receive_auto_aim > std::chrono::milliseconds(300)) {
                robot_set->is_aiming = false;
                robot_set->cv_fire = false;
            }
        }

        // 老步兵协议直接发送 IMU 欧拉角（rad），不取多圈 yaw 或电机角。
        if (!sample.has_quat || !std::isfinite(sample.yaw) || !std::isfinite(sample.pitch) ||
            !std::isfinite(sample.roll)) return;
        const Robot::SendAutoAimInfo pkg{
            config.header, sample.yaw, sample.pitch, sample.roll, Config::Bubin::auto_aim_red};
        IO::io<SOCKET>["AUTO_AIM_CONTROL"]->send(pkg);
    }

    float GimbalT::bubin_neck_deg() const {
        return neck_motor.feedback().data.position * kBubinRad2Deg;
    }

    float GimbalT::bubin_head_deg() const {
        return head_motor.feedback().data.position * kBubinRad2Deg;
    }

    float GimbalT::bubin_yaw_rel_deg() const {
        return yaw_motor.feedback().data.position * kBubinRad2Deg - Config::Bubin::yaw_zero_deg;
    }

    bool GimbalT::bubin_imu_pitch_deg(float &pitch_deg) const {
        if (!sample.has_gyro || !sample.has_quat) {
            return false;
        }
        // 世界角反馈直接取 IMU 四元数解算角，所有工况均使用同一来源。
        pitch_deg = sample.pitch * kBubinRad2Deg;
        return std::isfinite(pitch_deg);
    }

    void GimbalT::bubin_log(const char *fmt, ...) {
        char buf[256];
        va_list args;
        va_start(args, fmt);
        std::vsnprintf(buf, sizeof(buf), fmt, args);
        va_end(args);
        std::printf("[bubin %7.2f] %s\n", now_s, buf);
        std::fflush(stdout);
    }

    void GimbalT::bubin_reset_bias_accum() {
        gyro_bias_sum[0] = gyro_bias_sum[1] = gyro_bias_sum[2] = 0.0f;
        gyro_bias_n = 0;
        gyro_bias_ready = false;
    }

    void GimbalT::bubin_collect_bias() {
        if (!sample.has_gyro) {
            return;
        }
        float mag2 = 0.0f;
        for (int i = 0; i < 3; ++i) {
            if (!std::isfinite(sample.gyro[i])) {
                return;
            }
            mag2 += sample.gyro[i] * sample.gyro[i];
        }
        // 颈部/头部在失能后下落或有人晃动时，不把运动角速度算进零偏
        const float limit = Config::Bubin::gyro_calib_max_rad_s;
        if (mag2 > limit * limit) {
            return;
        }
        for (int i = 0; i < 3; ++i) {
            gyro_bias_sum[i] += sample.gyro[i];
        }
        ++gyro_bias_n;
    }

    void GimbalT::bubin_finish_bias() {
        if (gyro_bias_n >= 10) {
            for (int i = 0; i < 3; ++i) {
                gyro_bias[i] = gyro_bias_sum[i] / static_cast<float>(gyro_bias_n);
            }
            bubin_log("陀螺零偏标定完成：x=%+.3f y=%+.3f z=%+.3f°/s (%d 样本)",
                      gyro_bias[0] * kBubinRad2Deg, gyro_bias[1] * kBubinRad2Deg,
                      gyro_bias[2] * kBubinRad2Deg, gyro_bias_n);
        } else {
            // 样本不足（一直在动）：保留上次零偏，避免把运动角速度写成零偏
            bubin_log("警告：陀螺零偏有效样本不足(%d)，保持上次零偏 x=%+.3f y=%+.3f z=%+.3f°/s",
                      gyro_bias_n, gyro_bias[0] * kBubinRad2Deg,
                      gyro_bias[1] * kBubinRad2Deg, gyro_bias[2] * kBubinRad2Deg);
        }
        gyro_bias_ready = true;
    }

    void GimbalT::bubin_update_world_yaw(float dt) {
        if (!yaw_world_valid || !sample.has_gyro || !sample.has_quat) {
            return;
        }
        const float wq = sample.quat[0];
        const float xq = sample.quat[1];
        const float yq = sample.quat[2];
        const float zq = sample.quat[3];
        const float gx = sample.gyro[0] - (gyro_bias_ready ? gyro_bias[0] : 0.0f);
        const float gy = sample.gyro[1] - (gyro_bias_ready ? gyro_bias[1] : 0.0f);
        const float gz = sample.gyro[2] - (gyro_bias_ready ? gyro_bias[2] : 0.0f);
        // 用四元数把机体系角速度旋到世界系，取世界竖直轴角速度（与旧 Python 版一致）
        const float r_zx = 2.0f * (xq * zq - wq * yq);
        const float r_zy = 2.0f * (yq * zq + wq * xq);
        const float r_zz = 1.0f - 2.0f * (xq * xq + yq * yq);
        const float wz = r_zx * gx + r_zy * gy + r_zz * gz;
        yaw_world_deg = yaw_rate_sensor.update(yaw_world_deg, wz, dt);
    }

    void GimbalT::bubin_update_pitch_filt(float dt) {
        using namespace Config::Bubin;
        if (!sample.has_gyro || !sample.has_quat) {
            pitch_filt_valid = false;
            pitch_rate_deg_s = 0.0f;
            return;
        }
        if (!pitch_filt_valid) {
            pitch_filt_rad = sample.pitch;
            pitch_filt_valid = true;
            pitch_rate_deg_s = 0.0f;
            pitch_rate_hist_n = 0;
            return;
        }
        if (!(dt > 0.0f)) {
            return;
        }
        // 静止时（四轮/颈部/头部/yaw都不动且角速度很小）在线校准陀螺零偏并把 pitch
        // 对齐到四元数。电机使能后的零偏和失能标定时可能差 1°/s 以上；零偏 * tau
        // 会造成头部水平目标固定偏置。用低通后的速度/角速度判断“真静止”，避免把
        // 头部慢速回平动作误当成静止，否则会反复对齐、来回抖。
        const float head_vel = head_motor.feedback().data.velocity;
        const float neck_vel = neck_motor.feedback().data.velocity;
        const float yaw_vel = yaw_motor.feedback().data.velocity;
        if (!static_lp_valid) {
            head_vel_lp = std::isfinite(head_vel) ? head_vel : 0.0f;
            neck_vel_lp = std::isfinite(neck_vel) ? neck_vel : 0.0f;
            yaw_vel_lp = std::isfinite(yaw_vel) ? yaw_vel : 0.0f;
            for (int i = 0; i < 3; ++i) gyro_lp[i] = sample.gyro[i];
            static_lp_valid = true;
        } else {
            const float alpha_lp = dt / (0.08f + dt);
            if (std::isfinite(head_vel)) head_vel_lp += alpha_lp * (head_vel - head_vel_lp);
            if (std::isfinite(neck_vel)) neck_vel_lp += alpha_lp * (neck_vel - neck_vel_lp);
            if (std::isfinite(yaw_vel)) yaw_vel_lp += alpha_lp * (yaw_vel - yaw_vel_lp);
            for (int i = 0; i < 3; ++i) gyro_lp[i] += alpha_lp * (sample.gyro[i] - gyro_lp[i]);
        }
        if (static_cooldown_s > 0.0f) {
            static_cooldown_s = std::max(0.0f, static_cooldown_s - dt);
        }
        bool wheels_still = true;
        bool firing = false;
        if (robot_set) {
            std::lock_guard lock(robot_set->bubin_mtx);
            for (int i = 0; i < 4; ++i) {
                const float v = robot_set->bubin_chassis_meas[i];
                if (!std::isfinite(v) || std::abs(v) > 0.02f) {
                    wheels_still = false;
                    break;
                }
            }
            firing = robot_set->bubin_fire || std::abs(robot_set->bubin_trigger_torque) > 0.5f;
        } else {
            wheels_still = false;
        }
        // 发射期间及结束后 2 s 对角速度做 9 拍滑动平均。积分角只供保护与诊断，
        // 不切换位置反馈源。振动引起四元数偏移时，IMU 仍用于回平。
        const float gy = sample.gyro[1] - (gyro_bias_ready ? gyro_bias[1] : 0.0f);
        const float gz = sample.gyro[2] - (gyro_bias_ready ? gyro_bias[2] : 0.0f);
        const float roll = sample.roll;
        const float pitch_rate = gy * std::cos(roll) - gz * std::sin(roll);
        const float raw_rate_deg = pitch_rate * kBubinRad2Deg;
        if (pitch_rate_hist_n == 0) {
            for (int i = 0; i < 9; ++i) pitch_rate_hist[i] = raw_rate_deg;
            pitch_rate_hist_n = 9;
            pitch_rate_hist_i = 0;
        } else {
            pitch_rate_hist[pitch_rate_hist_i] = raw_rate_deg;
            pitch_rate_hist_i = (pitch_rate_hist_i + 1) % 9;
        }
        float filtered_rate_deg = 0.0f;
        for (int i = 0; i < 9; ++i) filtered_rate_deg += pitch_rate_hist[i];
        filtered_rate_deg /= 9.0f;
        fire_quiet_s = firing ? 2.0f : std::max(0.0f, fire_quiet_s - dt);
        if (fire_quiet_s > 0.0f) {
            // 摩擦轮/拨弹持续转动时振动会让陀螺有约 0.05~0.1°/s 的慢零偏，噪声滤波滤不掉；
            // 用 4310 编码器位置差分（不用量化很粗的速度反馈）作慢参考估出零偏并扣除
            // （只用来校准陀螺零偏，姿态仍由 IMU 闭环控制）。
            // 但头部在动（换角度/推杆）时绝不能用编码器差分去改零偏：滤波器与编码器的
            // 相位差会被当成零偏，换角度时零偏可冲到几 °/s，把真实转动抵掉，外环就会
            // 过冲并慢慢来回晃。只在编码器确认头部静止一段时间后才慢校零偏，运动中冻结。
            const float pos_rad = head_motor.feedback().data.position;
            if (!fire_filter_active) {
                fire_enc_pos_rad = pos_rad;
                fire_enc_rate_deg_s = 0.f;
                // 静态零偏已经在 gyro_bias 中扣过，这里只学振动带来的附加慢零偏。
                fire_gyro_bias_deg_s = 0.f;
                fire_still_s = 0.f;
                fire_filter_active = true;
            } else if (dt > 0.f) {
                const float inst_rate =
                    (pos_rad - fire_enc_pos_rad) * kBubinRad2Deg / dt;
                fire_enc_pos_rad = pos_rad;
                fire_enc_rate_deg_s += dt / (0.25f + dt) * (inst_rate - fire_enc_rate_deg_s);
                if (std::abs(fire_enc_rate_deg_s) < 0.35f) {
                    fire_still_s += dt;
                } else {
                    fire_still_s = 0.0f;
                }
                if (fire_still_s >= 0.4f && std::abs(filtered_rate_deg) < 1.5f) {
                    const float enc_pitch_rate_deg = pitch_sign * fire_enc_rate_deg_s;
                    const float bias_sample = filtered_rate_deg - enc_pitch_rate_deg;
                    fire_gyro_bias_deg_s += dt / (1.0f + dt) * (bias_sample - fire_gyro_bias_deg_s);
                    fire_gyro_bias_deg_s = std::clamp(fire_gyro_bias_deg_s, -1.0f, 1.0f);
                }
            }
            const float corrected_rate_deg = filtered_rate_deg - fire_gyro_bias_deg_s;
            pitch_rate_deg_s = corrected_rate_deg;
            pitch_filt_rad = std::remainder(pitch_filt_rad + corrected_rate_deg * kBubinDeg2Rad * dt,
                                            2.0f * M_PIf);
            static_dwell_s = 0.0f;
            return;
        }
        fire_filter_active = false;
        fire_gyro_bias_deg_s = 0.0f;
        fire_still_s = 0.0f;
        const float gyro_lp_norm2 = gyro_lp[0] * gyro_lp[0] + gyro_lp[1] * gyro_lp[1] +
                                    gyro_lp[2] * gyro_lp[2];
        const bool still = wheels_still && std::isfinite(head_vel) &&
                           std::isfinite(neck_vel) && std::isfinite(yaw_vel) &&
                           std::abs(head_vel_lp) < 0.020f && std::abs(neck_vel_lp) < 0.020f &&
                           std::abs(yaw_vel_lp) < 0.020f && std::abs(head_vel) < 0.08f &&
                           std::abs(neck_vel) < 0.06f && std::abs(yaw_vel) < 0.04f &&
                           gyro_lp_norm2 < 0.020f * 0.020f;
        if (still && static_cooldown_s <= 0.0f) {
            static_dwell_s += dt;
            if (fire_quiet_s > 0.0f) static_dwell_s = 0.0f;
            const float alpha_bias = dt / (0.08f + dt);
            for (int i = 0; i < 3; ++i) {
                // 运动开始的瞬间原始陀螺会突变，先排除掉，防止把真实转动学成零偏
                if (std::abs(sample.gyro[i] - gyro_bias[i]) < 0.12f) {
                    gyro_bias[i] += alpha_bias * (sample.gyro[i] - gyro_bias[i]);
                }
            }
            gyro_bias_ready = true;
            if (static_dwell_s >= 0.25f) {
                const float err_target_deg =
                    pitch_target.manual ? (head_motor.feedback().data.position * kBubinRad2Deg - pitch_target.deg)
                                        : pitch_filt_rad * kBubinRad2Deg;
                float quat_gap = sample.pitch - pitch_filt_rad;
                while (quat_gap > M_PIf) quat_gap -= 2.0f * M_PIf;
                while (quat_gap < -M_PIf) quat_gap += 2.0f * M_PIf;
                const float quat_gap_deg = std::abs(quat_gap) * kBubinRad2Deg;
                // 只在头部接近当前目标、不在发射恢复窗口、且四元数与融合角一致时对正；
                // 避免发射冲击污染四元数后把 1~4° 的假误差硬切进反馈造成点头回摆。
                if (fire_quiet_s <= 0.0f && std::abs(err_target_deg) < 0.5f && quat_gap_deg < 0.5f) {
                    pitch_filt_rad = sample.pitch;
                    pitch_rate_deg_s = 0.0f;
                    static_dwell_s = 0.0f;
                    static_cooldown_s = 0.5f;
                    return;
                }
            }
        } else {
            static_dwell_s = 0.0f;
        }
        // ZYX 欧拉角：pitch_dot = gy*cos(roll) - gz*sin(roll)，机体系角速度。
        pitch_rate_deg_s = raw_rate_deg;
        const float pred = pitch_filt_rad + pitch_rate * dt;
        const float err = std::remainder(sample.pitch - pred, 2.0f * M_PIf);
        const float tau = std::max(0.1f, pitch_comp_tau_s);
        const float alpha = dt / (tau + dt);
        pitch_filt_rad = pred + alpha * err;
        // 运行中不可用异常四元数覆盖保护角，交给本拍的 IMU 无效处理。
        pitch_filt_valid = std::isfinite(pitch_filt_rad) && std::abs(err) <= 0.7f;
    }

    void GimbalT::bubin_lock(const char *reason, float trip_yaw_deg_s, float trip_limit) {
        const float world_rate = yaw_rate_sensor.filtered * kBubinRad2Deg;
        if (!std::isfinite(trip_yaw_deg_s))
            trip_yaw_deg_s = yaw_motor.feedback().data.velocity * kBubinRad2Deg;
        rearm.trip();
        neck_motor.disable();
        head_motor.disable();
        yaw_motor.disable();
        if (reason && *reason) {
            bubin_log("[锁定] %s", reason);
        }
        armed = false;
        bubin_state = BubinState::Locked;
        homing = false;
        homing_step = HomingStep::Idle;
        mode = 'A';
        neck_state = NeckState::Free;
        neutral_hold = {};
        bubin_reset_bias_accum();
        enable_deadline_s = -1.0;
        yaw_freeze_deg = 0.0f;
        yaw_target_deg = 0.0f;
        yaw_cmd_deg = 0.0f;
        yaw_loop.reset();
        yaw_world_target_deg = 0.0f;
        yaw_world_control = false;
        pitch_stick_deg.reset();
        pitch_slow = false;
        pitch_target = {};
        pitch_target_delta_pending = 0.f;
        level_dwell = {};
        neck_plan_accel = 0.f;
        neck_tff_log = head_tff_log = 0.f;
        neck_plan_deg_s = head_plan_deg_s = 0.f;
        neck_mit_vel_rad_s = head_mit_vel_rad_s = 0.f;
        head_command_kd = 0.f;
        neck_tau_est_nm = head_tau_est_nm = 0.f;
        neck_model_nm = head_model_nm = support_blend = 0.f;
        last_neck_dir = 0;
        neck_reversing = false;
        neck_key_dir = 0;
        neck_vel_deg_s = 0.0f;
        neck_integral = 0.0f;
        neck_baseline_valid = false;
        contact_since_s = -1.0;
        gravity_hold_nm = 0.0f;
        preload_nm = 0.0f;
        level_paused = false;
        neck_frozen = false;
        yaw_rate_sensor = {};
        pitch_filt_valid = false;
        pitch_rate_deg_s = 0.0f;
        static_dwell_s = 0.0f;
        static_cooldown_s = 0.0f;
        static_lp_valid = false;
        yaw_world_valid = false;
        if (robot_set) {
            std::lock_guard lock(robot_set->bubin_mtx);
            robot_set->rearm_blocked = true;
            // A later shutdown must not overwrite the cause of a latched sweep trip.
            if (robot_set->yaw_sweep.phase != BubinYaw::Sweep::aborted) {
                ++robot_set->lock_count;
                robot_set->last_lock_reason = reason && *reason ? reason : "保护停机";
                robot_set->lock_yaw_velocity_deg_s = trip_yaw_deg_s;
                robot_set->lock_yaw_trip_deg_s = trip_limit;
                robot_set->lock_yaw_world_deg_s = world_rate;
                const auto &motion = robot_set->yaw_cascade.rotor;
                robot_set->lock_yaw_pred_deg_s = trip_yaw_deg_s; // 旧版字段镜像原始反馈
                robot_set->lock_yaw_diff_deg_s = motion.diff;
                robot_set->lock_yaw_diff_valid = motion.diff_valid;
            }
            robot_set->yaw_sweep.locked();
            robot_set->yaw_cascade.reset();
            robot_set->bubin_pending_yaw_rad = 0.f;
            robot_set->yaw_tff_nm = 0;
            robot_set->yaw_target_rate_deg_s = 0;
            robot_set->bubin_yaw_world_control = false;
            robot_set->follow_rotor_rad_s = 0;
            robot_set->bubin_armed = false;
            robot_set->bubin_homing = false;
            robot_set->bubin_drive = false;
            robot_set->bubin_shoot_allowed = false;
            robot_set->bubin_fire = false;
            robot_set->bubin_fault = false;
            robot_set->bubin_fault_reason.clear();
            robot_set->gimbalT_1_yaw_reletive = yaw_freeze_deg * kBubinDeg2Rad;
        }
    }

    bool GimbalT::bubin_try_arm() {
        using namespace Config::Bubin;
        bool chassis_ok = false;
        {
            std::lock_guard lock(robot_set->bubin_mtx);
            chassis_ok = robot_set->bubin_chassis_ok;
        }
        if (!chassis_ok) {
            bubin_log("使能失败：底盘 4 个轮子反馈不全");
            return false;
        }
        if (neck_motor.offline() || head_motor.offline() || yaw_motor.offline()) {
            bubin_log("使能失败：达妙电机没有反馈 (neck=%d head=%d yaw=%d)",
                      neck_motor.offline(), head_motor.offline(), yaw_motor.offline());
            return false;
        }
        if (!sample.has_gyro || !sample.has_quat) {
            bubin_log("使能失败：IMU 无有效数据");
            return false;
        }
        const float neck_now = bubin_neck_deg();
        const float yaw_rel_now = bubin_yaw_rel_deg();
        if (neck_now < neck_min_deg || neck_now > neck_max_deg) {
            bubin_log("警告：颈部当前 %+.2f° 不在软限位 [%+.2f, %+.2f] 内，先保持当前位置",
                      neck_now, neck_min_deg, neck_max_deg);
        }
        neck_cmd_deg = neck_now;
        neck_target_deg = neck_now;
        pitch_filt_rad = sample.pitch;
        pitch_filt_valid = true;
        pitch_rate_deg_s = 0.0f;
        static_dwell_s = 0.0f;
        static_cooldown_s = 0.0f;
        static_lp_valid = false;
        mode = 'A';
        neck_state = NeckState::Free;
        neck_baseline_valid = false;
        contact_since_s = -1.0;
        gravity_hold_nm = 0.0f;
        preload_nm = 0.0f;
        level_paused = false;
        neck_integral = 0.0f;
        yaw_loop.reset();
        neck_key_dir = 0;
        neck_vel_deg_s = 0.0f;
        pitch_stick_deg.reset();
        pitch_slow = false;
        pitch_target = {};
        pitch_target_delta_pending = 0.f;
        level_dwell = {};
        neck_plan_accel = 0.f;
        neck_tff_log = head_tff_log = 0.f;
        neck_plan_deg_s = head_plan_deg_s = 0.f;
        neck_mit_vel_rad_s = head_mit_vel_rad_s = 0.f;
        head_command_kd = 0.f;
        neck_tau_est_nm = head_tau_est_nm = 0.f;
        neck_model_nm = head_model_nm = support_blend = 0.f;
        last_neck_dir = 0;
        neck_reversing = false;
        homing_step = HomingStep::Raise;
        homing = true;
        neck_frozen = false;
        yaw_freeze_deg = yaw_rel_now;
        yaw_target_deg = yaw_rel_now;
        yaw_cmd_deg = yaw_rel_now;
        yaw_rate_sensor = {};
        yaw_world_deg = sample.yaw * kBubinRad2Deg;
        yaw_world_valid = true;
        yaw_world_target_deg = yaw_world_deg;
        yaw_world_control = false;

        neck_motor.enable();
        head_motor.enable();
        yaw_motor.enable();
        enable_deadline_s = now_s + enable_timeout_s;
        bubin_log("整机就绪：已使能，开始自动归位（先抬颈部到顶位预紧，再转 yaw 到零点；"
                  "当前 yaw 相对角 %+.3f°，世界 yaw %+.3f°）",
                  yaw_rel_now, yaw_world_deg);
        return true;
    }

    Robot::Robot_set::Bubin_rc_snapshot GimbalT::bubin_read_rc() const {
        std::lock_guard lock(robot_set->bubin_mtx);
        return robot_set->bubin_rc;
    }

    void GimbalT::bubin_homing_step(float dt) {
        using namespace Config::Bubin;
        pitch_stick_deg.reset();
        yaw_world_control = false;
        if (homing_step == HomingStep::Raise) {
            if (neck_state == NeckState::Free) {
                neck_key_dir = 1;
            } else if (neck_state == NeckState::Approach) {
                neck_key_dir = 0;
            } else if (neck_state == NeckState::Hold) {
                neck_key_dir = 0;
                homing_step = HomingStep::YawZero;
                yaw_settled_s = -1;
                bubin_log("归位①完成：颈部到顶并预紧保持，开始旋转 yaw 到零点");
            } else {
                neck_key_dir = 0;
            }
        } else if (homing_step == HomingStep::YawZero) {
            neck_key_dir = 0;
            if (robot_set->yaw_sweep.enabled || robot_set->wheel_bench.enabled)
                yaw_target_deg = UserLib::Ramp::advance(yaw_target_deg, 0.f, yaw_home_speed_deg_s * dt);
            const auto feedback = yaw_motor.feedback();
            const float rel = feedback.data.position * kBubinRad2Deg - yaw_zero_deg;
            const float velocity = feedback.data.velocity * kBubinRad2Deg;
            const bool angle_ok = std::abs(rel) < yaw_home_tolerance_deg;
            const bool target_ok = std::abs(yaw_target_deg) < 0.2f;
            const bool speed_ok = std::abs(velocity) <= 5.0f;
            if (!angle_ok || !target_ok || !speed_ok) {
                yaw_settled_s = -1;
            } else if (yaw_settled_s < 0) {
                yaw_settled_s = now_s;
            } else if (now_s - yaw_settled_s >= 0.10) {
                homing_step = HomingStep::Idle;
                homing = false;
                yaw_target_deg = 0.0f;
                yaw_world_target_deg = yaw_world_deg;
                yaw_world_control = false;
                yaw_loop.reset();
                bubin_log("归位②完成：yaw 回到零点（相对 %+.3f°），归位结束", rel);
            }
        }
    }

    void GimbalT::bubin_apply_controls(float ch0, float ch1, float ch2, float ch3,
                                       int s1, int s2, float dt) {
        using namespace Config::Bubin;
        if (!armed) {
            return;
        }
        Robot::Robot_set::Bubin_tune tune{};
        {
            std::lock_guard lock(robot_set->bubin_mtx);
            tune = robot_set->bubin_tune;
        }
        if (homing) {
            bubin_homing_step(dt);
            return;
        }
        // 每拍根据开关位置产生升降方向。归位由 homing_step 单独接管。
        const bool freeze = s1 == S1_UP || s2 == S2_UP;
        const bool lower = !freeze && s2 == S2_DOWN;
        neck_key_dir = 0;
        if (neck_state == NeckState::Release && !lower) {
            neck_state = NeckState::Hold;
            preload_nm = preload_torque_nm;
        }
        if (neck_state == NeckState::Hold) {
            if (lower && mode == 'B') {
                pitch_target = {};
                pitch_target_delta_pending = 0.f;
                yaw_target_deg = 0.f;
            }
            mode = lower ? 'A' : 'B';
        }
        const bool cancel = neck_state == NeckState::Approach && (freeze || lower);
        if (cancel || (neck_state == NeckState::Free && freeze && !neck_frozen)) {
            neck_state = NeckState::Free;
            neck_cmd_deg = neck_target_deg = bubin_neck_deg();
            neck_integral = neck_vel_deg_s = 0.f;
            neck_baseline_valid = false;
            contact_since_s = -1.;
        }
        neck_frozen = freeze && neck_state == NeckState::Free;
        if (neck_state == NeckState::Free && !freeze) {
            if (s2 == S2_MIDDLE) neck_key_dir = 1;
            else if (lower && neck_cmd_deg > neck_min_deg + BubinPitch::bottom_margin_deg)
                neck_key_dir = -1;
        }

        const bool is_mode_b_ready = (mode == 'B' && neck_state == NeckState::Hold);
        pitch_slow = s1 == S1_UP || fire_quiet_s > 0.f;
        pitch_stick_deg.reset();
        if (is_mode_b_ready && s2 != S2_UP) {
            // 老步兵 ch1 直接决定俯仰角，抬头对应新车编码器负方向。
            pitch_stick_deg = pitch_sign * rc_axis(ch1) * GIMBAL_PITCH_SENSITIVITY * kBubinRad2Deg;
        }

        // 专用整定和单轮台架保留原来的 5 ms 控制链。
        if (!robot_set->yaw_sweep.enabled && !robot_set->wheel_bench.enabled) return;
        yaw_world_control = is_mode_b_ready;
        if (is_mode_b_ready) {
            if (!yaw_loop.world) {
                yaw_world_target_deg = yaw_world_deg;
                yaw_loop.reset(true);
            }
            const float request = s2 == S2_UP ? 0.0f :
                tune.yaw_ch0_sign * bubin_bench_axis(ch0) * tune.yaw_speed_deg_s;
            yaw_world_target_deg = yaw_loop.advance(yaw_world_target_deg, request,
                                                    tune.yaw_accel_deg_s2, dt);
        }
    }

    // Same owner as Pitch. The four intermediate ticks do not advance the
    // neck state machine, the Pitch filters, or the legacy bench controllers.
    void GimbalT::bubin_yaw_only(float dt) {
        using namespace Config::Bubin;
        if (!armed || robot_set->yaw_sweep.enabled || robot_set->wheel_bench.enabled) return;
        sample = imu.snapshot(imu_timeout_s);
        const auto rc = bubin_read_rc();
        if (!sample.has_gyro || !sample.has_quat || !rc.fresh(bubin_steady_ms(), rc_timeout_ms)) return;
        bubin_update_world_yaw(dt);
        bubin_yaw_tick(dt);
    }

    void GimbalT::bubin_yaw_tick(float dt) {
        using namespace Config::Bubin;
        if (enable_deadline_s >= 0) return;
        const auto fb = yaw_motor.feedback();
        const float rel = fb.data.position * kBubinRad2Deg - yaw_zero_deg;
        const bool world = mode == 'B' && neck_state == NeckState::Hold && !homing && yaw_world_valid;
        const bool zeroing = homing && homing_step == HomingStep::YawZero;
        {
            std::lock_guard lock(robot_set->bubin_mtx);
            // 拨杆、当前杆量和待处理的增量必须来自同一次加锁的快照。
            const auto &rc = robot_set->bubin_rc;
            const float delta_rad = robot_set->bubin_pending_yaw_rad;
            robot_set->bubin_pending_yaw_rad = 0.f;
            if (robot_set->bubin_fault || !rc.fresh(bubin_steady_ms(), rc_timeout_ms)) return;
            const auto &tune = robot_set->bubin_tune;
            auto &c = robot_set->yaw_cascade;
            if (world != yaw_world_control) {
                if (!world) yaw_cmd_deg = rel;
                yaw_loop.reset(world);
                c.reset();
                pitch_target_delta_pending = 0;
                yaw_world_control = world;
            }
            c.rotor.observe(fb.received, rel);
            if (world) {
                const bool neutral = rc.s1 == S1_MIDDLE && std::abs(rc.ch1) <= rc_deadband &&
                    std::abs(rc.ch2) <= rc_deadband && std::abs(rc.ch3) <= rc_deadband;
                bool still = robot_set->bubin_chassis_ok &&
                    std::abs(fb.data.velocity) < 4 * kBubinDeg2Rad && std::abs(rel) < 2.f;
                for (float speed : robot_set->bubin_chassis_meas)
                    still = still && std::abs(speed) < .035f;
                c.step(tune, BubinYaw::Cascade::Clock::now(), {
                    yaw_world_deg, yaw_rate_sensor.filtered, rc_axis(rc.ch0), dt,
                    rc.s2 == S2_UP, rc.s2 == S2_MIDDLE, neutral, still,
                    tune.yaw_ch0_sign * delta_rad * kBubinRad2Deg});
                yaw_world_target_deg = c.goal;
                if (c.phase == c.cancelled || c.phase == c.manual) pitch_target_delta_pending = 0;
                pitch_target_delta_pending += c.head_pitch_delta;
                c.head_pitch_delta = 0;
            } else {
                const float speed = zeroing ? yaw_home_speed_deg_s : yaw_rel_speed_deg_s;
                const float step = speed * dt;
                if (!homing) yaw_target_deg = 0;
                else if (zeroing)
                    yaw_target_deg = UserLib::Ramp::advance(yaw_target_deg, 0.f, step);
                yaw_cmd_deg = UserLib::Ramp::advance(yaw_cmd_deg, yaw_target_deg, step);
                const float limit = std::min({zeroing ? yaw_home_limit_nm : tune.yaw_rel_limit_nm,
                                              tune.yaw_max_torque_nm, tune.yaw_tau_limit});
                if (zeroing) {
                    // 归零用多圈相对角 PD，零速阻尼由 ID7 的 MIT Kd 提供。
                    c.clear_pid();
                    c.output_limit = limit;
                    c.error = yaw_cmd_deg - rel;
                    const float pd = tune.yaw_rel_kp * (c.error * BubinYaw::rad)
                                     - tune.yaw_rel_damp * fb.data.velocity;
                    c.torque = std::clamp(pd, -limit, limit);
                    c.saturated = std::abs(pd) >= limit;
                } else {
                    c.control(tune, yaw_cmd_deg - rel, fb.data.velocity, dt,
                              std::min(yaw_rel_speed_deg_s, tune.yaw_rate_limit), limit);
                }
            }
            yaw_loop.rate = c.rate;
            yaw_loop.error_deg = c.error;
            yaw_loop.integral = c.integral;
            yaw_loop.tff = c.torque;
            yaw_loop.rate_ff_nm = 0;
            robot_set->gimbalT_1_yaw_reletive = fb.data.position - yaw_zero_deg * kBubinDeg2Rad;
            robot_set->follow_rotor_rad_s = fb.data.velocity;
            robot_set->yaw_target_rate_deg_s = c.rate;
            robot_set->bubin_yaw_world_control = world;
        }
        if (zeroing)
            yaw_motor.set_pos_vel(0.f, 0.f, yaw_loop.tff, yaw_motor_kd);
        else
            yaw_motor.set_mit_torque(yaw_loop.tff);
    }

    void BubinPitch::Target::update(bool enabled, float measured, std::optional<float> stick_deg,
                                   float speed, float step, float dt) {
        using namespace Config::Bubin;
        if (manual != enabled) {
            manual = centering = enabled;
            linked = false;
            deg = measured;
            integral_deg_s = 0.f;
        }
        rate = 0.f;
        if (!enabled) {
            deg = measured;
            return;
        }
        const bool deflected = stick_deg && *stick_deg != 0.f && speed > 0.f;
        if (centering && (deflected || step != 0.f)) {
            centering = false;
            deg = measured;
        }
        if (centering) {
            deg = UserLib::Ramp::advance(deg, head_zero_deg, head_filtered_speed_deg_s * std::min(dt, .010f));
            centering = deg != head_zero_deg;
        } else if (step != 0.f) {
            // 居中时保留 YMOVE 的相对目标，下一次拨杆再接管。
            deg += step;
            linked = true;
        } else if (stick_deg && (!linked || deflected) && speed > 0.f && dt > 0.f) {
            linked = false;
            const float goal = std::clamp(head_zero_deg + *stick_deg, head_min_deg, head_max_deg);
            // 反打时撤销原方向的超前量。松杆时从上一目标按限速回平，避免目标跳变。
            if (deflected && (goal - deg) * (deg - measured) < 0.f)
                deg = std::clamp(measured, std::min(deg, goal), std::max(deg, goal));
            rate = std::clamp((goal - deg) / dt, -speed, speed);
            deg = UserLib::Ramp::advance(deg, goal, speed * dt);
        }
        deg = std::clamp(deg, head_min_deg, head_max_deg);
        if ((std::min(deg, measured) <= head_min_deg && rate < 0.f) ||
            (std::max(deg, measured) >= head_max_deg && rate > 0.f))
            rate = 0.f;
    }

    void GimbalT::bubin_demo_tick(float dt) {
        using namespace Config::Bubin;
        Robot::Robot_set::Bubin_tune tune{};
        {
            std::lock_guard lock(robot_set->bubin_mtx);
            tune = robot_set->bubin_tune;
        }
        // 使能确认
        if (enable_deadline_s >= 0.0) {
            const bool all_ready = !neck_motor.offline() && neck_motor.status() == 1 &&
                                   !head_motor.offline() && head_motor.status() == 1 &&
                                   !yaw_motor.offline() && yaw_motor.status() == 1;
            if (all_ready) {
                enable_deadline_s = -1.0;
                bubin_log("电机已使能");
            } else if (now_s > enable_deadline_s) {
                bubin_lock("使能超时：电机没有进入使能状态");
                return;
            }
        }
        const auto neck_fb = neck_motor.feedback();
        const auto head_fb = head_motor.feedback();
        if (neck_motor.offline() || !std::isfinite(neck_fb.data.torque)) {
            bubin_lock("颈部4340 反馈超时或无效");
            return;
        }
        if (head_motor.offline() || !std::isfinite(head_fb.data.torque)) {
            bubin_lock("头部4310 反馈超时或无效");
            return;
        }

        const float neck_actual = neck_fb.data.position * kBubinRad2Deg;
        const float neck_vel_deg = neck_fb.data.velocity * kBubinRad2Deg;
        const float head_now = head_fb.data.position * kBubinRad2Deg;
        if (!std::isfinite(neck_actual) || !std::isfinite(neck_vel_deg) ||
            !std::isfinite(head_now) || !std::isfinite(head_fb.data.velocity) ||
            !std::isfinite(dt) || dt <= 0.f) {
            bubin_lock("Pitch 位置、速度或周期无效");
            return;
        }

        float pitch_now = 0.0f;
        // 互补滤波角用于回平确认，不参与 B 模式位置控制。
        const float pitch_guard = pitch_filt_rad * kBubinRad2Deg;
        if (!bubin_imu_pitch_deg(pitch_now) || !pitch_filt_valid ||
            !std::isfinite(pitch_guard) || !std::isfinite(pitch_rate_deg_s)) {
            bubin_lock("IMU Pitch 姿态无效");
            return;
        }
        // 大 Pitch 接触确认和升降沿用原有的反馈新鲜度条件。
        const auto now = std::chrono::steady_clock::now();
        const auto oldest = std::min({neck_fb.received, head_fb.received,
            now - std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                std::chrono::duration<float>(sample.age_s))});
        const float age = std::chrono::duration<float>(now - oldest).count();
        const bool stale = dt > .010f || age > .015f;
        const bool level_ok = !stale &&
                              std::abs(pitch_now) <= pitch_level_tol_deg &&
                              std::abs(pitch_guard) <= pitch_level_tol_deg;
        const bool returning = mode == 'A' && neck_state == NeckState::Hold;
        const bool still_level = level_ok && std::abs(pitch_rate_deg_s) <= 5.f;
        const bool settled = level_dwell.elapsed(
            returning && still_level, now_s, pitch_settle_s);
        if (returning) level_paused = !settled;
        else if (mode == 'B') level_paused = false;

        const bool was_approaching = neck_state == NeckState::Approach;
        const float neck_speed = std::clamp(tune.neck_speed_deg_s, 0.f, neck_speed_deg_s);
        const float accel = std::clamp(tune.neck_accel_deg_s2, 0.f, neck_accel_deg_s2);
        const bool can_move = level_ok && neck_speed > 0.f && accel > 0.f;
        const float previous_plan = neck_plan_deg_s;
        // 仅在连续上升和接近期间保留滤波历史。速度增大时少推，回落时补偿。
        const bool rising = neck_state == NeckState::Free && neck_key_dir > 0;
        if (!can_move || (!rising && !was_approaching) || (rising && last_neck_dir <= 0))
            neck_rise_vel_lp = neck_vel_deg;
        neck_rise_vel_lp += dt / (.015f + dt) * (neck_vel_deg - neck_rise_vel_lp);
        // 在低加速度档和默认档之间插值。加速度越低，越早减速并加强速度变化补偿。
        const float blend = std::clamp((accel - 450.f) / (neck_accel_deg_s2 - 450.f), 0.f, 1.f);
        const float brake = std::min(accel * .4f, std::lerp(135.f, 500.f, blend));
        const float correction = (2.f - blend) * (neck_rise_vel_lp - neck_vel_deg);
        const auto lead_cap = [&] {
            return std::max(0.f, neck_actual + BubinPitch::rise_lead_deg - neck_cmd_deg) / dt;
        };
        float approach_plan = 0.f;
        if (neck_state == NeckState::Free) {
            const bool up = neck_key_dir > 0;
            const float bottom = neck_min_deg + BubinPitch::bottom_margin_deg;
            const float closing = neck_vel_deg * neck_key_dir;
            if (neck_key_dir && last_neck_dir != neck_key_dir &&
                (last_neck_dir || closing < -4.f)) {
                neck_cmd_deg = neck_actual;
                neck_vel_deg_s = neck_integral = 0.f;
                neck_reversing = true;
            }
            // 重新起步不继承静止保持时的积分。
            if (neck_key_dir && !last_neck_dir) neck_integral = 0.f;
            last_neck_dir = neck_key_dir;
            if (closing >= -4.f) neck_reversing = false;
            level_paused = neck_key_dir && !level_ok;
            const float vmax = neck_actual < neck_min_deg ? std::min(neck_speed, neck_recovery_deg_s) : neck_speed;
            const float request_vel = can_move && !neck_reversing ? neck_key_dir * vmax : 0.f;
            if (request_vel > 0.f) {
                const float goal = BubinPitch::rise_speed(neck_cmd_deg, neck_actual, neck_vel_deg,
                    correction, neck_slow_zone_deg, neck_approach_deg_s, brake, vmax);
                neck_vel_deg_s += std::clamp(goal - neck_vel_deg_s, -accel * dt, accel * dt);
                neck_vel_deg_s = std::min(neck_vel_deg_s, lead_cap());
            } else {
                neck_vel_deg_s = BubinPitch::ramp_speed(neck_vel_deg_s, request_vel,
                                                        neck_cmd_deg - bottom, 0.f, accel, dt);
            }
            if (neck_vel_deg_s < 0.f && neck_actual <= neck_min_deg) neck_vel_deg_s = 0.f;
            // 用候选位置判断切段，切入当拍只在 Approach 推进一次。
            const float step = neck_vel_deg_s * dt;
            if (up && can_move && !neck_reversing && neck_cmd_deg + step >= neck_slow_zone_deg - .05f &&
                neck_actual >= neck_slow_zone_deg - 2.f && std::abs(neck_vel_deg) <= neck_approach_entry_deg_s) {
                neck_state = NeckState::Approach;
                neck_baseline_valid = false;
                neck_key_dir = last_neck_dir = 0;
                neck_target_deg = neck_max_deg;
                contact_since_s = -1.;
                bubin_log("进入低速接近，目标顶位 %+.2f°", neck_max_deg);
            } else {
                const float next = BubinPitch::travel(neck_cmd_deg, step, bottom, neck_slow_zone_deg);
                if (next == neck_cmd_deg) neck_vel_deg_s = 0.f;
                neck_target_deg = neck_cmd_deg = next;
            }
        }

        if (neck_state == NeckState::Approach) {
            level_paused = !level_ok;
            const float fb_tau = neck_fb.data.torque;
            // 进入接近段后，在接触窗口前采集未接触时的力矩基准。
            if (level_ok && neck_actual < contact_window_low_deg &&
                neck_vel_deg > contact_vel_deg_s && neck_vel_deg <= neck_approach_entry_deg_s &&
                fb_tau > .8f && fb_tau <= tune.neck_default_gravity_nm + contact_torque_margin_nm) {
                if (!neck_baseline_valid) neck_baseline_torque = fb_tau;
                else neck_baseline_torque += .1f * (fb_tau - neck_baseline_torque);
                neck_baseline_valid = true;
            }
            if (neck_actual >= contact_window_low_deg && !neck_baseline_valid) {
                // 起点已经在接触窗口内/上方（例如锁机后重新武装、从顶位附近再次接近）：
                // 不能拿当前可能处于接触/预紧状态的力矩当重力基准，否则 Hold 力矩不足会下滑。
                if (neck_last_gravity_valid && neck_last_gravity_nm > 0.8f) {
                    neck_baseline_torque = neck_last_gravity_nm;
                } else {
                    neck_baseline_torque = tune.neck_default_gravity_nm;
                }
                neck_baseline_valid = true;
                gravity_hold_nm = neck_baseline_torque;
                bubin_log("接近起点已在接触窗口附近：使用重力基准 %+.2f N·m",
                          neck_baseline_torque);
            }
            const float base = neck_baseline_torque;
            const bool in_window = neck_actual >= contact_window_low_deg &&
                                   neck_actual <= contact_window_high_deg;
            const bool touching = in_window && level_ok &&
                                  std::abs(neck_vel_deg) < contact_vel_deg_s &&
                                  fb_tau > base + contact_torque_margin_nm;
            if (touching) {
                if (contact_since_s < 0.0) {
                    contact_since_s = now_s;
                }
                if (now_s - contact_since_s >= contact_confirm_s) {
                    neck_state = NeckState::Hold;
                    contact_angle_deg = neck_actual;
                    gravity_hold_nm = std::clamp(
                        base, 0.8f, std::max(0.8f, tune.neck_default_gravity_nm + 1.5f));
                    if (base >= 0.8f) {
                        neck_last_gravity_nm = base;
                        neck_last_gravity_valid = true;
                    }
                    preload_nm = preload_torque_nm;
                    neck_integral = 0.0f;
                    mode = 'B';
                    contact_since_s = -1.0;
                    neck_cmd_deg = neck_actual;
                    level_paused = false;
                    bubin_log("检测到限位接触 @ %+.2f°（基准力矩 %+.2f N·m）："
                              "切到力矩预紧保持（重力 %+.2f + 预紧 %.2f N·m），进入模式B",
                              neck_actual, base, base, preload_nm);
                }
            } else {
                contact_since_s = -1.0;
                if (can_move && neck_cmd_deg < neck_approach_target_deg) {
                    constexpr float taper_deg = 2.f;
                    constexpr float tip = BubinPitch::approach_final_deg_s;
                    const float remaining = neck_max_deg - std::max(neck_cmd_deg, neck_actual);
                    const float goal = std::min(neck_speed, tip + (neck_approach_deg_s - tip) *
                        std::clamp(remaining / taper_deg, 0.f, 1.f));
                    // 入段当拍沿用 Free 已算出的速度，后续每拍只更新一次。
                    const float planned = was_approaching ? previous_plan +
                        std::clamp(goal + correction - previous_plan, -accel * dt, accel * dt)
                        : neck_vel_deg_s;
                    approach_plan = std::clamp(planned, 0.f,
                        std::min({neck_speed, neck_approach_deg_s, lead_cap()}));
                    neck_cmd_deg = std::min(neck_approach_target_deg, neck_cmd_deg + approach_plan * dt);
                }
            }
        } else if (neck_state == NeckState::Hold) {
            neck_cmd_deg = contact_angle_deg;
            if (settled) {
                neck_state = NeckState::Release;
                release_start_s = now_s;
                release_from_preload = preload_nm;
                bubin_log("头部已稳定回平，开始卸预紧");
            }
        } else if (neck_state == NeckState::Release) {
            const float elapsed = static_cast<float>(now_s - release_start_s);
            const float ratio = std::clamp(1.0f - elapsed / release_time_s, 0.0f, 1.0f);
            preload_nm = release_from_preload * ratio;
            if (!level_ok || (elapsed >= release_time_s && !still_level)) {
                neck_state = NeckState::Hold;
                preload_nm = preload_torque_nm;
                level_paused = true;
                bubin_log("卸预紧时偏离水平，重新等待回平");
            } else if (elapsed >= release_time_s) {
                preload_nm = 0.0f;
                neck_state = NeckState::Free;
                mode = 'A';
                neck_cmd_deg = neck_actual;
                neck_target_deg = neck_actual;
                neck_vel_deg_s = 0.0f;
                neck_key_dir = 0;
                // 从实测保持力矩渐变到模型，积分只负责残差，避免重力项重复叠加。
                support_blend = 1.f;
                neck_integral = 0.f;
                bubin_log("预紧已卸除，回模式A（位置保持）");
            }
        }

        // 反馈过期时撤掉超前位置和积分，保留重力与预紧。
        if (stale && (neck_state == NeckState::Free || neck_state == NeckState::Approach)) {
            neck_target_deg = neck_cmd_deg = neck_actual;
            neck_integral = 0.f;
        }
        const bool approaching = neck_state == NeckState::Approach;
        if (was_approaching || approaching) neck_vel_deg_s = approach_plan;
        neck_plan_deg_s = neck_vel_deg_s;
        neck_plan_accel = (neck_plan_deg_s - previous_plan) / dt;
        // DM4340 的 MIT 位置和速度目标恒为 0，驱动器 Kd 只提供阻尼。
        BubinPitch::MitCommand neck_out;
        if (neck_state == NeckState::Hold || neck_state == NeckState::Release) {
            neck_model_nm = gravity_hold_nm + preload_nm;
            neck_integral = 0.f;
            neck_out = BubinPitch::mit_command(0.f, neck_fb.data.velocity, neck_motor.kd_,
                neck_model_nm, tune.neck_max_torque_nm, neck_integral, 0.f);
        } else {
            const float err = (neck_cmd_deg - neck_actual) * kBubinDeg2Rad;
            const float gravity = tune.neck_gravity_scale * BubinPitch::neck_gravity(neck_fb.data.position);
            neck_model_nm = gravity + support_blend * (gravity_hold_nm - gravity);
            support_blend = std::max(0.f, support_blend - dt / .15f);
            const bool low = neck_actual <= neck_min_deg;
            if (low) neck_integral = std::max(0.f, neck_integral);
            const bool probing = approaching && neck_baseline_valid &&
                (neck_actual >= neck_max_deg || (neck_actual >= contact_window_low_deg && approach_plan == 0.f));
            const float limit = probing ? std::min(tune.neck_max_torque_nm,
                neck_baseline_torque + contact_torque_margin_nm + contact_cap_margin_nm)
                : tune.neck_max_torque_nm;
            // 巡航跟踪误差随速度产生，避免把它积累成端点持续推力。
            // 顶位附近启动时目标可能先到上界。确认接触前仍允许 PI 在限矩内建立预紧。
            const bool freeze_i = stale || std::abs(neck_plan_deg_s) > neck_approach_deg_s ||
                                  (low && err < 0.f) || (approaching && (!can_move || contact_since_s >= 0.));
            neck_out = BubinPitch::mit_command(0.f, neck_fb.data.velocity, neck_motor.kd_,
                neck_model_nm + tune.neck_pos_kp * err, limit, neck_integral,
                freeze_i ? 0.f : tune.neck_ki * err * dt, low);
        }

        // A 模式回平并跟随实测颈速，B 模式只跟踪 4310 编码器目标。
        const bool manual = mode == 'B' && neck_state == NeckState::Hold && !homing;
        const float kd_max = head_motor.ranges_.kd_max;
        const auto kd_raw = Hardware::DMProtocol::to_uint(tune.head_motor_kd, 0.f, kd_max, 12);
        const float head_kd = Hardware::DMProtocol::to_float(kd_raw, 0.f, kd_max, 12);
        const float jog = head_kd > 0.f ? tune.head_jog_speed_deg_s : 0.f;
        const float step = head_kd > 0.f ? pitch_sign * pitch_target_delta_pending : 0.f;
        pitch_target_delta_pending = 0.f;
        pitch_target.update(manual, head_now, pitch_stick_deg,
                            pitch_slow ? std::min(jog, head_filtered_speed_deg_s) : jog, step, dt);
        const float error = manual ? pitch_target.deg - head_now : -pitch_sign * pitch_now;
        auto &i = pitch_target.integral_deg_s;
        const bool hold = !pitch_target.centering && pitch_target.rate == 0.f && step == 0.f && head_kd > 0.f &&
                          head_kd == head_command_kd &&
                          tune.head_pos_kp > 0.f && tune.head_pos_ki > 0.f && std::abs(error) <= 4.f;
        if (!hold || i * error < 0.f) i = 0.f;
        const float feedback = tune.head_pos_kp * error + i;
        const float desired = manual ? head_velocity_ff * pitch_target.rate + feedback
            : tune.neck_head_ff * neck_vel_deg + std::clamp(feedback, -50.f, 50.f);
        const float speed = manual && tune.head_jog_speed_deg_s > 0.f ?
            tune.head_jog_speed_deg_s : head_jog_speed_deg_s;
        const float max_speed = pitch_slow ? std::min(speed, head_filtered_speed_deg_s) : speed;
        head_plan_deg_s = head_kd > 0.f ? std::clamp(desired, -max_speed, max_speed) : 0.f;
        const float measured = head_fb.data.velocity * kBubinRad2Deg;
        const bool still = manual ? std::abs(measured) <= 5.f :
            std::abs(pitch_rate_deg_s) <= 5.f && std::abs(neck_vel_deg) <= 5.f &&
            std::abs(neck_vel_deg - measured) <= 5.f;
        if (hold && still && std::abs(desired) < max_speed && (manual || std::abs(feedback) < 50.f))
            i = std::clamp(i + tune.head_pos_ki * error * dt, -head_pos_i_max_deg_s, head_pos_i_max_deg_s);

        head_model_nm = tune.head_gravity_scale * BubinPitch::head_gravity(neck_fb.data.position);
        // 到界只允许向内修正，保持重力补偿和驱动器阻尼连续。
        if (manual && (head_now <= head_min_deg || head_now >= head_max_deg)) {
            const float inward = head_now <= head_min_deg ? 1.f : -1.f;
            if (inward * i < 0.f) i = 0.f;
            if (inward * head_plan_deg_s < 0.f) head_plan_deg_s = 0.f;
        }
        neck_tff_log = neck_out.tff;
        head_tff_log = head_model_nm;
        neck_mit_vel_rad_s = neck_out.velocity;
        head_mit_vel_rad_s = head_plan_deg_s * kBubinDeg2Rad;
        head_command_kd = head_kd;
        neck_tau_est_nm = neck_out.estimated;
        head_tau_est_nm = head_tff_log + head_kd * (head_mit_vel_rad_s - head_fb.data.velocity);
        if (!std::isfinite(neck_tau_est_nm) || !std::isfinite(head_tau_est_nm)) {
            bubin_lock("Pitch 合成力矩无效");
            return;
        }
        neck_motor.set_pos_vel(0.f, neck_mit_vel_rad_s, neck_tff_log);
        head_motor.set_pos_vel(0.f, head_mit_vel_rad_s, head_tff_log, head_command_kd);

        if (!robot_set->yaw_sweep.enabled && !robot_set->wheel_bench.enabled) return;
        const auto yaw_fb = yaw_motor.feedback();
        const float actual_rel = yaw_fb.data.position * kBubinRad2Deg - yaw_zero_deg;
        const bool world = yaw_world_control && mode == 'B' && neck_state == NeckState::Hold &&
                           !homing && yaw_world_valid;
        yaw_world_control = world;
        if (robot_set->yaw_sweep.enabled) {
            const char *failed = nullptr;
            {
                std::lock_guard lock(robot_set->bubin_mtx);
                const auto &sweep = robot_set->yaw_sweep;
                if (sweep.active()) {
                    if (sweep.cancel) failed = sweep.cancel;
                    else if (!world) failed = "ID7 整定世界环退出";
                    else if (robot_set->bubin_fault) failed = "ID7 整定期间整机故障";
                }
                if (sweep.phase == BubinYaw::Sweep::running) {
                    sweep.override_gains(tune);
                    yaw_world_target_deg = sweep.target;
                    yaw_loop.rate = sweep.rate;
                }
            }
            if (failed) {
                bubin_lock(failed);
                return;
            }
        }
        if (!world) {
            if (yaw_loop.world) {
                // 退出世界环时从实测位置接管，避免跳回旧的相对角指令。
                yaw_cmd_deg = actual_rel;
                yaw_loop.reset();
            }
            if (!homing) yaw_target_deg = 0;
            const bool zeroing = homing && homing_step == HomingStep::YawZero;
            const float speed = zeroing ? yaw_home_speed_deg_s : yaw_rel_speed_deg_s;
            yaw_cmd_deg = UserLib::Ramp::advance(yaw_cmd_deg, yaw_target_deg, speed * std::min(dt, 0.010f));
            // 旧台架控制器内部还会限矩，仅覆盖这一拍的本地参数副本。
            if (zeroing) tune.yaw_rel_limit_nm = std::min(yaw_home_limit_nm, tune.yaw_tau_limit);
        }
        const float yaw_tff = yaw_loop.step(tune, world,
            world ? yaw_world_target_deg : yaw_cmd_deg,
            world ? yaw_world_deg : actual_rel,
            world ? yaw_rate_sensor.filtered : yaw_fb.data.velocity, dt);
        if (!std::isfinite(yaw_tff)) {
            bubin_lock("ID7 yaw 控制值无效");
            return;
        }
        yaw_motor.set_pos_vel(0.0f, 0.0f, yaw_tff);
    }

    void GimbalT::bubin_publish_telemetry() {
        const auto rc = bubin_read_rc();
        const bool rc_ok = rc.fresh(bubin_steady_ms(), Config::Bubin::rc_timeout_ms);
        const auto nfb = neck_motor.feedback();
        const auto hfb = head_motor.feedback();
        float pitch_deg = 0.f;
        const bool iok = bubin_imu_pitch_deg(pitch_deg);
        const auto yfb = yaw_motor.feedback();
        const float pitch_filt_deg =
            (pitch_filt_valid ? pitch_filt_rad : sample.pitch) * kBubinRad2Deg;
        const float pitch_rate_deg = pitch_filt_valid ? pitch_rate_deg_s : 0.0f;
        const float roll_deg = sample.roll * kBubinRad2Deg;
        const float imu_yaw_deg = sample.yaw * kBubinRad2Deg;
        {
            std::lock_guard lock(robot_set->bubin_mtx);
            robot_set->bubin_state = static_cast<int>(bubin_state);
            robot_set->bubin_neck_state = static_cast<int>(neck_state);
            robot_set->bubin_homing_step = static_cast<int>(homing_step);
            robot_set->bubin_mode = mode;
            robot_set->bubin_rc_ok = rc_ok;
            robot_set->bubin_rc_ch[0] = static_cast<float>(rc.ch0);
            robot_set->bubin_rc_ch[1] = static_cast<float>(rc.ch1);
            robot_set->bubin_rc_ch[2] = static_cast<float>(rc.ch2);
            robot_set->bubin_rc_ch[3] = static_cast<float>(rc.ch3);
            robot_set->bubin_rc_ch[4] = static_cast<float>(rc.ch4);
            robot_set->bubin_rc_s1 = rc.s1;
            robot_set->bubin_rc_s2 = rc.s2;
            robot_set->bubin_neck_actual_deg = nfb.data.position * kBubinRad2Deg;
            robot_set->bubin_neck_target_deg = neck_target_deg;
            robot_set->bubin_neck_cmd_deg = neck_cmd_deg;
            robot_set->bubin_neck_torque = nfb.data.torque;
            robot_set->bubin_neck_status = nfb.raw.status;
            robot_set->bubin_head_actual_deg = hfb.data.position * kBubinRad2Deg;
            robot_set->bubin_head_target_deg = pitch_target.deg;
            // 旧版世界角列只作显示，依据当前姿态估算，不能送回控制器。
            robot_set->pitch_target_deg = pitch_target.manual ? pitch_deg + Config::Bubin::pitch_sign *
                (pitch_target.deg - robot_set->bubin_head_actual_deg) : 0.f;
            robot_set->bubin_head_cmd_deg = robot_set->bubin_head_target_deg;
            robot_set->bubin_head_torque = hfb.data.torque;
            robot_set->neck_plan_deg_s = neck_plan_deg_s;
            robot_set->head_plan_deg_s = head_plan_deg_s;
            robot_set->pitch_plan_deg_s = pitch_target.rate;
            robot_set->head_mit_vel_deg_s = head_mit_vel_rad_s * kBubinRad2Deg;
            robot_set->neck_velocity_deg_s = nfb.data.velocity * kBubinRad2Deg;
            robot_set->head_velocity_deg_s = hfb.data.velocity * kBubinRad2Deg;
            robot_set->neck_tff_nm = neck_tff_log;
            robot_set->head_tff_nm = head_tff_log;
            robot_set->neck_tau_est_nm = neck_tau_est_nm;
            robot_set->head_tau_est_nm = head_tau_est_nm;
            robot_set->bubin_head_status = hfb.raw.status;
            robot_set->bubin_yaw_actual_deg = yfb.data.position * kBubinRad2Deg;
            robot_set->bubin_yaw_rel_deg = robot_set->bubin_yaw_actual_deg - Config::Bubin::yaw_zero_deg;
            robot_set->bubin_yaw_target_deg = yaw_target_deg;
            robot_set->bubin_yaw_cmd_deg = yaw_cmd_deg;
            robot_set->bubin_yaw_torque = yfb.data.torque;
            robot_set->bubin_yaw_status = yfb.raw.status;
            robot_set->bubin_yaw_world_deg = yaw_world_deg;
            robot_set->bubin_yaw_world_target_deg = yaw_world_target_deg;
            robot_set->bubin_yaw_world_control = yaw_world_control;
            robot_set->yaw_velocity_deg_s = yfb.data.velocity * kBubinRad2Deg;
            robot_set->yaw_world_rate_deg_s = yaw_rate_sensor.filtered * kBubinRad2Deg;
            robot_set->yaw_target_rate_deg_s = yaw_loop.rate;
            robot_set->yaw_error_deg = yaw_loop.error_deg;
            robot_set->yaw_tff_nm = yaw_loop.tff;
            robot_set->yaw_integral_nm = yaw_loop.integral;
            robot_set->yaw_rate_ff_nm = yaw_loop.rate_ff_nm;
            robot_set->yaw_world_raw_deg_s = yaw_rate_sensor.raw * kBubinRad2Deg;
            robot_set->rearm_blocked = rearm.blocked;
            robot_set->bubin_imu_ok = iok;
            robot_set->bubin_imu_pitch_deg = iok ? pitch_deg : 0.0f;
            robot_set->bubin_imu_pitch_filt_deg = iok ? pitch_filt_deg : 0.0f;
            robot_set->bubin_imu_pitch_rate_deg_s = iok ? pitch_rate_deg : 0.0f;
            robot_set->bubin_imu_roll_deg = iok ? roll_deg : 0.0f;
            robot_set->bubin_imu_yaw_deg = iok ? imu_yaw_deg : 0.0f;
            robot_set->bubin_gravity_hold_nm = gravity_hold_nm;
            robot_set->bubin_preload_nm = preload_nm;
            robot_set->bubin_neck_frozen = neck_frozen;
            robot_set->bubin_level_paused = level_paused;
        }
    }

    void GimbalT::bubin_publish_shared() {
        const auto rc = bubin_read_rc();
        const bool rc_ok = rc.fresh(bubin_steady_ms(), Config::Bubin::rc_timeout_ms);
        const bool normal = !robot_set->yaw_sweep.enabled;
        const bool drive = normal && rc_ok && rc.s2 != S2_UP &&
                           bubin_state == BubinState::Drive && armed && !homing;
        const bool shoot_allowed = normal && armed && !homing && rc_ok;
        const bool fire = shoot_allowed && rc.s1 == S1_UP;
        const auto yaw_sample = yaw_motor.feedback();
        const float rel_rad = yaw_sample.data.position - Config::Bubin::yaw_zero_deg * kBubinDeg2Rad;
        {
            std::lock_guard lock(robot_set->bubin_mtx);
            robot_set->bubin_armed = armed;
            robot_set->bubin_homing = homing;
            const bool sweep_drive = rc_ok && rc.s2 == S2_MIDDLE && armed && !homing &&
                yaw_world_control && robot_set->yaw_sweep.allow_follow(BubinYaw::Sweep::Clock::now());
            robot_set->bubin_drive = !robot_set->bubin_fault && (drive || sweep_drive);
            robot_set->bubin_shoot_allowed = shoot_allowed;
            robot_set->bubin_fire = fire;
            // Publish one coherent follow sample with the drive flag.
            robot_set->gimbalT_1_yaw_reletive = rel_rad;
            robot_set->bubin_yaw_world_control = yaw_world_control;
            robot_set->follow_rotor_rad_s = yaw_sample.data.velocity;
            robot_set->yaw_target_rate_deg_s = yaw_loop.rate;
        }
    }

    void GimbalT::bubin_tick(float dt, float yaw_dt) {
        using namespace Config::Bubin;
        sample = imu.snapshot(imu_timeout_s);
        // 其他线程请求的故障保护
        bool fault = false;
        std::string fault_reason;
        {
            std::lock_guard lock(robot_set->bubin_mtx);
            fault = robot_set->bubin_fault;
            // 保留故障直到 bubin_lock 同时撤销驾驶授权，避免提前恢复输出。
            if (fault) fault_reason = robot_set->bubin_fault_reason;
        }
        if (fault) {
            bubin_lock(fault_reason.empty() ? "保护停机" : fault_reason.c_str());
            return;
        }
        if (armed) {
            if (!sample.has_gyro || !sample.has_quat) {
                bubin_lock(!sample.has_gyro ? "IMU 角速度超时或无效" : "IMU 四元数超时或无效");
                return;
            }
            bubin_update_world_yaw(yaw_dt);
            bubin_update_pitch_filt(dt);
        }

        const auto rc = bubin_read_rc();
        float ch0 = rc.ch0, ch1 = rc.ch1;
        const int s1 = rc.s1, s2 = rc.s2;
        const auto rc_now_ms = bubin_steady_ms();
        const bool rc_ok = rc.fresh(rc_now_ms, rc_timeout_ms);
        const bool centered = rc.centered(rc_deadband);
        if (robot_set->yaw_sweep.enabled) {
            const auto fb = yaw_motor.feedback();
            if (robot_set->yaw_sweep.local && armed &&
                (!rc_ok || !centered || s1 != S1_MIDDLE || s2 == S2_DOWN)) {
                bubin_lock(!rc_ok ? "本地精调遥控信号无效" : !centered ? "整定摇杆超出死区" :
                           s1 != S1_MIDDLE ? "整定 S1 离开中位" : "整定 S2 下位");
                return;
            }
            const bool safe = armed && !homing && !rearm.blocked && rc_ok && centered &&
                s1 == S1_MIDDLE && mode == 'B' && neck_state == NeckState::Hold &&
                yaw_world_control && yaw_world_valid && !yaw_motor.offline() && fb.raw.status == 1 &&
                std::max<int>(fb.raw.tmos, fb.raw.trot) < 60;
            const char *reason;
            {
                std::lock_guard lock(robot_set->bubin_mtx);
                // A stop in this dedicated process cannot be undone by returning S2 to middle.
                if (robot_set->yaw_sweep.phase == BubinYaw::Sweep::aborted) return;
                float wheel_peak = 0, wheel_mean = 0, current_sq = 0;
                for (auto cur : robot_set->wheel_feedback)
                    current_sq += .25f * static_cast<float>(cur) * cur;
                for (float speed : robot_set->bubin_chassis_meas) {
                    if (!std::isfinite(speed)) { wheel_peak = INFINITY; break; }
                    wheel_peak = std::max(wheel_peak, std::abs(speed));
                    wheel_mean += .25f * speed;
                }
                reason = robot_set->yaw_sweep.tick(BubinYaw::Sweep::Clock::now(), {
                    safe && robot_set->bubin_chassis_ok && !robot_set->bubin_fault,
                    s2 == S2_UP, s2 == S2_MIDDLE, yaw_world_deg,
                    fb.data.position * kBubinRad2Deg - yaw_zero_deg,
                    fb.data.velocity * kBubinRad2Deg, yaw_rate_sensor.filtered * kBubinRad2Deg,
                    fb.data.torque, yaw_world_target_deg, wheel_peak, wheel_mean, std::sqrt(current_sq),
#ifdef GKD_ENABLE_CSV
                    robot_set->bubin_rc.valid ? robot_set->bubin_rc.rx_ms : 0, csv_log.healthy()});
#else
                    robot_set->bubin_rc.valid ? robot_set->bubin_rc.rx_ms : 0, true});
#endif
                if (reason && !robot_set->yaw_sweep.cancel) {
                    if (!rc_ok) reason = "整定遥控信号无效";
                    else if (!centered) reason = "整定摇杆超出死区";
                    else if (s1 != S1_MIDDLE) reason = "整定 S1 离开中位";
                    else if (!robot_set->bubin_chassis_ok) reason = "整定底盘反馈超时";
                    else if (std::max<int>(fb.raw.tmos, fb.raw.trot) >= 60) reason = "整定 ID7 温度达到 60 度";
                }
            }
            if (reason) {
                bubin_lock(reason);
                return;
            }
            // Never fall back to stick-driven yaw or pitch in this process.
            ch0 = ch1 = 0;
        }
        if (rearm.blocked) {
            if (!rearm.allow(now_s, rc_ok && centered && s1 == S1_MIDDLE,
                             s2 == S2_UP, s2 == S2_MIDDLE)) {
                neutral_hold = {};
                bubin_reset_bias_accum();
                return;
            }
        }

        // 按连续回中帧计时，启动和故障复位共用同一窗口。
        BubinState requested = BubinState::Locked;
        if (!armed) {
            const auto state = neutral_hold.update(rc, rc_ok && s2 != S2_UP && centered,
                                                   neutral_hold_ms);
            if (state == BubinSafety::NeutralHold::idle || state == BubinSafety::NeutralHold::started)
                bubin_reset_bias_accum();
            if (state != BubinSafety::NeutralHold::idle) bubin_collect_bias();
            if (state == BubinSafety::NeutralHold::ready) {
                bubin_finish_bias();
                armed = true;
                requested = BubinState::Drive;
            }
        } else if (rc_ok) {
            requested = s2 == S2_UP ? BubinState::Hold : BubinState::Drive;
        }

        if (requested != bubin_state) {
            if (requested == BubinState::Locked) {
                bubin_lock(rc_ok ? "遥控状态不满足/掉线" : "遥控掉线/无效");
                return;
            }
            if (bubin_state == BubinState::Locked &&
                (requested == BubinState::Drive || requested == BubinState::Hold)) {
                if (bubin_try_arm()) {
                    rearm = {};
                    bubin_state = requested;
                    bubin_log("进入状态: %s", requested == BubinState::Drive ? "drive" : "hold");
                } else {
                    if (rearm.blocked) rearm.trip();
                    armed = false;
                    neutral_hold = {};
                    bubin_reset_bias_accum();
                    bubin_state = BubinState::Locked;
                    return;
                }
            } else {
                const char *prev = (bubin_state == BubinState::Drive) ? "drive" : "hold";
                bubin_state = requested;
                bubin_log("状态切换: %s -> %s", prev,
                          requested == BubinState::Drive ? "drive" : "hold");
            }
        }
        if (bubin_state == BubinState::Locked) {
            return;
        }
        if (armed) {
            bubin_apply_controls(ch0, ch1, rc.ch2, rc.ch3, s1, s2, dt);
            if (!armed) {
                return;
            }
            if (!robot_set->yaw_sweep.enabled && !robot_set->wheel_bench.enabled)
                bubin_yaw_tick(yaw_dt);
            bubin_demo_tick(dt);
            if (!armed) {
                return;
            }
            if (bubin_state == BubinState::Drive && !homing) {
                bool chassis_ok = true;
                {
                    std::lock_guard lock(robot_set->bubin_mtx);
                    chassis_ok = robot_set->bubin_chassis_ok;
                }
                if (!chassis_ok) {
                    bubin_lock("底盘轮反馈超时");
                    return;
                }
            }
            bubin_publish_shared();
        }
    }

    void GimbalT::bubin_show() {
        using namespace Config::Bubin;
        if (now_s - last_show_s < show_period_s) {
            return;
        }
        last_show_s = now_s;
        const char *state_txt = bubin_state == BubinState::Locked ? "locked" :
                                bubin_state == BubinState::Drive ? "drive" : "hold";
        char buf[512];
        int pos = 0;
        pos += std::snprintf(buf + pos, sizeof(buf) - pos, "[%s] armed=%d homing=%d ",
                             state_txt, armed, homing);
        if (armed) {
            const auto nfb = neck_motor.feedback();
            const auto hfb = head_motor.feedback();
            const auto yfb = yaw_motor.feedback();
            float pitch = 0.0f;
            const bool pv = bubin_imu_pitch_deg(pitch);
            pos += std::snprintf(buf + pos, sizeof(buf) - pos,
                                 "颈%+.1f° τ%+.2f %c/%d | 头%+.1f° τ%+.2f | yaw%+.3f° τ%+.2f | pitch%+.1f°",
                                 nfb.data.position * kBubinRad2Deg, nfb.data.torque,
                                 mode, static_cast<int>(neck_state),
                                 hfb.data.position * kBubinRad2Deg, hfb.data.torque,
                                 bubin_yaw_rel_deg(), yfb.data.torque,
                                 pv ? pitch : 0.0f);
        }
        if (robot_set->yaw_sweep.local) {
            BubinYaw::Sweep s;
            {
                std::lock_guard lock(robot_set->bubin_mtx);
                s = robot_set->yaw_sweep;
            }
            using S = BubinYaw::Sweep;
            if (s.phase == S::aborted) std::printf("[ID7] 已锁定，检查停机原因。\n");
            else if (s.phase == S::done)
                std::printf("[ID7] 20 组完成，%s，保留第 %d 组。已恢复基准，云台仍使能。\n",
                            s.search.accepted ? "复测通过" : "保留基准", s.search.winner_id);
            else if (s.phase == S::running)
                std::printf("[ID7] %s %d/20  %.1f s  运行中 S2 离开中位即停\n",
                            s.search.checked ? "精调" : "预检", s.search.checked ? s.completed+1 : 0, s.search.elapsed);
            else if (s.phase == S::waiting)
                std::printf("[ID7] 等待确认，10 秒内拨 S2 到中位即开始旋转！\n");
            else if (s.saw_middle) std::printf("[ID7] B 模式就绪，请保持 S2 上位 1 秒，等待确认提示。\n");
            else if (!armed) std::printf("[ID7] 本地精调，S1 中位、摇杆居中，S2 上位 1 秒再中位归位。\n");
            else std::printf("[ID7] 请保持 S2 中位，等待归位和 B 模式稳定。\n");
        }
        std::printf("%s\n", buf);
        std::fflush(stdout);
    }

    void GimbalT::bubin_write_csv() {
        if (!csv_log.ready()) {
            return;
        }
        Robot::Robot_set::Bubin_rc_snapshot rc{};
        bool armed_snap = false, homing_snap = false;
        float ctgt[4], cmea[4];
        int16_t ccur[4];
        float fmea[2];
        int16_t fcur[2];
        int ftmp[2];
        float ttgt, tvel, ttor;
        int tstat, ttmos, ttrot;
        bool friction_ready_snap;
        std::string last_lock;
        float lock_yaw_velocity = 0, follow_ff = 0, follow_w = 0;
        float lock_trip = 0, lock_world = 0, lock_pred = 0, lock_diff = 0;
        bool lock_diff_valid = false;
        int lock_count = 0;
        BubinYaw::Sweep sweep;
        BubinYaw::Cascade cascade;
        Robot::Robot_set::Bubin_tune tune{};
        {
            std::lock_guard lock(robot_set->bubin_mtx);
            rc = robot_set->bubin_rc;
            armed_snap = robot_set->bubin_armed;
            homing_snap = robot_set->bubin_homing;
            for (int i = 0; i < 4; ++i) {
                ctgt[i] = robot_set->bubin_chassis_tgt[i];
                cmea[i] = robot_set->bubin_chassis_meas[i];
                ccur[i] = robot_set->bubin_chassis_cur[i];
            }
            for (int i = 0; i < 2; ++i) {
                fmea[i] = robot_set->bubin_fric_meas[i];
                fcur[i] = robot_set->bubin_fric_cur[i];
                ftmp[i] = robot_set->bubin_fric_temp[i];
            }
            ttgt = robot_set->bubin_trigger_target;
            tvel = robot_set->bubin_trigger_vel;
            ttor = robot_set->bubin_trigger_torque;
            tstat = robot_set->bubin_trigger_status;
            ttmos = robot_set->bubin_trigger_temp_mos;
            ttrot = robot_set->bubin_trigger_temp_rot;
            friction_ready_snap = robot_set->bubin_friction_ready;
            last_lock = robot_set->last_lock_reason;
            lock_yaw_velocity = robot_set->lock_yaw_velocity_deg_s;
            lock_count = robot_set->lock_count;
            lock_trip = robot_set->lock_yaw_trip_deg_s;
            lock_world = robot_set->lock_yaw_world_deg_s;
            lock_pred = robot_set->lock_yaw_pred_deg_s;
            lock_diff = robot_set->lock_yaw_diff_deg_s;
            lock_diff_valid = robot_set->lock_yaw_diff_valid;
            follow_ff = robot_set->follow_ff_mps;
            follow_w = robot_set->bubin_follow_w_mps;
            tune = robot_set->bubin_tune;
            sweep = robot_set->yaw_sweep;
            cascade = robot_set->yaw_cascade;
            sweep.override_gains(tune);
        }
        const auto nfb = neck_motor.feedback();
        const auto hfb = head_motor.feedback();
        const auto yfb = yaw_motor.feedback();
        float pitch_deg = 0.0f;
        const bool pv = bubin_imu_pitch_deg(pitch_deg);
        const float pitch_filt_deg =
            (pitch_filt_valid ? pitch_filt_rad : sample.pitch) * kBubinRad2Deg;
        const float pitch_rate_deg = pitch_filt_valid ? pitch_rate_deg_s : 0.0f;
        const char *state_txt = bubin_state == BubinState::Locked ? "locked" :
                                bubin_state == BubinState::Drive ? "drive" : "hold";
        const float head_display_deg = pitch_target.deg;
        const float world_display_deg = pitch_target.manual ? pitch_deg + Config::Bubin::pitch_sign *
            (pitch_target.deg - hfb.data.position * kBubinRad2Deg) : 0.f;
        std::ostringstream bubin_csv;
        bubin_csv << std::fixed << std::setprecision(6) << now_s << ",," << state_txt << "," << (armed_snap ? 1 : 0) << ","
                  << (homing_snap ? 1 : 0) << "," << mode << "," << static_cast<int>(neck_state)
                  << "," << rc.ch0 << "," << rc.ch1 << "," << rc.ch2 << "," << rc.ch3
                  << "," << rc.ch4 << "," << rc.s1 << "," << rc.s2;
        bubin_csv << std::fixed << std::setprecision(4);
        for (int i = 0; i < 4; ++i) {
            bubin_csv << "," << ctgt[i] << "," << cmea[i] << "," << ccur[i];
        }
        bubin_csv << std::setprecision(2) << "," << fmea[0] << "," << fcur[0] << "," << ftmp[0]
                  << "," << fmea[1] << "," << fcur[1] << "," << ftmp[1];
        bubin_csv << std::setprecision(3) << "," << ttgt << "," << tvel << "," << ttor
                  << "," << tstat << "," << ttmos << "," << ttrot;
        bubin_csv << std::setprecision(3)
                  << "," << nfb.data.position * kBubinRad2Deg
                  << "," << neck_target_deg << "," << neck_cmd_deg
                  << "," << nfb.data.torque << "," << static_cast<int>(nfb.raw.status)
                  << "," << hfb.data.position * kBubinRad2Deg
                  << "," << head_display_deg << "," << head_display_deg
                  << "," << hfb.data.torque << "," << static_cast<int>(hfb.raw.status)
                  << "," << yfb.data.position * kBubinRad2Deg
                  << "," << bubin_yaw_rel_deg()
                  << "," << yaw_target_deg << "," << yaw_cmd_deg << "," << yfb.data.torque
                  << "," << (pv ? pitch_deg : 0.0f)
                  << "," << gravity_hold_nm << "," << preload_nm << "," << 0.f
                  << "," << (friction_ready_snap ? 1 : 0)
                  << "," << yaw_world_deg << "," << yaw_world_target_deg
                  << "," << yaw_world_control << "," << yfb.data.velocity * kBubinRad2Deg
                  << "," << yaw_rate_sensor.filtered * kBubinRad2Deg << "," << yaw_loop.rate
                  << "," << yaw_loop.error_deg << "," << yaw_loop.tff << "," << yaw_loop.integral
                  << "," << tune.yaw_pos_kp << "," << tune.yaw_ki << "," << tune.yaw_damp_nm_s_per_rad
                  << "," << tune.yaw_speed_deg_s << "," << tune.yaw_accel_deg_s2
                  << "," << tune.yaw_rel_kp << "," << tune.yaw_rel_damp << "," << tune.yaw_rel_limit_nm
                  << "," << tune.yaw_max_torque_nm << "," << rearm.blocked << "," << lock_yaw_velocity
                  << "," << pitch_filt_deg << "," << pitch_rate_deg
                  << "," << sweep.enabled << "," << sweep.follow << "," << sweep.phase << "," << sweep.completed
                  << "," << sweep.last_score << "," << sweep.best_score
                  << "," << sweep.best_kp << "," << sweep.best_damp
                  << "," << sweep.fine << "," << sweep.search.checked
                  << "," << sweep.search.elapsed << "," << sweep.search.winner_id
                  << "," << sweep.search.accepted << "," << sweep.search.previous.kp
                  << "," << sweep.search.previous.damp << "," << sweep.search.previous.ff
                  << "," << sweep.search.previous.follow << "," << sweep.search.previous.kd
                  << "," << sweep.search.previous.lead << "," << sweep.search.previous.accel
                  << "," << sweep.search.winner.ff << "," << sweep.search.winner.follow
                  << "," << sweep.search.winner.kd << "," << sweep.search.winner.lead
                  << "," << sweep.search.winner.accel << "," << sweep.search.result.rms
                  << "," << sweep.search.result.overshoot << "," << sweep.search.result.rebound
                  << "," << sweep.search.result.settling << "," << sweep.search.result.angle
                  << "," << sweep.search.result.effort
                  << "," << yaw_rate_sensor.raw * kBubinRad2Deg << "," << yaw_loop.rate_ff_nm
                  << "," << follow_ff << "," << tune.yaw_rate_ff << "," << tune.follow_rate_ff
                  << std::setprecision(6) << "," << tune.follow_kp << "," << tune.follow_ki
                  << "," << tune.follow_kd << std::setprecision(3)
                  << "," << world_display_deg << ",0" << "," << level_paused
                  << "," << neck_plan_deg_s << "," << neck_plan_accel
                  << "," << nfb.data.velocity * kBubinRad2Deg << "," << hfb.data.velocity * kBubinRad2Deg
                  << "," << neck_integral << ",0," << neck_tff_log << "," << head_tff_log
                  << ",1" << "," << pitch_target.rate << "," << csv_log.dropped()
                  << "," << head_plan_deg_s << "," << tune.neck_head_ff << "," << 0.f
                  << "," << tune.neck_speed_deg_s << "," << tune.neck_accel_deg_s2
                  << "," << 0.f
                  << "," << neck_mit_vel_rad_s * kBubinRad2Deg << "," << head_mit_vel_rad_s * kBubinRad2Deg
                  << "," << neck_tau_est_nm << "," << head_tau_est_nm
                  << "," << neck_model_nm << "," << head_model_nm
                  << "," << 0.f << "," << tune.neck_gravity_scale
                  << "," << 0.f << "," << 0.f
                  << ",1," << tune.head_gravity_scale
                  << ",0,0,0"  // 已移除的头部前馈与积分字段在旧 CSV 中保留为零
                  << "," << tune.neck_speed_deg_s << "," << tune.neck_accel_deg_s2
                  << "," << sweep.local << "," << (!sweep.enabled && !robot_set->wheel_bench.enabled)
                  << "," << cascade.active << "," << cascade.ready << "," << cascade.phase
                  << "," << cascade.goal
                  << "," << cascade.stick_rate << "," << cascade.rate_error << "," << cascade.saturated
                  << std::setprecision(6) << "," << tune.yaw_angle_kp << "," << tune.yaw_angle_ki << "," << tune.yaw_angle_kd
                  << "," << tune.yaw_rate_kp << "," << tune.yaw_rate_ki << "," << tune.yaw_rate_kd
                  << "," << tune.yaw_rate_limit << "," << tune.yaw_tau_limit
                  // Retired brake, prediction and scaling fields keep the old CSV order.
                  << ",0," << follow_w << ",0,0"
                  << "," << cascade.angle_integral << "," << cascade.angle_d << "," << cascade.rate_d_nm
                  << ",0," << cascade.osc_amp << "," << cascade.osc_period << "," << cascade.osc_center
                  << "," << cascade.osc_ff << ",0"
                  << "," << cascade.rotor.diff << "," << cascade.rotor.diff_valid
                  << "," << yfb.data.velocity * kBubinRad2Deg << ",0,1," << cascade.output_limit << ",0,1"
                  << "," << lock_trip << "," << lock_world << "," << lock_pred
                  << "," << lock_diff << "," << lock_diff_valid << "," << lock_count
                  << "," << Config::Bubin::pitch_sign * pitch_target.rate << "," << tune.head_jog_speed_deg_s
                  << ",0,0"
                  << "," << head_command_kd << "," << pitch_slow
                  << ",1," << pitch_target.integral_deg_s << "," << tune.head_pos_ki
                  << "," << (!sweep.enabled && !robot_set->wheel_bench.enabled)
                  << "," << std::quoted(last_lock, '"', '"') << "\n";
        csv_log.push(std::move(bubin_csv).str());
    }

    [[noreturn]] void GimbalT::bubin_task_run() {
        if (robot_set->yaw_sweep.enabled) rearm.trip();
        std::jthread shoot_thread(&Shoot::Shoot::task, &shoot);
        const auto t0 = std::chrono::steady_clock::now();
        now_s = 0.0;
        last_show_s = -1e9;
        last_csv_s = -1e9;
#ifdef GKD_ENABLE_CSV
        {
            ::mkdir("build", 0755);
            char fname[96];
            const std::time_t tt = std::time(nullptr);
            std::tm tm_buf{};
            if (const std::tm *lt = std::localtime(&tt)) {
                tm_buf = *lt;
            }
            std::strftime(fname, sizeof(fname), "build/bubin_robot_%Y%m%d_%H%M%S.csv", &tm_buf);
            if (csv_log.open(fname)) {
                std::ostringstream bubin_csv;
                bubin_csv << "t_s,event,state,armed,homing,mode,neck_state,ch0,ch1,ch2,ch3,ch4,s1,s2,"
                             "chassis_tgt0,chassis_meas0,chassis_cur0,"
                             "chassis_tgt1,chassis_meas1,chassis_cur1,"
                             "chassis_tgt2,chassis_meas2,chassis_cur2,"
                             "chassis_tgt3,chassis_meas3,chassis_cur3,"
                             "friction_rotor0,friction_cur0,friction_temp0,"
                             "friction_rotor1,friction_cur1,friction_temp1,"
                             "trigger_target,trigger_vel,trigger_torque,trigger_status,"
                             "trigger_temp_mos,trigger_temp_rot,"
                             "neck_actual_deg,neck_target_deg,neck_cmd_deg,neck_torque,neck_status,"
                             "head_actual_deg,head_target_deg,head_cmd_deg,head_torque,head_status,"
                             "yaw_actual_deg,yaw_rel_deg,yaw_target_deg,yaw_cmd_deg,yaw_torque,"
                             "imu_pitch_deg,gravity_hold_nm,preload_nm,neck_hold_trim_nm,friction_ready,"
                             "yaw_world_deg,yaw_world_target_deg,yaw_world_control,yaw_velocity_deg_s,"
                             "yaw_world_rate_deg_s,yaw_target_rate_deg_s,yaw_error_deg,yaw_tff_nm,yaw_integral_nm,"
                             "yaw_pos_kp,yaw_ki,yaw_damp_nm_s_per_rad,yaw_speed_deg_s,yaw_accel_deg_s2,"
                             "yaw_rel_kp,yaw_rel_damp,yaw_rel_limit_nm,yaw_max_torque_nm,rearm_blocked,"
                             "lock_yaw_velocity_deg_s,imu_pitch_filt_deg,imu_pitch_rate_deg_s,"
                             "ys_enabled,ys_follow,ys_phase,ys_completed,ys_score,ys_best,ys_kp,ys_damp,"
                             "ys_fine,yf_checked,yf_time,yf_winner,yf_accepted,"
                             "yf_last_kp,yf_last_damp,yf_last_ff,yf_last_follow,yf_last_kd,"
                             "yf_last_lead,yf_last_accel,yf_best_ff,yf_best_follow,yf_best_kd,"
                             "yf_best_lead,yf_best_accel,yf_rms,yf_overshoot,yf_rebound,"
                             "yf_settling,yf_angle,yf_effort,"
                             "yaw_world_raw_deg_s,yaw_rate_ff_nm,follow_ff_mps,yaw_rate_ff,follow_rate_ff,"
                             "follow_kp,follow_ki,follow_kd,pitch_target_deg,pitch_suspended,level_paused,"
                             "neck_plan_deg_s,neck_plan_accel_deg_s2,neck_velocity_deg_s,head_velocity_deg_s,"
                             "neck_integral_nm,head_integral_nm,neck_tff_nm,head_tff_nm,"
                             "pitch_weight,pitch_plan_deg_s,csv_dropped,head_plan_deg_s,neck_head_ff,neck_damp_nm_s_per_rad,"
                             "neck_down_speed_deg_s,neck_down_accel_deg_s2,neck_bottom_zone_deg,"
                             "neck_mit_vel_deg_s,head_mit_vel_deg_s,neck_tau_est_nm,head_tau_est_nm,"
                             "neck_model_nm,head_model_nm,neck_vel_ff,neck_gravity_scale,neck_accel_ff,neck_friction_ff,"
                             "head_vel_ff,head_gravity_scale,head_accel_ff,head_friction_ff,head_neck_accel_ff,"
                             "neck_speed_deg_s,neck_accel_deg_s2,ys_local,yc_enabled,yc_active,yc_ready,yc_phase,"
                             "yc_goal_deg,yc_stick_deg_s,yc_rate_error_deg_s,yc_saturated,yaw_angle_kp,"
                             "yaw_angle_ki,yaw_angle_kd,yaw_rate_kp,yaw_rate_ki,yaw_rate_kd,"
                             "yaw_rate_limit,yaw_tau_limit,yaw_release_brake,follow_w_mps,"
                             "yaw_rel_trip_deg_s,yaw_over_ms,yc_angle_i_deg_s,yc_angle_d_deg_s,yc_rate_d_nm,yaw_rel_base_deg_s,"
                             "yc_osc_amp,yc_osc_period,yc_osc_center_deg,yc_osc_ff_deg_s,yc_rel_limited,"
                             "yc_id7_diff_deg_s,yc_id7_diff_valid,yc_id7_pred_deg_s,yc_rel_budget_deg_s,"
                             "yc_torque_scale,yc_output_limit_nm,yc_reverse_brake,yc_follow_scale,"
                             "lock_yaw_trip_deg_s,lock_yaw_world_deg_s,lock_yaw_pred_deg_s,"
                             "lock_yaw_diff_deg_s,lock_yaw_diff_valid,lock_count,pitch_request_deg_s,"
                             "head_jog_speed_deg_s,head_accel_deg_s2,head_decel_deg_s2,head_command_kd,"
                             "pitch_slow,yc_simple,pitch_i_deg_s,head_pos_ki,yc_continuous,last_lock_reason\n";
                csv_log.push(std::move(bubin_csv).str());
                std::printf("日志 CSV: %s\n", fname);
            }
        }
#endif
        using Clock = std::chrono::steady_clock;
        using namespace Config::Bubin;
        const bool bench = robot_set->yaw_sweep.enabled || robot_set->wheel_bench.enabled;
        BubinYaw::ControlSchedule schedule(Clock::now(), bench ? pitch_period : yaw_period, pitch_period);
        while (true) {
            std::this_thread::sleep_until(schedule.next);
            const auto tic = Clock::now();
            if (!schedule.advance(tic)) {
                bubin_yaw_only(schedule.yaw_dt);
                continue;
            }
            now_s = std::chrono::duration<double>(tic - t0).count();
            bubin_tick(schedule.pitch_dt, schedule.yaw_dt);
            bubin_publish_telemetry();
            bubin_update_auto_aim();
#ifdef GKD_ENABLE_PRINT
            bubin_show();
#endif
#ifdef GKD_ENABLE_CSV
            if (now_s - last_csv_s >= Config::Bubin::log_period_s) {
                // 以绝对周期调度，控制线程偶尔延迟时不补写重复样本。
                last_csv_s = now_s - last_csv_s >= 2 * Config::Bubin::log_period_s
                    ? now_s : last_csv_s + Config::Bubin::log_period_s;
                bubin_write_csv();
            }
#endif
        }
    }
#endif  // CONFIG_BUBIN

}  // namespace Gimbal
