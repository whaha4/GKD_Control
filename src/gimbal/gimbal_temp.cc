#include "gimbal/gimbal_temp.hpp"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <fstream>
#include <iomanip>
#include <mutex>
#include <sys/stat.h>

#include "UI.hpp"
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

    float bubin_approach(float cur, float target, float step) {
        if (std::abs(target - cur) <= step) {
            return target;
        }
        return cur + std::copysign(step, target - cur);
    }

    float bubin_wrap180f(float deg) {
        float r = std::fmod(deg + 180.0f, 360.0f);
        if (r < 0.0f) {
            r += 360.0f;
        }
        return r - 180.0f;
    }

    float bubin_axis(float value) {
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
        // 控制用 pitch：优先使用陀螺互补滤波结果（抑制加减速对四元数 pitch 的干扰）
        pitch_deg = (pitch_filt_valid ? pitch_filt_rad : sample.pitch) * kBubinRad2Deg;
        return true;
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
        // 发射期间及结束后 2 s：四元数会被后坐加速度污染，但陀螺角速度仍可用。
        // 对陀螺 pitch 角速度做 9 拍（约 45 ms）滑动平均，零陷掉 ~22 Hz 发射振动后继续
        // 积分 IMU pitch；外环保持开启（pitch_raw_used 改用滤波角），由 IMU 继续稳角度。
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
            pitch_filt_rad += corrected_rate_deg * kBubinDeg2Rad * dt;
            while (pitch_filt_rad > M_PIf) pitch_filt_rad -= 2.0f * M_PIf;
            while (pitch_filt_rad < -M_PIf) pitch_filt_rad += 2.0f * M_PIf;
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
                    pitch_filt_rad * kBubinRad2Deg - pitch_target.deg;
                float quat_gap = sample.pitch - pitch_filt_rad;
                while (quat_gap > M_PIf) quat_gap -= 2.0f * M_PIf;
                while (quat_gap < -M_PIf) quat_gap += 2.0f * M_PIf;
                const float quat_gap_deg = std::abs(quat_gap) * kBubinRad2Deg;
                // 只在头部基本回到水平目标、不在发射恢复窗口、且四元数与融合角一致时对正；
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
        float pred = pitch_filt_rad + pitch_rate * dt;
        float err = sample.pitch - pred;
        while (err > M_PIf) err -= 2.0f * M_PIf;
        while (err < -M_PIf) err += 2.0f * M_PIf;
        const float tau = std::max(0.1f, pitch_comp_tau_s);
        const float alpha = dt / (tau + dt);
        pitch_filt_rad = pred + alpha * err;
        // 若误差长期异常大（例如陀螺轴符号/数据异常），重新对齐到四元数，避免滤波发散
        if (!std::isfinite(pitch_filt_rad) || std::abs(err) > 0.7f) {
            pitch_filt_rad = sample.pitch;
        }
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
        pitch_request_deg_s = head_command_kd = 0.0f;
        pitch_slow = false;
        pitch_target = {};
        pitch_target_delta_pending = 0.f;
        neck_guard = {};
        neck_ramp = {};
        neck_tff_log = head_tff_log = 0.f;
        neck_plan_deg_s = head_plan_deg_s = 0.f;
        neck_mit_vel_rad_s = head_mit_vel_rad_s = 0.f;
        neck_tau_est_nm = head_tau_est_nm = 0.f;
        neck_model_nm = head_model_nm = support_blend = 0.f;
        last_neck_dir = 0;
        neck_reversing = false;
        approach_wait = {};
        head_ref = {};
        head_integral = 0.0f;
        neck_key_dir = 0;
        neck_vel_deg_s = 0.0f;
        neck_integral = 0.0f;
        neck_baseline_valid = false;
        contact_since_s = -1.0;
        gravity_hold_nm = 0.0f;
        preload_nm = 0.0f;
        neck_hold_trim_nm = 0.0f;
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
                robot_set->lock_yaw_pred_deg_s = motion.predicted;
                robot_set->lock_yaw_diff_deg_s = motion.diff;
                robot_set->lock_yaw_diff_valid = motion.diff_valid;
            }
            robot_set->yaw_sweep.locked();
            robot_set->yaw_cascade.reset();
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
        bool friction_ok = false;
        {
            std::lock_guard lock(robot_set->bubin_mtx);
            chassis_ok = robot_set->bubin_chassis_ok;
            friction_ok = robot_set->bubin_friction_ok;
        }
        if (!chassis_ok) {
            bubin_log("使能失败：底盘 4 个轮子反馈不全");
            return false;
        }
        if (!friction_ok) {
            bubin_log("使能失败：摩擦轮 3508 反馈不全");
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
        const float head_now = bubin_head_deg();
        const float yaw_rel_now = bubin_yaw_rel_deg();
        if (neck_now < neck_min_deg || neck_now > neck_max_deg) {
            bubin_log("警告：颈部当前 %+.2f° 不在软限位 [%+.2f, %+.2f] 内，先保持当前位置",
                      neck_now, neck_min_deg, neck_max_deg);
        }
        neck_cmd_deg = neck_now;
        neck_target_deg = neck_now;
        prev_neck_actual_deg = neck_now;
        neck_recovering = neck_now < neck_min_deg;
        head_cmd_deg = head_now;
        head_target_deg = head_now;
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
        neck_hold_trim_nm = 0.0f;
        level_paused = false;
        neck_integral = 0.0f;
        head_integral = 0.0f;
        yaw_loop.reset();
        neck_key_dir = 0;
        neck_vel_deg_s = 0.0f;
        pitch_request_deg_s = head_command_kd = 0.0f;
        pitch_slow = false;
        pitch_target = {};
        pitch_target_delta_pending = 0.f;
        neck_guard = {};
        neck_ramp = {};
        neck_tff_log = head_tff_log = 0.f;
        neck_plan_deg_s = head_plan_deg_s = 0.f;
        neck_mit_vel_rad_s = head_mit_vel_rad_s = 0.f;
        neck_tau_est_nm = head_tau_est_nm = 0.f;
        neck_model_nm = head_model_nm = support_blend = 0.f;
        last_neck_dir = 0;
        neck_reversing = false;
        approach_wait = {};
        head_ref = {};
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
        pitch_request_deg_s = 0.0f;
        yaw_world_control = false;
        if (homing_step == HomingStep::Raise) {
            if (neck_state == NeckState::Free) {
                neck_key_dir = 1;
                neck_key_time_s = now_s;
            } else if (neck_state == NeckState::Approach) {
                neck_key_dir = 0;
            } else if (neck_state == NeckState::Hold) {
                neck_key_dir = 0;
                homing_step = HomingStep::YawZero;
                yaw_home_start_s = now_s;
                yaw_settled_s = -1;
                bubin_log("归位①完成：颈部到顶并预紧保持，开始旋转 yaw 到零点");
            } else {
                neck_key_dir = 0;
            }
        } else if (homing_step == HomingStep::YawZero) {
            neck_key_dir = 0;
            yaw_target_deg = bubin_approach(yaw_target_deg, 0.0f, yaw_home_speed_deg_s * dt);
            const auto feedback = yaw_motor.feedback();
            const float rel = feedback.data.position * kBubinRad2Deg - yaw_zero_deg;
            const float velocity = feedback.data.velocity * kBubinRad2Deg;
            const bool angle_ok = std::abs(rel) < yaw_home_tolerance_deg;
            const bool target_ok = std::abs(yaw_target_deg) < 0.2f;
            const bool speed_ok = std::abs(velocity) <= 5.0f;
            if (now_s - yaw_home_start_s > std::abs(yaw_freeze_deg) / yaw_home_speed_deg_s + 3.0) {
                char reason[320];
                std::snprintf(reason, sizeof(reason),
                              "ID7 yaw 归零超时，相对角 %+.3f°%s，目标 %+.3f°%s，速度 %+.3f°/s%s%s",
                              rel, angle_ok ? "" : "超差", yaw_target_deg, target_ok ? "" : "超差",
                              velocity, speed_ok ? "" : "超限",
                              angle_ok && target_ok && speed_ok ? "，未连续稳定 100 ms" : "");
                bubin_lock(reason, velocity);
                return;
            }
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
        // 卸预紧期间撤销下降时仍在顶位，直接恢复保持，禁止再进入下降段。
        if (neck_state == NeckState::Release && (s1 == S1_UP || s2 != S2_DOWN)) {
            neck_state = NeckState::Hold;
            preload_nm = preload_torque_nm;
            mode = 'B';
        }
        // S1 高=射击时脖子冻结；S2 高=暂不处理也冻结当前姿势
        if (s1 == S1_UP || s2 == S2_UP) {
            // 回平期间取消下降，仍保持顶位预紧。
            if (neck_state == NeckState::Hold) mode = 'B';
            if (neck_state == NeckState::Approach) {
                neck_state = NeckState::Free;
                contact_since_s = -1.0;
                neck_cmd_deg = std::max(neck_min_deg, bubin_neck_deg());
                neck_target_deg = neck_cmd_deg;
                neck_key_dir = 0;
                neck_vel_deg_s = 0.0f;
                bubin_log("取消低速接近，回模式A（位置保持）");
            }
            if (neck_state == NeckState::Free) {
                neck_key_dir = 0;
                neck_vel_deg_s = 0.0f;
                if (!neck_frozen) {
                    const float actual = bubin_neck_deg();
                    neck_cmd_deg = std::max(actual, std::min(neck_cmd_deg, neck_min_deg));
                    neck_target_deg = neck_cmd_deg;
                    neck_frozen = true;
                }
            } else {
                neck_key_dir = 0;
                neck_frozen = false;
            }
        } else {
            neck_frozen = false;
            const bool want_b = (s2 == S2_MIDDLE);
            if (want_b) {
                if (neck_state == NeckState::Hold) mode = 'B';
                if (mode != 'B') {
                    if (neck_state == NeckState::Free) {
                        neck_key_dir = 1;
                        neck_key_time_s = now_s;
                    } else if (neck_state == NeckState::Approach ||
                               neck_state == NeckState::Release) {
                        neck_key_dir = 0;
                    }
                } else {
                    neck_key_dir = 0;
                }
            } else {
                if (mode == 'B' || neck_state == NeckState::Hold ||
                    neck_state == NeckState::Approach) {
                    if (neck_state == NeckState::Hold) {
                        // A + Hold 表示先回平，保留原预紧和漂移保护，允许撤销下降请求。
                        if (mode == 'B') {
                            bubin_log("准备下降：保持预紧，等待头部回平");
                            pitch_target = {};
                            pitch_target_delta_pending = 0.f;
                            mode = 'A';
                        }
                        yaw_target_deg = 0.0f;
                        neck_key_dir = 0;
                        neck_vel_deg_s = 0.0f;
                    } else if (neck_state == NeckState::Approach) {
                        neck_state = NeckState::Free;
                        contact_since_s = -1.0;
                        neck_cmd_deg = std::max(neck_min_deg, bubin_neck_deg());
                        neck_target_deg = neck_cmd_deg;
                        neck_key_dir = 0;
                        neck_vel_deg_s = 0.0f;
                        bubin_log("取消低速接近，回模式A（位置保持）");
                    }
                }
                if (neck_state == NeckState::Free) {
                    if (neck_cmd_deg > neck_min_deg + BubinPitch::bottom_margin_deg + 0.05f) {
                        neck_key_dir = -1;
                        neck_key_time_s = now_s;
                    } else {
                        neck_key_dir = 0;
                        neck_vel_deg_s = 0.0f;
                    }
                } else if (neck_state == NeckState::Release) {
                    neck_key_dir = 0;
                }
            }
        }

        const bool is_mode_b_ready = (mode == 'B' && neck_state == NeckState::Hold);
        pitch_slow = s1 == S1_UP || fire_quiet_s > 0.f;
        // 手柄正方向对应世界 pitch 增大，仅在最后输出时转换电机方向。
        pitch_request_deg_s = is_mode_b_ready && s2 != S2_UP
            ? bubin_axis(ch1) * (pitch_slow ? std::min(head_filtered_speed_deg_s, tune.head_jog_speed_deg_s)
                                             : tune.head_jog_speed_deg_s) : 0.f;

        // yaw 4310：模式 B 且颈部 Hold 时，ch0 直接控制云台世界 yaw 目标（IMU 闭环）；
        // 底盘按相对角、相对速度和受限的世界目标角速度前馈自动跟随。
        // 普通驾驶走世界角 PID + 世界角速度 PID，保留旧整定和单轮测试的基线。
        if (is_mode_b_ready) {
            if (!yaw_world_control) {
                yaw_world_target_deg = yaw_world_deg;
                yaw_loop.reset(true);
            }
            yaw_world_control = true;
            if (!robot_set->yaw_sweep.enabled && !robot_set->wheel_bench.enabled) {
                const auto y = yaw_motor.feedback();
                const bool neutral = s1 == S1_MIDDLE && std::abs(ch1) <= rc_deadband &&
                    std::abs(ch2) <= rc_deadband && std::abs(ch3) <= rc_deadband;
                const char *failure = nullptr;
                {
                    std::lock_guard lock(robot_set->bubin_mtx);
                    auto &c = robot_set->yaw_cascade;
                    bool still = robot_set->bubin_chassis_ok && !robot_set->bubin_fault &&
                        std::abs(y.data.velocity) < 4 * kBubinDeg2Rad &&
                        std::abs(y.data.position * kBubinRad2Deg - yaw_zero_deg) < 2.f;
                    // The translation components in the four wheel commands sum to zero.
                    float wheel_sum = 0.f;
                    for (float speed : robot_set->bubin_chassis_meas) {
                        still = still && std::abs(speed) < .035f;
                        wheel_sum += speed;
                    }
                    const bool driving = bubin_state == BubinState::Drive &&
                        robot_set->bubin_chassis_ok && !robot_set->bubin_fault;
                    failure = c.step(tune, BubinYaw::Cascade::Clock::now(), {
                        yaw_world_deg, yaw_rate_sensor.filtered, tune.yaw_ch0_sign * bubin_axis(ch0), dt,
                        s2 == S2_UP, s2 == S2_MIDDLE, neutral, still,
                        y.data.velocity * kBubinRad2Deg, wheel_sum * (270.f / 4.f), yaw_rel_base(driving),
                        y.received, y.data.position * kBubinRad2Deg});
                    yaw_world_target_deg = c.goal;
                    yaw_loop.rate = c.rate;
                    yaw_loop.error_deg = c.error;
                    yaw_loop.integral = c.integral;
                    yaw_loop.tff = c.torque;
                    yaw_loop.rate_ff_nm = 0;
                    if (c.head_pitch_delta != 0.f) {
                        pitch_target_delta_pending += c.head_pitch_delta;
                        c.head_pitch_delta = 0.f;
                    }
                }
                if (failure) bubin_lock(failure);
                return;
            }
            const float request = s2 == S2_UP ? 0.0f :
                tune.yaw_ch0_sign * bubin_axis(ch0) * tune.yaw_speed_deg_s;
            yaw_world_target_deg = yaw_loop.advance(yaw_world_target_deg, request,
                                                    tune.yaw_accel_deg_s2, dt);
        } else {
            std::lock_guard lock(robot_set->bubin_mtx);
            robot_set->yaw_cascade.reset();
            yaw_world_control = false;
        }
    }

    void GimbalT::bubin_demo_tick(float dt) {
        using namespace Config::Bubin;
        // Use one ID7 sample for the direction check, trip decision and MIT command.
        const auto yaw_fb = yaw_motor.feedback();
        const float yaw_velocity = yaw_fb.data.velocity * kBubinRad2Deg;
        const float actual_rel = yaw_fb.data.position * kBubinRad2Deg - yaw_zero_deg;
        BubinYaw::Cascade::ReleaseBrake release;
        float yaw_base_limit = yaw_vel_limit_deg_s;
        Robot::Robot_set::Bubin_tune tune{};
        float trigger_torque = 0.f;
        {
            std::lock_guard lock(robot_set->bubin_mtx);
            tune = robot_set->bubin_tune;
            trigger_torque = robot_set->bubin_trigger_torque;
            auto &c = robot_set->yaw_cascade;
            c.drive_guard = c.active && yaw_world_control && yaw_world_valid &&
                mode == 'B' && neck_state == NeckState::Hold && armed && !homing &&
                bubin_state == BubinState::Drive && !robot_set->yaw_sweep.enabled &&
                !robot_set->wheel_bench.enabled && robot_set->bubin_chassis_ok &&
                !robot_set->bubin_fault && enable_deadline_s < 0.0;
            yaw_base_limit = yaw_rel_base(c.drive_guard);
            if (!c.drive_guard || c.phase != c.holding) c.release = {};
            c.release.observe(BubinYaw::Cascade::Clock::now(), actual_rel, yaw_velocity, yaw_base_limit);
            release = c.release;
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
        // 反馈保护独立于前馈指令限幅。
        const bool enabling = enable_deadline_s >= 0.0;
        {
            auto check_motor = [&](Hardware::DMMotor &motor, float vel_limit_deg,
                                   float feedback_limit_nm, const char *name) -> bool {
                const bool is_yaw = &motor == &yaw_motor;
                const auto fb = is_yaw ? yaw_fb : motor.feedback();
                char buf[128];
                if (motor.offline()) {
                    std::snprintf(buf, sizeof(buf), "%s 反馈超时", name);
                    bubin_lock(buf);
                    return false;
                }
                if (fb.raw.status != 1 && !enabling) {
                    std::snprintf(buf, sizeof(buf), "%s 状态异常 %u", name, fb.raw.status);
                    bubin_lock(buf);
                    return false;
                }
                if (BubinSafety::torque_trip(fb.data.torque, feedback_limit_nm, motor.ranges_.tmax)) {
                    std::snprintf(buf, sizeof(buf), "%s 反馈力矩保护 %.3f N·m，阈值 %.2f，量程 %.2f",
                                  name, fb.data.torque, feedback_limit_nm, motor.ranges_.tmax);
                    bubin_lock(buf);
                    return false;
                }
                if (is_yaw && (!std::isfinite(actual_rel) || !std::isfinite(yaw_velocity))) {
                    bubin_lock("ID7 编码器角度或速度无效");
                    return false;
                }
                if (is_yaw && release.trip(yaw_velocity, vel_limit_deg, yaw_release_trip_deg_s)) {
                    std::snprintf(buf, sizeof(buf), "ID7 相对速度 %+.1f°/s 超限，阈值 %.0f°/s，连续超速 %d ms",
                                  yaw_velocity, release.limit(vel_limit_deg, yaw_release_trip_deg_s),
                                  release.over_ms);
                    bubin_lock(buf, yaw_velocity, release.limit(vel_limit_deg, yaw_release_trip_deg_s));
                    return false;
                }
                if (!is_yaw && std::abs(fb.data.velocity) * kBubinRad2Deg > vel_limit_deg) {
                    std::snprintf(buf, sizeof(buf), "%s 速度 %.1f°/s 超限", name,
                                  fb.data.velocity * kBubinRad2Deg);
                    bubin_lock(buf);
                    return false;
                }
                if (std::max<int>(fb.raw.tmos, fb.raw.trot) > temp_limit_c) {
                    std::snprintf(buf, sizeof(buf), "%s 温度 %u/%u°C 超限", name,
                                  fb.raw.tmos, fb.raw.trot);
                    bubin_lock(buf);
                    return false;
                }
                return true;
            };
            if (!check_motor(neck_motor, vel_limit_deg_s, neck_feedback_limit_nm, "颈部4340") ||
                !check_motor(head_motor, vel_limit_deg_s, head_feedback_limit_nm, "头部4310") ||
                !check_motor(yaw_motor, yaw_base_limit, yaw_feedback_limit_nm, "云台yaw4310")) {
                return;
            }
        }

        const auto neck_fb = neck_motor.feedback();
        const auto head_fb = head_motor.feedback();
        const float neck_actual = neck_fb.data.position * kBubinRad2Deg;
        const float neck_vel_deg = neck_fb.data.velocity * kBubinRad2Deg;
        const float head_now = head_fb.data.position * kBubinRad2Deg;
        if (neck_actual >= neck_min_deg) neck_recovering = false;
        if (!neck_recovering && neck_actual <= neck_low_trip_deg) {
            bubin_lock("颈部实际角度越过下方保护线");
            return;
        }
        const float neck_actual_delta = neck_actual - prev_neck_actual_deg;
        prev_neck_actual_deg = neck_actual;
        if (!std::isfinite(neck_actual) || !std::isfinite(neck_vel_deg) ||
            !std::isfinite(head_now) || !std::isfinite(head_fb.data.velocity) ||
            !std::isfinite(dt) || dt <= 0.f) {
            bubin_lock("Pitch 位置、速度或周期无效");
            return;
        }

        // 两轴同向等量移动时相对角不变。零差固定，禁止用姿态或联动系数修正。
        const float head_center = neck_actual + encoder_rel_zero_deg;
        const float encoder_relative = head_center - head_now;
        constexpr float encoder_target_limit = encoder_rel_limit_deg - encoder_rel_margin_deg;
        const bool encoder_at_min = encoder_relative <= -encoder_rel_limit_deg;
        const bool encoder_at_max = encoder_relative >= encoder_rel_limit_deg;
        float pitch_now = 0.0f;
        const float pitch_raw = sample.pitch * kBubinRad2Deg;
        if (!bubin_imu_pitch_deg(pitch_now) || !std::isfinite(pitch_now) ||
            !std::isfinite(pitch_raw) || !std::isfinite(pitch_rate_deg_s)) {
            bubin_lock("Pitch 姿态无效");
            return;
        }
        // 发射窗口四元数被后坐加速度污染，位置限幅/分歧判断改用滤波后的 IMU 角。
        const float pitch_raw_used = fire_quiet_s > 0.0f ? pitch_now : pitch_raw;
        // yaw 联动目标附带头部 pitch 相对变化：和 yaw 同拍开始，受世界 pitch 限位约束。
        if (pitch_target_delta_pending != 0.f) {
            const float delta_pitch = pitch_target_delta_pending;
            pitch_target_delta_pending = 0.f;
            if (mode == 'B' && neck_state == NeckState::Hold && !homing && armed) {
                const float lo = imu_pitch_min_deg + pitch_margin_deg;
                const float hi = imu_pitch_max_deg - pitch_margin_deg;
                pitch_target.deg = std::clamp(pitch_target.deg + delta_pitch, lo, hi);
            }
        }
        // 高速只用于顶位手动俯仰。颈部联动、回平、归位、发射窗口沿用原低速约束。
        const bool manual = mode == 'B' && neck_state == NeckState::Hold && !homing &&
                            pitch_request_deg_s != 0.f && !pitch_slow;
        const float rel_rate = neck_vel_deg - head_fb.data.velocity * kBubinRad2Deg;
        const auto clock_now = std::chrono::steady_clock::now();
        const auto imu_oldest = clock_now - std::chrono::duration_cast<std::chrono::steady_clock::duration>(
            std::chrono::duration<float>(std::max(0.f, sample.age_s)));
        const auto oldest = std::min({neck_fb.received, head_fb.received, imu_oldest});
        const float age = std::max(sample.age_s, std::chrono::duration<float>(
            std::chrono::steady_clock::now() - oldest).count());
        const float response = head_response_s + age + std::max(0.f, dt - control_period_s);
        const float decel = pitch_slow ? std::min(tune.head_decel_deg_s2, head_filtered_accel_deg_s2)
                                       : tune.head_decel_deg_s2;
        const auto safe_rate = [&](float sign) {
            const float imu_room = (sign > 0.f ? imu_pitch_max_deg : -imu_pitch_min_deg)
                                  - std::max(sign*pitch_now, sign*pitch_raw_used);
            const float enc_room = encoder_target_limit - sign*encoder_relative;
            return std::min(BubinPitch::HeadTravel::cap(imu_room, sign*pitch_rate_deg_s, decel, response),
                            BubinPitch::HeadTravel::cap(enc_room, sign*rel_rate, decel, response));
        };
        const BubinPitch::HeadTravel travel{safe_rate(1.f), safe_rate(-1.f)};
        const float direction = std::copysign(1.f, pitch_request_deg_s);
        const bool reversing = manual && (direction*pitch_rate_deg_s < -5.f || direction*rel_rate < -5.f);
        const bool delayed = dt > .010f || age > .015f;
        const float accel = pitch_slow ? std::min(tune.head_accel_deg_s2, head_filtered_accel_deg_s2)
                                       : tune.head_accel_deg_s2;
        // 同一拍的姿态分歧也要阻止进入接触/卸预紧，不能仅暂停小 Pitch。
        const float world_rate_cap = pitch_slow
            ? std::min(head_filtered_speed_deg_s, travel.limit(direction))
            : travel.limit(direction);
        const float world_rate = pitch_target.advance(
            mode == 'B' && !reversing && !delayed ? pitch_request_deg_s : 0.f, accel, dt,
            imu_pitch_min_deg, imu_pitch_max_deg, pitch_now, pitch_raw_used, pitch_margin_deg,
            decel, world_rate_cap);
        const bool level_ok = !pitch_target.suspended && !encoder_at_min && !encoder_at_max &&
                              std::abs(pitch_now) <= pitch_level_tol_deg &&
                              std::abs(pitch_raw_used) <= pitch_level_tol_deg;
        const bool returning = mode == 'A' && neck_state == NeckState::Hold;
        const bool still_level = level_ok && std::abs(pitch_rate_deg_s) <= 5.f;
        const bool settled = neck_guard.level.elapsed(
            returning && still_level, now_s, pitch_settle_s);
        if (returning) level_paused = !settled;
        else if (mode == 'B') level_paused = false;

        const bool was_approaching = neck_state == NeckState::Approach;
        float approach_plan = 0.f;
        float approach_ff = 0.f;
        if (neck_state == NeckState::Free) {
            const bool neck_key_active = (now_s - neck_key_time_s) <= key_hold_s && neck_key_dir != 0;
            const bool moving_up = neck_key_active && neck_key_dir > 0;
            const float speed = moving_up ? tune.neck_speed_deg_s : tune.neck_down_speed_deg_s;
            const float accel = moving_up ? tune.neck_accel_deg_s2 : tune.neck_down_accel_deg_s2;
            float desired_vel = neck_key_active ? neck_key_dir * speed : 0.f;
            const float bottom = neck_min_deg + BubinPitch::bottom_margin_deg;
            const float room = moving_up ? neck_slow_zone_deg - std::max(neck_cmd_deg, neck_actual)
                                         : std::min(neck_cmd_deg, neck_actual) - bottom;
            const float closing = moving_up ? neck_vel_deg : -neck_vel_deg;
            if (neck_key_active && last_neck_dir != neck_key_dir &&
                (last_neck_dir != 0 || closing < -4.f)) {
                // 冻结、取消接近后也可能仍在滑行。撤掉旧方向的积分和速度，先制动。
                if (neck_integral * neck_key_dir < 0.f) neck_integral = 0.f;
                head_ref = {};
                neck_cmd_deg = neck_actual;
                neck_vel_deg_s = 0.f;
                neck_ramp = {};
                neck_reversing = true;
            }
            last_neck_dir = neck_key_active ? neck_key_dir : 0;
            if (neck_reversing && (!neck_key_active || closing >= -4.f)) neck_reversing = false;
            if (neck_reversing) desired_vel = 0.f;
            if (neck_recovering) desired_vel = std::clamp(desired_vel, 0.f, neck_recovery_deg_s);
            if (neck_key_active && !level_ok) {
                if (!level_paused) {
                    bubin_log("Pitch 滤波 %+.2f° 原始 %+.2f°，暂停升降等待头部回平",
                              pitch_now, pitch_raw);
                    level_paused = true;
                }
                desired_vel = 0.0f;
            } else if (level_paused && level_ok) {
                bubin_log("IMU pitch 回到水平范围，继续");
                level_paused = false;
            }
            if (encoder_at_max || encoder_at_min) neck_vel_deg_s = 0.f;
            if (neck_vel_deg_s == 0.f) neck_ramp = {};
            const float motion_dt = std::min(dt, 0.010f);
            // 下行实速短暂掉到零时，不把 25 ms 响应距离突然还给规划器。
            const float closing_ref = moving_up ? closing : std::max(closing, -neck_vel_deg_s);
            const float available = BubinPitch::brake_room(room, closing_ref, neck_vel_deg_s, accel);
            neck_vel_deg_s = neck_ramp.advance(neck_vel_deg_s, desired_vel, available,
                moving_up ? neck_approach_deg_s : neck_bottom_speed_deg_s,
                moving_up ? 14.f : tune.neck_bottom_zone_deg,
                accel, neck_jerk_deg_s3, motion_dt);
            if (neck_actual <= neck_min_deg && neck_vel_deg_s < 0.f) {
                neck_vel_deg_s = 0.f;
                neck_ramp = {};
                neck_integral = std::max(0.f, neck_integral);
            }
            if (neck_vel_deg_s != 0.0f) {
                const float new_cmd = BubinPitch::travel(neck_cmd_deg, neck_vel_deg_s * motion_dt,
                                                         bottom, neck_slow_zone_deg);
                // 限制超前位移，保留 4° 堵转检测窗口。越界恢复只允许向内走。
                const float bounded = neck_vel_deg_s > 0.f
                    ? std::min(new_cmd, std::max(neck_cmd_deg, neck_actual + 4.5f))
                    : std::max(new_cmd, std::min(neck_cmd_deg, neck_actual - 4.5f));
                if (bounded == neck_cmd_deg) {
                    neck_vel_deg_s = 0.f;
                    neck_ramp = {};
                }
                neck_cmd_deg = bounded;
            }
            neck_target_deg = neck_cmd_deg;
            const bool near_top = moving_up && speed > 0 && level_ok && !neck_reversing &&
                                  neck_cmd_deg >= neck_slow_zone_deg - 0.05f;
            if (approach_wait.elapsed(near_top, now_s, neck_approach_timeout_s)) {
                bubin_lock("颈部进入低速接近前未能稳定");
                return;
            }
            if (!moving_up || !level_ok || neck_reversing || neck_actual < contact_window_low_deg - 2.f)
                neck_baseline_valid = false;
            if (near_top && neck_actual >= neck_slow_zone_deg - 2.f &&
                std::abs(neck_vel_deg) <= neck_approach_entry_deg_s) {
                approach_wait = {};
                last_neck_dir = 0;
                neck_state = NeckState::Approach;
                neck_vel_deg_s = 0.0f;
                neck_key_dir = 0;
                neck_target_deg = neck_max_deg;
                contact_since_s = -1.0;
                bubin_log("进入低速接近：目标顶位 %+.2f°，限速 %.1f°/s，力矩上限 %.1f N·m",
                          neck_max_deg, neck_approach_deg_s, tune.neck_max_torque_nm);
            }
        }

        // 接近起点与接触窗口下沿重合。提前利用窗外最后 2° 的低速上行样本，
        // 排除高速制动、停顿和窗内受力；若无合适样本，沿用上次基准或配置值。
        const float fb_tau = neck_fb.data.torque;
        const bool sampling_up = neck_state == NeckState::Approach ||
            (neck_state == NeckState::Free && last_neck_dir > 0 && !neck_reversing);
        if (sampling_up && level_ok && neck_actual >= contact_window_low_deg - 2.f &&
            neck_actual < contact_window_low_deg && neck_vel_deg > contact_vel_deg_s &&
            neck_vel_deg <= neck_approach_entry_deg_s && std::abs(neck_ramp.accel) <= 50.f &&
            fb_tau > 0.8f && fb_tau <= tune.neck_default_gravity_nm + contact_torque_margin_nm) {
            if (!neck_baseline_valid) neck_baseline_torque = fb_tau;
            else neck_baseline_torque += 0.1f * (fb_tau - neck_baseline_torque);
            neck_baseline_valid = true;
        }
        if (neck_state == NeckState::Approach) {
            neck_ramp = {};
            if (!level_ok) {
                if (!level_paused) {
                    bubin_log("Pitch 滤波 %+.2f° 原始 %+.2f°，暂停接近限位等待头部回平",
                              pitch_now, pitch_raw);
                    level_paused = true;
                }
            } else if (level_paused) {
                bubin_log("IMU pitch 回到水平范围，继续接近");
                level_paused = false;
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
            const bool touching = in_window && level_ok && dt <= .020f &&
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
                    neck_hold_trim_nm = 0.0f;
                    neck_integral = 0.0f;
                    mode = 'B';
                    head_target_deg = head_cmd_deg;
                    contact_since_s = -1.0;
                    neck_cmd_deg = neck_actual;
                    level_paused = false;
                    bubin_log("检测到限位接触 @ %+.2f°（基准力矩 %+.2f N·m）："
                              "切到力矩预紧保持（重力 %+.2f + 预紧 %.2f N·m），进入模式B",
                              neck_actual, base, base, preload_nm);
                }
            } else {
                contact_since_s = -1.0;
                if (level_ok && dt <= .020f && tune.neck_accel_deg_s2 > 0.f) {
                    const float leading = std::max(neck_actual, neck_cmd_deg);
                    approach_ff = BubinPitch::approach_weight(leading, neck_slow_zone_deg, neck_max_deg);
                    // 只推迟位置规划的末次减速，速度与摩擦前馈仍从接近起点逐渐撤掉。
                    const float cap = neck_probe_deg_s + (neck_approach_deg_s - neck_probe_deg_s) *
                        BubinPitch::approach_weight(leading, neck_max_deg - neck_probe_zone_deg, neck_max_deg);
                    const float motion_dt = std::min(dt, .010f);
                    // 运动中切换时保留上一拍速度，不在 Free 已推进位置的同一拍再提速。
                    const float prior = std::max(0.f, neck_plan_deg_s);
                    const float dv = was_approaching || prior == 0.f
                        ? tune.neck_accel_deg_s2 * motion_dt : 0.f;
                    approach_plan = std::min({cap, tune.neck_speed_deg_s, prior + dv});
                    if (was_approaching) {
                        neck_cmd_deg = bubin_approach(neck_cmd_deg, neck_approach_target_deg,
                                                     approach_plan * motion_dt);
                    }
                }
            }
            if (neck_state == NeckState::Approach && neck_actual > contact_window_high_deg) {
                bubin_lock("接近限位未检测到接触，停机");
                return;
            }
        } else if (neck_state == NeckState::Hold) {
            if (std::abs(neck_actual - contact_angle_deg) > hold_drift_limit_deg) {
                bubin_lock("预紧保持异常：颈部相对接触角度偏移超限，停机");
                return;
            }
            neck_cmd_deg = contact_angle_deg;
            // 有界比例修正：只按相对接触角度的偏移补一点力矩（不积分，不随时间累积），
            // 补偿重力基准的小偏差/头部动作带来的负载变化；最大 ±trim_max，总力矩仍受 5 N·m 限幅。
            const float hold_err_deg = contact_angle_deg - neck_actual;
            const float dead = 0.4f;
            const float kp_hold = tune.neck_hold_kp_nm_per_deg;
            const float trim_max = std::max(0.0f, tune.neck_hold_trim_max_nm);
            if (hold_err_deg > dead) {
                neck_hold_trim_nm = std::min(kp_hold * (hold_err_deg - dead), trim_max);
            } else if (hold_err_deg < -dead) {
                neck_hold_trim_nm = std::max(kp_hold * (hold_err_deg + dead), -trim_max);
            } else {
                neck_hold_trim_nm = 0.0f;
            }
            if (settled) {
                neck_state = NeckState::Release;
                release_start_s = now_s;
                release_from_preload = preload_nm;
                bubin_log("头部已稳定回平，开始卸预紧");
            }
        } else if (neck_state == NeckState::Release) {
            if (std::abs(neck_actual - contact_angle_deg) > hold_drift_limit_deg) {
                bubin_lock("卸预紧时颈部偏移超限");
                return;
            }
            const float elapsed = static_cast<float>(now_s - release_start_s);
            const float ratio = std::clamp(1.0f - elapsed / release_time_s, 0.0f, 1.0f);
            preload_nm = release_from_preload * ratio;
            neck_hold_trim_nm = 0.0f;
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

        // 到边界时同时撤掉颈部向外的位移和积分，保留重力支撑及顶位预紧。
        if ((encoder_at_max || encoder_at_min) &&
            (neck_state == NeckState::Free || neck_state == NeckState::Approach)) {
            const float sign = encoder_at_max ? 1.f : -1.f;
            if (sign * (neck_cmd_deg - neck_actual) > 0.f)
                neck_target_deg = neck_cmd_deg = neck_actual;
            if (sign * neck_integral > 0.f) neck_integral = 0.f;
        }
        const bool approaching = neck_state == NeckState::Approach;
        const bool tracking = neck_state == NeckState::Free ||
                              (approaching && neck_actual < contact_window_low_deg);
        if (const auto *reason = neck_guard.fault(now_s, approaching, tracking,
                neck_cmd_deg - neck_actual, neck_vel_deg, neck_approach_timeout_s,
                neck_stall_timeout_s)) {
            bubin_lock(reason);
            return;
        }

        // 两种模式共用 IMU 外环。A 保持水平，B 推杆调整世界角，回中立即锁定目标。
        const float correction = (reversing || (manual && delayed) ? 0.f : pitch_target.weight) * std::clamp(
            tune.head_imu_kp * (pitch_target.deg - pitch_now),
            -tune.head_imu_max_deg_s, tune.head_imu_max_deg_s);
        // 接触时只补偿颈部真实运动，避免继续追踪越过顶位的接近指令。
        const float step = tune.neck_head_ff * neck_actual_delta +
                           pitch_sign * (world_rate + correction) * dt;
        // 同时约束位置增量和 MIT 速度。两套边界独立计算，任一可阻止向外运动。
        const auto limit_head_step = [&](float delta) {
            if (manual) {
                const float cap = travel.limit(pitch_sign * delta);
                return std::copysign(std::min(std::abs(delta), cap * dt), delta);
            }
            const float allowed = BubinPitch::limit_step(delta, pitch_sign, pitch_now, pitch_raw_used,
                imu_pitch_min_deg, imu_pitch_max_deg, dt, pitch_brake_zone_deg);
            return BubinPitch::limit_step(allowed, -1.f, encoder_relative, encoder_relative,
                -encoder_target_limit, encoder_target_limit, dt, encoder_rel_brake_zone_deg);
        };
        const float prev_head_cmd = head_cmd_deg;
        head_cmd_deg += limit_head_step(step);
        // 归位初始姿态可能低于 -34°，只允许向内，避免目标瞬间跳到行程边界。
        // 正常工作时把越界目标收回到边界，保留向内的位置反馈和 6° 超前限制。
        const float head_lo = head_center - encoder_target_limit;
        const float head_hi = head_center + encoder_target_limit;
        head_cmd_deg = std::clamp(head_cmd_deg, homing ? std::min(head_lo, head_now) : head_lo,
                                                homing ? std::max(head_hi, head_now) : head_hi);
        head_cmd_deg = std::clamp(head_cmd_deg, head_now - head_lead_deg, head_now + head_lead_deg);
        head_cmd_deg = std::clamp(head_cmd_deg, head_enc_soft_min_deg, head_enc_soft_max_deg);
        const bool at_min = std::min(pitch_now, pitch_raw_used) <= imu_pitch_min_deg;
        const bool at_max = std::max(pitch_now, pitch_raw_used) >= imu_pitch_max_deg;
        const bool forbid_negative = encoder_at_max || head_now <= head_enc_soft_min_deg ||
            (pitch_sign < 0.f ? at_max : at_min);
        const bool forbid_positive = encoder_at_min || head_now >= head_enc_soft_max_deg ||
            (pitch_sign < 0.f ? at_min : at_max);
        const auto outward = [&](float delta) {
            return (forbid_negative && delta < 0.f) || (forbid_positive && delta > 0.f);
        };
        if (outward(head_cmd_deg - head_now)) head_cmd_deg = head_now;
        if (outward(head_integral)) head_integral = 0.f;
        // 反馈延迟或换向时，旧位置超前会在速度清零后继续产生同向比例推力。
        // 对高速手动只保留当前编码器位置，避免停顿点继续顶向原方向。
        if (manual && (delayed || reversing)) {
            head_cmd_deg = head_now;
            head_integral = 0.f;
        }
        head_target_deg = head_cmd_deg;
        // 头部速度是最终编码器位置指令的变化率，包含联动前馈和限幅，区别于世界系 pitch_target.rate。
        head_plan_deg_s = dt > 0.f ? (head_cmd_deg - prev_head_cmd) / dt : 0.f;
        neck_plan_deg_s = approaching ? approach_plan : neck_vel_deg_s;

        const bool free_neck = neck_state == NeckState::Free;
        const bool dynamic = free_neck && !neck_recovering && !neck_frozen &&
                             !neck_reversing && !level_paused && dt <= .020f;
        const float neck_rate = dynamic ? neck_plan_deg_s * kBubinDeg2Rad : 0.f;
        const float neck_acc = dynamic && neck_rate != 0.f
            ? std::clamp(neck_ramp.accel, -700.f, 700.f) * kBubinDeg2Rad : 0.f;
        BubinPitch::MitCommand neck_out;
        if (neck_state == NeckState::Hold || neck_state == NeckState::Release) {
            const float trim = neck_state == NeckState::Hold ? neck_hold_trim_nm : 0.f;
            neck_model_nm = gravity_hold_nm + preload_nm + trim;
            neck_integral = 0.f;
            neck_out = BubinPitch::mit_command(0, neck_fb.data.velocity, neck_motor.kd_,
                neck_model_nm, tune.neck_max_torque_nm, neck_integral, 0.f);
        } else {
            const float err = (neck_cmd_deg - neck_actual) * kBubinDeg2Rad;
            const float motion_rate = approaching ? approach_plan * kBubinDeg2Rad : neck_rate;
            const float ff_weight = approaching ? approach_ff : 1.f;
            const float vel = tune.neck_vel_ff * motion_rate * ff_weight;
            const float gravity = tune.neck_gravity_scale * BubinPitch::neck_gravity(neck_fb.data.position);
            const float inertia = std::clamp(tune.neck_accel_ff * neck_acc, -.65f, .65f);
            neck_model_nm = gravity + support_blend * (gravity_hold_nm - gravity)
                          + inertia + tune.neck_friction_ff * std::tanh(motion_rate / .16f) * ff_weight;
            support_blend = std::max(0.f, support_blend - dt / .15f);
            const float p = BubinPitch::tracking_torque(tune.neck_pos_kp * err, motion_rate,
                                                         neck_fb.data.velocity);
            const float damp = free_neck ? tune.neck_damp_nm_s_per_rad * (vel - neck_fb.data.velocity) : 0.f;
            const bool descending = dynamic && neck_key_dir < 0 && now_s - neck_key_time_s <= key_hold_s &&
                                    tune.neck_down_speed_deg_s > 0.f && !encoder_at_min && !encoder_at_max;
            const float bottom_trim = neck_ramp.bottom_trim.update(
                neck_actual - (neck_min_deg + BubinPitch::bottom_margin_deg),
                descending ? neck_plan_deg_s : 0.f, neck_vel_deg, dt);
            const bool low = neck_actual <= neck_min_deg;
            if (low) neck_integral = std::max(0.f, neck_integral);
            // 标称顶位以外，即使接触信号短暂丢失也不恢复满力矩。只限力，不补到判据。
            const bool probing = approaching && (neck_actual >= neck_max_deg ||
                (neck_actual >= contact_window_low_deg && approach_plan == 0.f));
            const float limit = probing ? std::min(tune.neck_max_torque_nm,
                neck_baseline_torque + contact_torque_margin_nm + contact_cap_margin_nm)
                : tune.neck_max_torque_nm;
            const bool freeze_i = (low && err < 0.f) || (approaching && approach_plan == 0.f);
            neck_out = BubinPitch::mit_command(vel, neck_fb.data.velocity, neck_motor.kd_,
                neck_model_nm + p + damp + bottom_trim, limit, neck_integral,
                freeze_i ? 0.f : tune.neck_ki * err * dt, low);
        }

        // 速度前馈混合实际颈速与规划颈速。角度仍跟随实测位移，避免卡住时累计虚假联动。
        // 接触、卸预紧、回平暂停和传感器分歧均不外推颈部运动。
        float follow = dynamic && neck_rate != 0.f
            ? tune.neck_head_ff * (.65f * neck_fb.data.velocity + .35f * neck_rate) : 0.f;
        if (approaching && approach_plan > 0.f && neck_vel_deg > contact_vel_deg_s) {
            // 切换到接近段时颈部仍在动。逐渐撤掉规划项，保留实测跟随，
            // 低速时不允许规划项单独带动头部，停顿和接触确认时立即撤掉联动。
            const float measured = std::min(neck_vel_deg, neck_approach_entry_deg_s);
            const float plan = std::min(approach_plan, 1.5f * measured);
            follow = tune.neck_head_ff * (measured + .35f * approach_ff * (plan - measured))
                   * kBubinDeg2Rad;
        }
        const float head_request = follow + pitch_sign * (world_rate + correction) * kBubinDeg2Rad;
        const bool blocked = pitch_target.suspended || level_paused || outward(head_request) ||
            (manual && (delayed || reversing)) ||
            (head_request < 0 && head_cmd_deg <= head_enc_soft_min_deg) ||
            (head_request > 0 && head_cmd_deg >= head_enc_soft_max_deg);
        // 制动区优先于斜坡。不能让前一拍较大的速度绕过本拍的姿态限速。
        const float max_rate_deg = manual ? tune.head_jog_speed_deg_s
            : pitch_slow ? std::min(head_filtered_speed_deg_s, head_follow_rate_rad_s * kBubinRad2Deg)
                         : head_follow_rate_rad_s * kBubinRad2Deg;
        const float max_rate = max_rate_deg * kBubinDeg2Rad;
        const float max_step = limit_head_step(std::copysign(max_rate, head_request) * dt * kBubinRad2Deg);
        const float head_limit = std::abs(max_step) * kBubinDeg2Rad / dt;
        const float slope = std::abs(head_request) > std::abs(head_ref.rate) ? accel : decel;
        head_ref.update(blocked ? 0.f : head_request,
                        manual ? slope*kBubinDeg2Rad : head_follow_accel_rad_s2, dt, head_limit);
        const float head_vel = (manual ? tune.head_vel_ff : head_follow_vel_ff) * head_ref.rate;
        const float head_acc_torque = blocked ? 0.f : std::clamp(
            tune.head_accel_ff * head_ref.accel + tune.head_neck_accel_ff * neck_acc, -.10f, .10f);
        head_model_nm = tune.head_gravity_scale * BubinPitch::head_gravity(neck_fb.data.position)
                      + head_acc_torque + tune.head_friction_ff * std::tanh(head_ref.rate / .16f);
        // 拨弹电机反作用力矩前馈：系数符号与大小由 GUI 实车标定，默认 0 不启用。
        const float head_trigger_ff_nm = std::clamp(
            tune.head_trigger_ff * trigger_torque, -2.0f, 2.0f);
        const float head_err_rad = (head_cmd_deg - head_now) * kBubinDeg2Rad;
        // 速度指令较大时将部分阻尼移到软件，保留总增益和 5 N·m 合力矩限制。
        // 低速、停止和其它模式仍使用完整的电机本地 Kd。
        head_command_kd = head_motor.kd_;
        if (manual && std::abs(head_vel) > 0.f) {
            head_command_kd = std::min(head_motor.kd_, std::max(head_jog_min_kd,
                (head_max_torque_nm - .03f) / std::abs(head_vel)));
        }
        const float damp = tune.head_damp_nm_s_per_rad + (head_motor.kd_ - head_command_kd);
        float head_p = tune.head_pos_kp * head_err_rad;
        if (manual && head_p * head_vel > 0.f) {
            // 高速跟踪时，位置超前会和 MIT 速度叠加，实际速度接近满杆时撤掉同向比例推力。
            const float closing = std::copysign(1.f, head_vel) * head_fb.data.velocity;
            const float remaining = tune.head_jog_speed_deg_s * kBubinDeg2Rad - closing;
            head_p *= std::clamp(remaining / 2.f, 0.f, 1.f);
        }
        const float head_pd = head_p + damp * (head_vel - head_fb.data.velocity);
        const auto head_out = BubinPitch::mit_command(head_vel, head_fb.data.velocity, head_command_kd,
            head_model_nm + head_pd + head_trigger_ff_nm, tune.head_max_torque_nm, head_integral,
            tune.head_ki * head_err_rad * dt, forbid_negative, forbid_positive);
        neck_tff_log = neck_out.tff;
        head_tff_log = head_out.tff;
        neck_mit_vel_rad_s = neck_out.velocity;
        head_mit_vel_rad_s = head_out.velocity;
        neck_tau_est_nm = neck_out.estimated;
        head_tau_est_nm = head_out.estimated;
        if (!std::isfinite(neck_tau_est_nm) || !std::isfinite(head_tau_est_nm)) {
            bubin_lock("Pitch 合成力矩无效");
            return;
        }
        neck_motor.set_pos_vel(0.f, neck_mit_vel_rad_s, neck_tff_log);
        using Timed = Hardware::DMMotor::TimedDamping;
        std::optional<Timed> timing;
        if (manual) timing = Timed{head_command_kd, oldest + std::chrono::milliseconds(16)};
        head_motor.set_pos_vel(0.f, head_mit_vel_rad_s, head_tff_log, timing);

        // 普通 B 模式的角速度反馈来自 IMU。归位和旧整定保留 MIT 相对速度阻尼。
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
            yaw_cmd_deg = bubin_approach(yaw_cmd_deg, yaw_target_deg,
                                         yaw_home_speed_deg_s * std::min(dt, 0.010f));
        }
        if (world && !robot_set->yaw_sweep.enabled && !robot_set->wheel_bench.enabled) {
            if (!yaw_motor.set_mit_torque(yaw_loop.tff, yaw_fb.received))
                bubin_lock("ID7 串级力矩指令无效或反馈超时");
            return;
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
        const bool iok = sample.has_gyro && sample.has_quat;
        const auto yfb = yaw_motor.feedback();
        const float pitch_deg = sample.pitch * kBubinRad2Deg;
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
            robot_set->bubin_head_target_deg = head_target_deg;
            robot_set->bubin_head_cmd_deg = head_cmd_deg;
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
            robot_set->bubin_neck_hold_trim_nm = neck_hold_trim_nm;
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

    void GimbalT::bubin_tick(float dt) {
        using namespace Config::Bubin;
        const bool cascade = yaw_world_control && !robot_set->yaw_sweep.enabled && !robot_set->wheel_bench.enabled;
        sample = imu.snapshot(cascade ? .05f : imu_timeout_s);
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
            bubin_update_world_yaw(dt);
            bubin_update_pitch_filt(dt);
        }

        const auto rc = bubin_read_rc();
        float ch0 = rc.ch0, ch1 = rc.ch1;
        const int s1 = rc.s1, s2 = rc.s2;
        const auto rc_now_ms = bubin_steady_ms();
        const bool rc_ok = rc.fresh(rc_now_ms, rc_timeout_ms);
        // 100 ms 是总机失联锁机窗口。高速头部单独使用更短的输入租约，
        // 防止控制线程继续复用旧满杆帧走完一段明显行程。
        if (!rc.fresh(rc_now_ms, head_manual_rc_timeout_ms)) ch1 = 0;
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
                    robot_set->bubin_rc.valid ? robot_set->bubin_rc.rx_ms : 0, csv_log.healthy()});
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
        const bool pv = sample.has_gyro && sample.has_quat;
        if (pv) pitch_deg = sample.pitch * kBubinRad2Deg;
        const float pitch_filt_deg =
            (pitch_filt_valid ? pitch_filt_rad : sample.pitch) * kBubinRad2Deg;
        const float pitch_rate_deg = pitch_filt_valid ? pitch_rate_deg_s : 0.0f;
        const char *state_txt = bubin_state == BubinState::Locked ? "locked" :
                                bubin_state == BubinState::Drive ? "drive" : "hold";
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
                  << "," << head_target_deg << "," << head_cmd_deg
                  << "," << hfb.data.torque << "," << static_cast<int>(hfb.raw.status)
                  << "," << yfb.data.position * kBubinRad2Deg
                  << "," << bubin_yaw_rel_deg()
                  << "," << yaw_target_deg << "," << yaw_cmd_deg << "," << yfb.data.torque
                  << "," << (pv ? pitch_deg : 0.0f)
                  << "," << gravity_hold_nm << "," << preload_nm << "," << neck_hold_trim_nm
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
                  << "," << pitch_target.deg << "," << pitch_target.suspended << "," << level_paused
                  << "," << neck_plan_deg_s << "," << neck_ramp.accel
                  << "," << nfb.data.velocity * kBubinRad2Deg << "," << hfb.data.velocity * kBubinRad2Deg
                  << "," << neck_integral << "," << head_integral << "," << neck_tff_log << "," << head_tff_log
                  << "," << pitch_target.weight << "," << pitch_target.rate << "," << csv_log.dropped()
                  << "," << head_plan_deg_s << "," << tune.neck_head_ff << "," << tune.neck_damp_nm_s_per_rad
                  << "," << tune.neck_down_speed_deg_s << "," << tune.neck_down_accel_deg_s2
                  << "," << tune.neck_bottom_zone_deg
                  << "," << neck_mit_vel_rad_s * kBubinRad2Deg << "," << head_mit_vel_rad_s * kBubinRad2Deg
                  << "," << neck_tau_est_nm << "," << head_tau_est_nm
                  << "," << neck_model_nm << "," << head_model_nm
                  << "," << tune.neck_vel_ff << "," << tune.neck_gravity_scale
                  << "," << tune.neck_accel_ff << "," << tune.neck_friction_ff
                  << "," << tune.head_vel_ff << "," << tune.head_gravity_scale
                  << "," << tune.head_accel_ff << "," << tune.head_friction_ff << "," << tune.head_neck_accel_ff
                  << "," << tune.neck_speed_deg_s << "," << tune.neck_accel_deg_s2
                  << "," << sweep.local << "," << (!sweep.enabled && !robot_set->wheel_bench.enabled)
                  << "," << cascade.active << "," << cascade.ready << "," << cascade.phase
                  << "," << (cascade.phase == cascade.waiting ? cascade.pending : cascade.goal)
                  << "," << cascade.stick_rate << "," << cascade.rate_error << "," << cascade.saturated
                  << std::setprecision(6) << "," << tune.yaw_angle_kp << "," << tune.yaw_angle_ki << "," << tune.yaw_angle_kd
                  << "," << tune.yaw_rate_kp << "," << tune.yaw_rate_ki << "," << tune.yaw_rate_kd
                  << "," << tune.yaw_rate_limit << "," << tune.yaw_tau_limit
                  << "," << cascade.release.active() << "," << follow_w
                  << "," << cascade.release.limit(Config::Bubin::yaw_rel_base(cascade.drive_guard),
                                                  Config::Bubin::yaw_release_trip_deg_s)
                  << "," << cascade.release.over_ms
                  << "," << cascade.angle_integral << "," << cascade.angle_d << "," << cascade.rate_d_nm
                  << "," << Config::Bubin::yaw_rel_base(cascade.drive_guard)
                  << "," << cascade.osc_amp << "," << cascade.osc_period << "," << cascade.osc_center
                  << "," << cascade.osc_ff << "," << cascade.rel_limited
                  << "," << cascade.rotor.diff << "," << cascade.rotor.diff_valid
                  << "," << cascade.rotor.predicted << "," << cascade.rel_budget
                  << "," << cascade.torque_scale << "," << cascade.output_limit
                  << "," << cascade.reverse_brake << "," << cascade.follow_scale()
                  << "," << lock_trip << "," << lock_world << "," << lock_pred
                  << "," << lock_diff << "," << lock_diff_valid << "," << lock_count
                  << "," << pitch_request_deg_s << "," << tune.head_jog_speed_deg_s
                  << "," << tune.head_accel_deg_s2 << "," << tune.head_decel_deg_s2
                  << "," << head_command_kd << "," << pitch_slow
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
                             "pitch_slow,last_lock_reason\n";
                csv_log.push(std::move(bubin_csv).str());
                std::printf("日志 CSV: %s\n", fname);
            }
        }
        while (true) {
            const auto tic = std::chrono::steady_clock::now();
            const double now = std::chrono::duration_cast<std::chrono::duration<double>>(tic - t0).count();
            const double dt_d = std::clamp(now - now_s, 0.0, 0.05);
            now_s = now;
            bubin_tick(static_cast<float>(dt_d > 0.0 ? dt_d : 0.005));
            bubin_publish_telemetry();
            bubin_show();
            if (now_s - last_csv_s >= Config::Bubin::log_period_s) {
                // 以绝对周期调度，控制线程偶尔延迟时不补写重复样本。
                last_csv_s = now_s - last_csv_s >= 2 * Config::Bubin::log_period_s
                    ? now_s : last_csv_s + Config::Bubin::log_period_s;
                bubin_write_csv();
            }
            const auto period = std::chrono::milliseconds(5);
            const auto elapsed = std::chrono::steady_clock::now() - tic;
            if (elapsed < period) {
                std::this_thread::sleep_for(period - elapsed);
            }
        }
    }
#endif  // CONFIG_BUBIN

}  // namespace Gimbal
