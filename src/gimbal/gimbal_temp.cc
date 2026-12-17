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
        while (!(!imu.offline() && imu.has_quat && !neck_motor.offline() &&
                 !head_motor.offline() && !yaw_motor.offline())) {
            if (std::chrono::steady_clock::now() - t0 > std::chrono::seconds(3)) {
                LOG_ERR("Gimbal bubin init timeout: imu=%d quat=%d neck=%d head=%d yaw=%d\n",
                        imu.offline(), imu.has_quat, neck_motor.offline(), head_motor.offline(),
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
        if (imu.offline() || !imu.has_quat) {
            return false;
        }
        pitch_deg = imu.pitch * kBubinRad2Deg;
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
        if (imu.offline() || !imu.has_gyro) {
            return;
        }
        for (int i = 0; i < 3; ++i) {
            if (!std::isfinite(imu.gyro[i])) {
                return;
            }
            gyro_bias_sum[i] += imu.gyro[i];
        }
        ++gyro_bias_n;
    }

    void GimbalT::bubin_finish_bias() {
        if (gyro_bias_n >= 10) {
            for (int i = 0; i < 3; ++i) {
                gyro_bias[i] = gyro_bias_sum[i] / static_cast<float>(gyro_bias_n);
            }
        } else {
            gyro_bias[0] = gyro_bias[1] = gyro_bias[2] = 0.0f;
            bubin_log("警告：陀螺零偏样本不足(%d)，按 0 处理", gyro_bias_n);
        }
        gyro_bias_ready = true;
        bubin_log("陀螺零偏标定完成：x=%+.3f y=%+.3f z=%+.3f°/s (%d 样本)",
                  gyro_bias[0] * kBubinRad2Deg, gyro_bias[1] * kBubinRad2Deg,
                  gyro_bias[2] * kBubinRad2Deg, gyro_bias_n);
    }

    float GimbalT::bubin_guard_head_delta(float delta_deg) const {
        float pitch_deg = 0.0f;
        if (!bubin_imu_pitch_deg(pitch_deg)) {
            return 0.0f;
        }
        const float dir = Config::Bubin::pitch_sign * delta_deg;
        if (dir > 0.0f && pitch_deg >= Config::Bubin::imu_pitch_max_deg) {
            return 0.0f;
        }
        if (dir < 0.0f && pitch_deg <= Config::Bubin::imu_pitch_min_deg) {
            return 0.0f;
        }
        return delta_deg;
    }

    void GimbalT::bubin_lock(const char *reason) {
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
        gyro_bias_ready = false;
        centered_since_s = -1.0;
        enable_deadline_s = -1.0;
        yaw_freeze = false;
        yaw_freeze_deg = 0.0f;
        yaw_external = true;
        yaw_target_deg = 0.0f;
        yaw_cmd_deg = 0.0f;
        yaw_integral = 0.0f;
        yaw_key_dir = 0;
        yaw_vel_deg_s = 0.0f;
        head_key_dir = 0;
        head_vel_deg_s = 0.0f;
        head_integral = 0.0f;
        neck_key_dir = 0;
        neck_vel_deg_s = 0.0f;
        neck_integral = 0.0f;
        neck_baseline_valid = false;
        contact_since_s = -1.0;
        gravity_hold_nm = 0.0f;
        preload_nm = 0.0f;
        level_paused = false;
        neck_frozen = false;
        prev_hold = false;
        gyro_wz_filt_valid = false;
        yaw_world_valid = false;
        if (robot_set) {
            std::lock_guard lock(robot_set->bubin_mtx);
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
        if (imu.offline() || !imu.has_quat) {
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
        neck_lo_deg = std::min(neck_min_deg, neck_now);
        prev_neck_cmd_deg = neck_cmd_deg;
        head_cmd_deg = head_now;
        head_target_deg = head_now;
        pitch_target_rad = 0.0f;
        mode = 'A';
        neck_state = NeckState::Free;
        neck_baseline_valid = false;
        contact_since_s = -1.0;
        gravity_hold_nm = 0.0f;
        preload_nm = 0.0f;
        level_paused = false;
        neck_integral = 0.0f;
        head_integral = 0.0f;
        yaw_integral = 0.0f;
        neck_key_dir = 0;
        neck_vel_deg_s = 0.0f;
        head_key_dir = 0;
        head_vel_deg_s = 0.0f;
        yaw_key_dir = 0;
        yaw_vel_deg_s = 0.0f;
        yaw_external = true;
        yaw_freeze = true;
        homing_step = HomingStep::Raise;
        homing = true;
        prev_hold = false;
        neck_frozen = false;
        yaw_freeze_deg = yaw_rel_now;
        yaw_target_deg = yaw_rel_now;
        yaw_cmd_deg = yaw_rel_now;
        gyro_wz_filt_valid = false;
        yaw_world_deg = imu.yaw * kBubinRad2Deg;
        yaw_world_valid = true;

        neck_motor.enable();
        head_motor.enable();
        yaw_motor.enable();
        enable_deadline_s = now_s + enable_timeout_s;
        bubin_log("整机就绪：已使能，开始自动归位（先抬颈部到顶位预紧，再转 yaw 到零点；"
                  "当前 yaw 相对角 %+.2f°，世界 yaw %+.2f°）",
                  yaw_rel_now, yaw_world_deg);
        return true;
    }

    void GimbalT::bubin_update_rc(float &ch0, float &ch1, float &ch2, float &ch3,
                                  int &s1, int &s2, bool &rc_ok) {
        Robot::Robot_set::Bubin_rc_snapshot rc{};
        {
            std::lock_guard lock(robot_set->bubin_mtx);
            rc = robot_set->bubin_rc;
        }
        ch0 = static_cast<float>(rc.ch0);
        ch1 = static_cast<float>(rc.ch1);
        ch2 = static_cast<float>(rc.ch2);
        ch3 = static_cast<float>(rc.ch3);
        s1 = rc.s1;
        s2 = rc.s2;
        const uint64_t now_ms = bubin_steady_ms();
        rc_ok = rc.valid && rc.rx_ms > 0 && now_ms >= rc.rx_ms &&
                (now_ms - rc.rx_ms) <
                    static_cast<uint64_t>(Config::Bubin::rc_timeout_s * 1000.0f);
    }

    void GimbalT::bubin_homing_step(float dt) {
        using namespace Config::Bubin;
        head_key_dir = 0;
        head_vel_deg_s = 0.0f;
        yaw_external = true;
        yaw_key_dir = 0;
        yaw_vel_deg_s = 0.0f;
        yaw_freeze = true;
        if (homing_step == HomingStep::Raise) {
            if (neck_state == NeckState::Free) {
                neck_key_dir = 1;
                neck_key_time_s = now_s;
            } else if (neck_state == NeckState::Approach) {
                neck_key_dir = 0;
            } else if (neck_state == NeckState::Hold) {
                neck_key_dir = 0;
                homing_step = HomingStep::YawZero;
                bubin_log("归位①完成：颈部到顶并预紧保持，开始旋转 yaw 到零点");
            } else {
                neck_key_dir = 0;
            }
        } else if (homing_step == HomingStep::YawZero) {
            neck_key_dir = 0;
            yaw_target_deg = bubin_approach(yaw_target_deg, 0.0f, yaw_home_speed_deg_s * dt);
            const float rel = bubin_yaw_rel_deg();
            if (std::abs(rel) < 0.5f && std::abs(yaw_target_deg) < 0.2f) {
                homing_step = HomingStep::Idle;
                homing = false;
                yaw_freeze = false;
                yaw_target_deg = 0.0f;
                prev_hold = false;
                bubin_log("归位②完成：yaw 回到零点（相对 %+.2f°），归位结束", rel);
            }
        }
    }

    void GimbalT::bubin_apply_controls(float ch0, float ch1, float ch2, float ch3,
                                       int s1, int s2, float dt) {
        (void)ch0;
        (void)ch2;
        (void)ch3;
        using namespace Config::Bubin;
        if (!armed) {
            return;
        }
        yaw_external = true;
        if (homing) {
            bubin_homing_step(dt);
            return;
        }
        // S1 高=射击时脖子冻结；S2 高=暂不处理也冻结当前姿势
        if (s1 == S1_UP || s2 == S2_UP) {
            yaw_freeze = false;
            if (neck_state == NeckState::Approach) {
                neck_state = NeckState::Free;
                contact_since_s = -1.0;
                neck_cmd_deg = bubin_neck_deg();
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
                    neck_cmd_deg = actual;
                    neck_target_deg = actual;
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
                yaw_freeze = false;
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
                yaw_freeze = false;
                if (mode == 'B' || neck_state == NeckState::Hold ||
                    neck_state == NeckState::Approach) {
                    if (neck_state == NeckState::Hold || mode == 'B') {
                        mode = 'A';
                        neck_state = NeckState::Release;
                        release_start_s = now_s;
                        release_from_preload = preload_nm;
                        neck_integral = 0.0f;
                        yaw_target_deg = 0.0f;
                        neck_key_dir = 0;
                        neck_vel_deg_s = 0.0f;
                        head_key_dir = 0;
                        head_vel_deg_s = 0.0f;
                        bubin_log("卸除预紧张力矩（%+.2f N·m，%.1fs），随后缓慢下降",
                                  release_from_preload, release_time_s);
                    } else if (neck_state == NeckState::Approach) {
                        neck_state = NeckState::Free;
                        contact_since_s = -1.0;
                        neck_cmd_deg = bubin_neck_deg();
                        neck_target_deg = neck_cmd_deg;
                        neck_key_dir = 0;
                        neck_vel_deg_s = 0.0f;
                        bubin_log("取消低速接近，回模式A（位置保持）");
                    }
                }
                if (neck_state == NeckState::Free) {
                    if (neck_cmd_deg > neck_lo_deg + 0.1f) {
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
        // ch1 右杆上下：模式B到位后手动控制 4310 抬头/低头
        if (is_mode_b_ready) {
            const float a = bubin_axis(ch1);
            if (std::abs(a) > 0.0f) {
                // ch1>0 往上推 = 抬头（4310 角度减小）；head_demo dir: -1=抬头, +1=低头
                head_key_dir = (a > 0.0f) ? -1 : 1;
                head_key_time_s = now_s;
                head_jog_speed_deg_s = Config::Bubin::head_jog_speed_deg_s * std::abs(a);
            } else {
                head_key_dir = 0;
            }
        } else {
            head_key_dir = 0;
        }

        // yaw 4310：模式B下用编码器锁相对 0（不做 IMU 世界 yaw 外环）
        yaw_key_dir = 0;
        yaw_vel_deg_s = 0.0f;
        if (is_mode_b_ready) {
            if (!prev_hold) {
                prev_hold = true;
                bubin_log("模式B到位：yaw 编码器锁 0，ch0 直接控制底盘转向");
            }
            yaw_target_deg = 0.0f;
        } else {
            prev_hold = false;
        }
    }

    void GimbalT::bubin_demo_tick(float dt) {
        using namespace Config::Bubin;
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
        // 安全保护（与 Python Demo.check_safety 对齐）
        const bool enabling = enable_deadline_s >= 0.0;
        {
            auto check_motor = [&](Hardware::DMMotor &motor, float vel_limit_deg,
                                   const char *name) -> bool {
                const auto fb = motor.feedback();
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
                if (std::abs(fb.data.torque) > torque_limit_nm) {
                    std::snprintf(buf, sizeof(buf), "%s 力矩 %.2f N·m 超限", name, fb.data.torque);
                    bubin_lock(buf);
                    return false;
                }
                if (std::abs(fb.data.velocity) * kBubinRad2Deg > vel_limit_deg) {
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
            if (!check_motor(neck_motor, vel_limit_deg_s, "颈部4340") ||
                !check_motor(head_motor, vel_limit_deg_s, "头部4310") ||
                !check_motor(yaw_motor, yaw_vel_limit_deg_s, "云台yaw4310")) {
                return;
            }
            if (imu.offline() || !imu.has_quat) {
                bubin_lock("IMU 数据超时（使能后头部限位和水平闭环都需要 IMU）");
                return;
            }
        }

        const auto neck_fb = neck_motor.feedback();
        const auto head_fb = head_motor.feedback();
        const auto yaw_fb = yaw_motor.feedback();
        const float neck_actual = neck_fb.data.position * kBubinRad2Deg;
        const float neck_vel_deg = neck_fb.data.velocity * kBubinRad2Deg;
        const float old_neck_cmd = neck_cmd_deg;
        float neck_tff = 0.0f;

        // 模式 A：脖子抬到顶位前，IMU pitch 必须保持在目标（水平）附近
        float pitch_now = 0.0f;
        const bool pitch_valid = bubin_imu_pitch_deg(pitch_now);
        float pitch_err_deg = 0.0f;
        bool level_ok = true;
        if (mode == 'A' && pitch_valid) {
            pitch_err_deg = pitch_target_rad * kBubinRad2Deg - pitch_now;
            level_ok = std::abs(pitch_err_deg) <= pitch_level_tol_deg;
        }

        if (neck_state == NeckState::Free) {
            const bool neck_key_active = (now_s - neck_key_time_s) <= key_hold_s && neck_key_dir != 0;
            const bool moving_up = neck_key_active && neck_key_dir > 0;
            float desired_vel = neck_key_active ? neck_key_dir * neck_speed_deg_s : 0.0f;
            if (moving_up && !level_ok) {
                if (!level_paused) {
                    bubin_log("IMU pitch 偏差 %+.2f° 超过 ±%.1f°，暂停抬脖子等待头部回平",
                              pitch_err_deg, pitch_level_tol_deg);
                    level_paused = true;
                }
                desired_vel = 0.0f;
            } else if (level_paused && level_ok) {
                bubin_log("IMU pitch 回到水平范围，继续");
                level_paused = false;
            }
            neck_vel_deg_s = bubin_approach(neck_vel_deg_s, desired_vel,
                                            neck_accel_deg_s2 * dt);
            if (neck_vel_deg_s != 0.0f) {
                const float new_cmd = std::clamp(neck_cmd_deg + neck_vel_deg_s * dt,
                                                 neck_lo_deg, neck_max_deg);
                if (new_cmd == neck_cmd_deg) {
                    neck_vel_deg_s = 0.0f;
                }
                neck_cmd_deg = new_cmd;
            }
            neck_target_deg = neck_cmd_deg;
            if (((neck_vel_deg_s > 0.0f) || moving_up) &&
                neck_cmd_deg >= neck_slow_zone_deg - 0.05f) {
                neck_state = NeckState::Approach;
                neck_vel_deg_s = 0.0f;
                neck_key_dir = 0;
                neck_cmd_deg = std::min(neck_cmd_deg, neck_max_deg);
                neck_target_deg = neck_max_deg;
                neck_baseline_valid = false;
                contact_since_s = -1.0;
                bubin_log("进入低速接近：目标顶位 %+.2f°，限速 %.1f°/s，力矩上限 %.1f N·m",
                          neck_max_deg, neck_approach_deg_s, neck_max_torque_nm);
            }
        }
        if (neck_state == NeckState::Approach) {
            if (!level_ok) {
                if (!level_paused) {
                    bubin_log("IMU pitch 偏差 %+.2f° 超过 ±%.1f°，暂停接近限位等待头部回平",
                              pitch_err_deg, pitch_level_tol_deg);
                    level_paused = true;
                }
                contact_since_s = -1.0;
            } else {
                if (level_paused) {
                    bubin_log("IMU pitch 回到水平范围，继续接近");
                    level_paused = false;
                }
                neck_cmd_deg = bubin_approach(neck_cmd_deg, neck_approach_target_deg,
                                              neck_approach_deg_s * dt);
            }
            const float fb_tau = neck_fb.data.torque;
            if (neck_actual < contact_window_low_deg) {
                if (!neck_baseline_valid) {
                    neck_baseline_torque = fb_tau;
                    neck_baseline_valid = true;
                } else {
                    neck_baseline_torque += 0.1f * (fb_tau - neck_baseline_torque);
                }
            } else if (!neck_baseline_valid) {
                neck_baseline_torque = fb_tau;
                neck_baseline_valid = true;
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
                    gravity_hold_nm = base;
                    preload_nm = preload_torque_nm;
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
        } else if (neck_state == NeckState::Release) {
            const float elapsed = static_cast<float>(now_s - release_start_s);
            const float ratio = std::clamp(1.0f - elapsed / release_time_s, 0.0f, 1.0f);
            preload_nm = release_from_preload * ratio;
            if (elapsed >= release_time_s) {
                preload_nm = 0.0f;
                neck_state = NeckState::Free;
                mode = 'A';
                neck_cmd_deg = neck_actual;
                neck_target_deg = neck_actual;
                neck_vel_deg_s = 0.0f;
                neck_key_dir = 0;
                bubin_log("预紧已卸除，回模式A（位置保持）");
            }
        }

        // 头部模式逻辑
        if (mode == 'A') {
            float delta_head = neck_head_ff * (neck_cmd_deg - old_neck_cmd);
            if (pitch_valid) {
                const float err_deg = pitch_target_rad * kBubinRad2Deg - pitch_now;
                const float rate = std::clamp(
                    pitch_sign * head_imu_kp * err_deg,
                    -head_imu_max_deg_s, head_imu_max_deg_s);
                delta_head += rate * dt;
            }
            head_cmd_deg += bubin_guard_head_delta(delta_head);
            head_cmd_deg = std::clamp(head_cmd_deg, head_enc_soft_min_deg, head_enc_soft_max_deg);
            head_target_deg = head_cmd_deg;
            head_key_dir = 0;
            head_vel_deg_s = 0.0f;
        } else {
            const bool key_active = (now_s - head_key_time_s) <= key_hold_s && head_key_dir != 0;
            const float desired_vel = key_active ? head_key_dir * head_jog_speed_deg_s : 0.0f;
            head_vel_deg_s = bubin_approach(head_vel_deg_s, desired_vel, head_accel_deg_s2 * dt);
            const float step = head_vel_deg_s * dt;
            const float allowed = bubin_guard_head_delta(step);
            if (allowed != step) {
                head_vel_deg_s = 0.0f;
            }
            head_cmd_deg += allowed;
            head_cmd_deg = std::clamp(head_cmd_deg, head_enc_soft_min_deg, head_enc_soft_max_deg);
            head_target_deg = head_cmd_deg;
            const float head_now_deg = head_fb.data.position * kBubinRad2Deg;
            if (pitch_valid) {
                if (pitch_now <= imu_pitch_min_deg && head_cmd_deg > head_now_deg) {
                    head_cmd_deg = head_now_deg;
                    head_target_deg = head_now_deg;
                    head_vel_deg_s = 0.0f;
                } else if (pitch_now >= imu_pitch_max_deg && head_cmd_deg < head_now_deg) {
                    head_cmd_deg = head_now_deg;
                    head_target_deg = head_now_deg;
                    head_vel_deg_s = 0.0f;
                }
            }
        }

        // 软件力矩限幅：MIT 帧 kp=0、kd=1.5，t_ff = Kp*误差 (+ 重力/预紧)
        if (neck_state == NeckState::Hold || neck_state == NeckState::Release) {
            neck_tff = std::clamp(gravity_hold_nm + preload_nm,
                                  -neck_max_torque_nm, neck_max_torque_nm);
        } else {
            const float neck_err_rad = neck_cmd_deg * kBubinDeg2Rad - neck_fb.data.position;
            const float neck_p = neck_pos_kp * neck_err_rad;
            const float neck_raw = neck_p + neck_integral;
            if (std::abs(neck_raw) <= neck_max_torque_nm || neck_raw * neck_err_rad <= 0.0f) {
                neck_integral = std::clamp(neck_integral + neck_ki * neck_err_rad * dt,
                                           -neck_max_torque_nm, neck_max_torque_nm);
            }
            neck_tff = std::clamp(neck_p + neck_integral,
                                  -neck_max_torque_nm, neck_max_torque_nm);
        }
        const float head_err_rad = head_cmd_deg * kBubinDeg2Rad - head_fb.data.position;
        const float head_p = head_pos_kp * head_err_rad;
        const float head_raw = head_p + head_integral;
        if (std::abs(head_raw) <= head_max_torque_nm || head_raw * head_err_rad <= 0.0f) {
            head_integral = std::clamp(head_integral + head_ki * head_err_rad * dt,
                                       -head_max_torque_nm, head_max_torque_nm);
        }
        const float head_tff = std::clamp(head_p + head_integral,
                                          -head_max_torque_nm, head_max_torque_nm);
        neck_motor.set_pos_vel(0.0f, 0.0f, neck_tff);
        head_motor.set_pos_vel(0.0f, 0.0f, head_tff);

        // 云台 yaw 控制：只有模式 B 允许转，其余时间目标保持 0
        if (mode != 'B') {
            yaw_target_deg = yaw_freeze ? yaw_freeze_deg : 0.0f;
            yaw_vel_deg_s = 0.0f;
            yaw_key_dir = 0;
        } else if (!yaw_external) {
            const bool key_active = (now_s - yaw_key_time_s) <= key_hold_s && yaw_key_dir != 0;
            const float desired_vel = key_active ? yaw_key_dir * yaw_speed_deg_s : 0.0f;
            yaw_vel_deg_s = bubin_approach(yaw_vel_deg_s, desired_vel, 300.0f * dt);
            yaw_target_deg += yaw_vel_deg_s * dt;
        }
        yaw_cmd_deg = bubin_approach(yaw_cmd_deg, yaw_target_deg, yaw_speed_deg_s * dt);
        const float yaw_target_rad = (yaw_cmd_deg + yaw_zero_deg) * kBubinDeg2Rad;
        const float yaw_err_rad = yaw_target_rad - yaw_fb.data.position;
        const float yaw_p = yaw_pos_kp * yaw_err_rad;
        const float yaw_raw = yaw_p + yaw_integral;
        if (std::abs(yaw_raw) <= yaw_max_torque_nm || yaw_raw * yaw_err_rad <= 0.0f) {
            yaw_integral = std::clamp(yaw_integral + yaw_ki * yaw_err_rad * dt,
                                      -yaw_max_torque_nm, yaw_max_torque_nm);
        }
        const float yaw_tff = std::clamp(yaw_p + yaw_integral,
                                         -yaw_max_torque_nm, yaw_max_torque_nm);
        yaw_motor.set_pos_vel(0.0f, 0.0f, yaw_tff);
    }

    void GimbalT::bubin_publish_shared() {
        Robot::Robot_set::Bubin_rc_snapshot rc{};
        {
            std::lock_guard lock(robot_set->bubin_mtx);
            rc = robot_set->bubin_rc;
        }
        const uint64_t now_ms = bubin_steady_ms();
        const bool rc_ok = rc.valid && rc.rx_ms > 0 && now_ms >= rc.rx_ms &&
                           (now_ms - rc.rx_ms) <
                               static_cast<uint64_t>(Config::Bubin::rc_timeout_s * 1000.0f);
        const bool drive = (bubin_state == BubinState::Drive) && armed && !homing;
        const bool shoot_allowed = armed && !homing && rc_ok;
        const bool fire = shoot_allowed && rc.s1 == S1_UP;
        const float rel_rad = bubin_yaw_rel_deg() * kBubinDeg2Rad;
        {
            std::lock_guard lock(robot_set->bubin_mtx);
            robot_set->bubin_armed = armed;
            robot_set->bubin_homing = homing;
            robot_set->bubin_drive = drive;
            robot_set->bubin_shoot_allowed = shoot_allowed;
            robot_set->bubin_fire = fire;
            robot_set->gimbalT_1_yaw_reletive = rel_rad;
        }
    }

    void GimbalT::bubin_tick(float dt) {
        using namespace Config::Bubin;
        // 其他线程请求的故障保护
        bool fault = false;
        std::string fault_reason;
        {
            std::lock_guard lock(robot_set->bubin_mtx);
            fault = robot_set->bubin_fault;
            if (fault) {
                fault_reason = robot_set->bubin_fault_reason;
                robot_set->bubin_fault = false;
                robot_set->bubin_fault_reason.clear();
            }
        }
        if (fault) {
            bubin_lock(fault_reason.empty() ? "保护停机" : fault_reason.c_str());
            return;
        }

        float ch0 = 0, ch1 = 0, ch2 = 0, ch3 = 0;
        int s1 = 0, s2 = 0;
        bool rc_ok = false;
        bubin_update_rc(ch0, ch1, ch2, ch3, s1, s2, rc_ok);

        // 状态机（对应 Python Robot.update_state）
        BubinState requested = BubinState::Locked;
        if (!rc_ok) {
            requested = BubinState::Locked;
        } else if (s2 == S2_UP) {
            requested = armed ? BubinState::Hold : BubinState::Locked;
        } else if (!armed) {
            const bool centered = std::abs(ch0) <= rc_deadband &&
                                  std::abs(ch1) <= rc_deadband &&
                                  std::abs(ch2) <= rc_deadband &&
                                  std::abs(ch3) <= rc_deadband;
            if (!centered) {
                centered_since_s = -1.0;
                bubin_reset_bias_accum();
                requested = BubinState::Locked;
            } else {
                if (centered_since_s < 0.0) {
                    centered_since_s = now_s;
                    bubin_reset_bias_accum();
                }
                bubin_collect_bias();
                if (now_s - centered_since_s >= neutral_hold_s) {
                    bubin_finish_bias();
                    armed = true;
                }
                requested = armed ? BubinState::Drive : BubinState::Locked;
            }
        } else {
            centered_since_s = -1.0;
            requested = BubinState::Drive;
        }

        if (requested != bubin_state) {
            if (requested == BubinState::Locked) {
                bubin_lock(rc_ok ? "遥控状态不满足/掉线" : "遥控掉线/无效");
                return;
            }
            if (bubin_state == BubinState::Locked &&
                (requested == BubinState::Drive || requested == BubinState::Hold)) {
                if (bubin_try_arm()) {
                    bubin_state = requested;
                    bubin_log("进入状态: %s", requested == BubinState::Drive ? "drive" : "hold");
                } else {
                    armed = false;
                    centered_since_s = -1.0;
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
            bubin_apply_controls(ch0, ch1, ch2, ch3, s1, s2, dt);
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
                                 "颈%+.1f° τ%+.2f %c/%d | 头%+.1f° τ%+.2f | yaw%+.1f° τ%+.2f | pitch%+.1f°",
                                 nfb.data.position * kBubinRad2Deg, nfb.data.torque,
                                 mode, static_cast<int>(neck_state),
                                 hfb.data.position * kBubinRad2Deg, hfb.data.torque,
                                 bubin_yaw_rel_deg(), yfb.data.torque,
                                 pv ? pitch : 0.0f);
        }
        std::printf("%s\n", buf);
        std::fflush(stdout);
    }

    void GimbalT::bubin_write_csv() {
        if (!bubin_csv.is_open()) {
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
        int tstat;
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
        }
        const auto nfb = neck_motor.feedback();
        const auto hfb = head_motor.feedback();
        const auto yfb = yaw_motor.feedback();
        float pitch_deg = 0.0f;
        const bool pv = bubin_imu_pitch_deg(pitch_deg);
        const char *state_txt = bubin_state == BubinState::Locked ? "locked" :
                                bubin_state == BubinState::Drive ? "drive" : "hold";
        bubin_csv << now_s << ",," << state_txt << "," << (armed_snap ? 1 : 0) << ","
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
                  << "," << tstat;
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
                  << "," << gravity_hold_nm << "," << preload_nm << "\n";
        bubin_csv.flush();
    }

    [[noreturn]] void GimbalT::bubin_task_run() {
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
            bubin_csv.open(fname, std::ios::out | std::ios::trunc);
            if (bubin_csv.is_open()) {
                bubin_csv << "t_s,event,state,armed,homing,mode,neck_state,ch0,ch1,ch2,ch3,ch4,s1,s2,"
                             "chassis_tgt0,chassis_meas0,chassis_cur0,"
                             "chassis_tgt1,chassis_meas1,chassis_cur1,"
                             "chassis_tgt2,chassis_meas2,chassis_cur2,"
                             "chassis_tgt3,chassis_meas3,chassis_cur3,"
                             "friction_rotor0,friction_cur0,friction_temp0,"
                             "friction_rotor1,friction_cur1,friction_temp1,"
                             "trigger_target,trigger_vel,trigger_torque,trigger_status,"
                             "neck_actual_deg,neck_target_deg,neck_cmd_deg,neck_torque,neck_status,"
                             "head_actual_deg,head_target_deg,head_cmd_deg,head_torque,head_status,"
                             "yaw_actual_deg,yaw_rel_deg,yaw_target_deg,yaw_cmd_deg,yaw_torque,"
                             "imu_pitch_deg,gravity_hold_nm,preload_nm\n";
                bubin_csv.flush();
                std::printf("日志 CSV: %s\n", fname);
            }
        }
        while (true) {
            const auto tic = std::chrono::steady_clock::now();
            const double now = std::chrono::duration_cast<std::chrono::duration<double>>(tic - t0).count();
            const double dt_d = std::clamp(now - now_s, 0.0, 0.05);
            now_s = now;
            bubin_tick(static_cast<float>(dt_d > 0.0 ? dt_d : 0.005));
            bubin_show();
            if (now_s - last_csv_s >= Config::Bubin::log_period_s) {
                last_csv_s = now_s;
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
