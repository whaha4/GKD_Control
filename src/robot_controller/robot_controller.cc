#include "robot_controller.hpp"

#include <array>
#include <cassert>
#include <chrono>
#include <cstdlib>

#include "io.hpp"
#include "logger.hpp"
#include "macro_helpers.hpp"
#include "referee.hpp"
#include "robot_type_config.hpp"
#include "vofa.hpp"
#include "vofa_config.hpp"

namespace Robot
{

    Robot_ctrl::Robot_ctrl()
        : rc_controller(Config::rc_controller_serial),
          gimbal(Config::gimbal_config),
          chassis(Config::chassis_config) IFDEF(
            CONFIG_SENTRY, 
            ,
            gimbal_sentry(Config::gimbal_config)) {
        robot_set = std::make_shared<Robot_set>();
    }

    Robot_ctrl::~Robot_ctrl() = default;

    void Robot_ctrl::start_init() {
        // NOTE: register motors here

        rc_controller.init(robot_set);
        referee.init(robot_set);
        IFNDEF(CONFIG_SENTRY,
        super_cap.init(Config::super_cap_can_interface, robot_set);
        super_cap.set(true, 30);
        );
        
        chassis.init(robot_set);
        gimbal.init(robot_set);
        IFDEF(CONFIG_SENTRY, gimbal_sentry.init(robot_set));

        // start DJIMotorManager thread
        Hardware::DJIMotorManager::start();

        threads.emplace_back(&Config::GimbalType::init_task, &gimbal);
        IFDEF(CONFIG_SENTRY, threads.emplace_back(&Gimbal::GimbalT::init_task, &gimbal_sentry));
    }

    void Robot_ctrl::init_join() {
        threads.clear();
    }

    void Robot_ctrl::start() {
        threads.emplace_back(&Config::GimbalType::task, &gimbal);
        threads.emplace_back(&Chassis::Chassis::task, &chassis);
        if (Config::VOFA_ENABLE) {
            threads.emplace_back(&Robot_ctrl::vofa_task, this);
        }
       threads.emplace_back(&Device::Dji_referee::task, &referee);
       threads.emplace_back(&Device::Dji_referee::task_ui, &referee);
        IFDEF(CONFIG_SENTRY, threads.emplace_back(&Gimbal::GimbalT::task, &gimbal_sentry));
        IFDEF(__DEBUG__, threads.emplace_back(&Logger::task, &logger));
    }

    void Robot_ctrl::join() {
        threads.clear();
        std::this_thread::sleep_for(std::chrono::seconds(1000));
    }

    void Robot_ctrl::vofa_task() {
        // 目标地址默认取配置，可用环境变量覆盖，避免换网后重新编译：
        //   sudo env VOFA_IP=192.168.1.23 VOFA_PORT=11454 ./infantry
        const char* env_ip = std::getenv("VOFA_IP");
        const char* ip = (env_ip != nullptr && env_ip[0] != '\0') ? env_ip
                                                                  : Config::VOFA_TARGET_IP;

        uint16_t port = Config::VOFA_TARGET_PORT;
        if (const char* env_port = std::getenv("VOFA_PORT");
            env_port != nullptr && env_port[0] != '\0') {
            char* end = nullptr;
            const long parsed = std::strtol(env_port, &end, 10);
            if (end != env_port && *end == '\0' && parsed > 0 && parsed <= 65535) {
                port = static_cast<uint16_t>(parsed);
            } else {
                LOG_ERR("VOFA: invalid VOFA_PORT='%s', using %u\n", env_port,
                        static_cast<unsigned>(port));
            }
        }

        IO::Vofa vofa(ip, port);
        if (!vofa.ok()) {
            LOG_ERR("VOFA: sender disabled\n");
            return;
        }

        static constexpr size_t CHANNELS = Config::VOFA_CHANNEL_COUNT;
        static_assert(CHANNELS == 19, "update the VOFA+ channel layout documentation");
        static_assert(CHANNELS <= IO::Vofa::MAX_CHANNELS, "too many JustFloat channels");

        LOG_INFO("VOFA: streaming %zu channels to %s:%u every %u ms\n", CHANNELS, ip,
                 static_cast<unsigned>(port),
                 static_cast<unsigned>(Config::VOFA_SEND_PERIOD_MS));

        const auto period = std::chrono::milliseconds(Config::VOFA_SEND_PERIOD_MS);
        auto next = std::chrono::steady_clock::now() + period;
        uint32_t consecutive_failures = 0;

        while (true) {
            Chassis::ChassisTelemetry telemetry{};
            chassis.get_telemetry(telemetry);

            // 通道顺序（JustFloat，19 路 float32）：
            //   ch0-2   底盘系目标 vx, vy, wz
            //   ch3-6   四轮目标线速度
            //   ch7-10  四轮实际线速度
            //   ch11-14 四轮给定电流（C620 原始值）
            //   ch15-18 四轮反馈电流（C620 原始值）
            std::array<float, CHANNELS> frame{};
            size_t i = 0;
            frame[i++] = telemetry.vx_set;
            frame[i++] = telemetry.vy_set;
            frame[i++] = telemetry.wz_set;
            for (int wheel = 0; wheel < 4; ++wheel) {
                frame[i++] = telemetry.wheel_speed_set[wheel];
            }
            for (int wheel = 0; wheel < 4; ++wheel) {
                frame[i++] = telemetry.wheel_speed_actual[wheel];
            }
            for (int wheel = 0; wheel < 4; ++wheel) {
                frame[i++] = static_cast<float>(telemetry.wheel_current_cmd[wheel]);
            }
            for (int wheel = 0; wheel < 4; ++wheel) {
                frame[i++] = static_cast<float>(telemetry.wheel_current_fb[wheel]);
            }
            assert(i == CHANNELS);

            if (!vofa.send(frame.data(), frame.size())) {
                ++consecutive_failures;
                if (consecutive_failures == 1 || consecutive_failures % 200 == 0) {
                    LOG_ERR("VOFA: send failed (%u consecutive)\n",
                            static_cast<unsigned>(consecutive_failures));
                }
            } else {
                consecutive_failures = 0;
            }

            next += period;
            const auto now = std::chrono::steady_clock::now();
            if (next < now) {
                next = now + period;  // 卡顿后不补发突发帧
            }
            std::this_thread::sleep_until(next);
        }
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
