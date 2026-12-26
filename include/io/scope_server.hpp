#pragma once

#include <cstdint>
#include <memory>

#include "robot.hpp"

namespace IO
{
    // 过洞步兵在线调参/实时示波器 TCP 服务（默认端口 9001）
    // 文本行协议：
    //   服务端 -> GUI: HELLO / CH / PAR / RATE / D（遥测数据）
    //   GUI -> 服务端: SET <name> <value> / GET / ESTOP / PING
    //   GKD_WHEEL_TEST=1: WHEEL <D time> <index> <m/s> <ms> / WKEEP <D time> / WSTOP
    class ScopeServer
    {
       public:
        explicit ScopeServer(uint16_t port = 9001);
        [[noreturn]] void task(std::shared_ptr<Robot::Robot_set> robot);

       private:
        uint16_t port_;
    };
}  // namespace IO
