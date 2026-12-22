#pragma once

#include <cstddef>
#include <cstdint>

namespace Config
{
    // VOFA+ JustFloat UDP 遥测。
    // VOFA_TARGET_IP 是运行 VOFA+ 的电脑在机器人局域网中的 IPv4，可用环境变量覆盖：
    //   sudo env VOFA_IP=192.168.1.23 VOFA_PORT=11454 ./infantry
    // 不知道电脑 IP 时可临时填广播地址 255.255.255.255（部分 WiFi/AP 会屏蔽广播）。
    inline constexpr bool VOFA_ENABLE = true;
    inline constexpr const char *VOFA_TARGET_IP = "192.168.1.44";
    inline constexpr uint16_t VOFA_TARGET_PORT = 11454;  // 避开视觉 11451/11453
    inline constexpr uint32_t VOFA_SEND_PERIOD_MS = 5;   // 200 Hz；改 2 即 500 Hz
    inline constexpr size_t VOFA_CHANNEL_COUNT = 19;
}  // namespace Config
