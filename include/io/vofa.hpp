#pragma once

#include <netinet/in.h>

#include <cstddef>
#include <cstdint>

namespace IO
{
    // JustFloat (VOFA+) UDP 发送器。
    // 一个数据报 = count 个小端 float32 + 固定帧尾 {0x00, 0x00, 0x80, 0x7F}。
    // 只应由一个线程使用。
    class Vofa
    {
       public:
        static constexpr size_t MAX_CHANNELS = 32;

        Vofa(const char *ip, uint16_t port);
        ~Vofa();
        Vofa(const Vofa &) = delete;
        Vofa &operator=(const Vofa &) = delete;

        bool ok() const;
        bool send(const float *channels, size_t count);

       private:
        int fd_ = -1;
        sockaddr_in target_{};
    };
}  // namespace IO
