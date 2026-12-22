#include "vofa.hpp"

#include <arpa/inet.h>
#include <sys/socket.h>
#include <unistd.h>

#include <array>
#include <bit>
#include <cerrno>
#include <cstdio>
#include <cstring>

#include "utils.hpp"

namespace IO
{
    namespace
    {
        constexpr std::array<uint8_t, 4> JUSTFLOAT_TAIL = { 0x00, 0x00, 0x80, 0x7F };

        static_assert(sizeof(float) == 4, "JustFloat requires 32-bit float");
        static_assert(std::endian::native == std::endian::little,
                      "JustFloat payload must be little-endian");
    }  // namespace

    Vofa::Vofa(const char *ip, uint16_t port) {
        if (ip == nullptr || inet_pton(AF_INET, ip, &target_.sin_addr) != 1) {
            LOG_ERR("VOFA: invalid target IP '%s'\n", ip == nullptr ? "(null)" : ip);
            return;
        }
        target_.sin_family = AF_INET;
        target_.sin_port = htons(port);

        fd_ = socket(AF_INET, SOCK_DGRAM, 0);
        if (fd_ < 0) {
            LOG_ERR("VOFA: socket() failed, errno=%d\n", errno);
            return;
        }

        // 对单播无影响，但允许 255.255.255.255 或子网广播地址。
        int enable = 1;
        (void)setsockopt(fd_, SOL_SOCKET, SO_BROADCAST, &enable, sizeof(enable));

        LOG_INFO("VOFA: JustFloat UDP target %s:%u\n", ip, static_cast<unsigned>(port));
    }

    Vofa::~Vofa() {
        if (fd_ >= 0) {
            close(fd_);
            fd_ = -1;
        }
    }

    bool Vofa::ok() const {
        return fd_ >= 0;
    }

    bool Vofa::send(const float *channels, size_t count) {
        if (fd_ < 0 || channels == nullptr || count == 0 || count > MAX_CHANNELS) {
            return false;
        }

        std::array<uint8_t, MAX_CHANNELS * sizeof(float) + JUSTFLOAT_TAIL.size()> packet{};
        size_t len = count * sizeof(float);
        std::memcpy(packet.data(), channels, len);
        std::memcpy(packet.data() + len, JUSTFLOAT_TAIL.data(), JUSTFLOAT_TAIL.size());
        len += JUSTFLOAT_TAIL.size();

        const ssize_t sent = sendto(
            fd_, packet.data(), len, 0, (const sockaddr *)&target_, sizeof(target_));
        return sent == static_cast<ssize_t>(len);
    }
}  // namespace IO
