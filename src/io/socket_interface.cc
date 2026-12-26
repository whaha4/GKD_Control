#include "socket_interface.hpp"

#include <arpa/inet.h>
#include <cerrno>
#include <cstddef>
#include <netinet/in.h>

#include "robot.hpp"
#include "user_lib.hpp"

namespace IO
{
    void Server_socket_interface::task(bool accept_control) {
        if (sockfd < 0) return;
#ifdef CONFIG_INFANTRY_TUNNEL
        for (int remaining = 4; remaining > 0; --remaining) {
            constexpr int flags = MSG_DONTWAIT;
#else
        while (true) {
            constexpr int flags = MSG_WAITALL;
#endif
            memset(buffer, 0, sizeof(buffer));
            sockaddr_in cli_addr;
            socklen_t cli_addr_len = sizeof(cli_addr);
            auto n =
                recvfrom(sockfd, buffer, sizeof(buffer), flags, (sockaddr *)&cli_addr, &cli_addr_len);
            if (n < 0) {
                if (errno == EAGAIN || errno == EWOULDBLOCK) return;
                if (errno == EINTR) continue;
                std::perror("UDP recvfrom");
                return;
            }
            if (n > 0) {
                uint8_t header = buffer[0];
#ifdef CONFIG_INFANTRY_TUNNEL
                if (!accept_control || !clients.contains(header) ||
                    n != sizeof(Robot::Auto_aim_control) ||
                    static_cast<unsigned char>(buffer[offsetof(Robot::Auto_aim_control, fire)]) > 1)
                    continue;
#else
                if (clients.count(header) == 0) {
                    LOG_OK("register clients %d\n", header);
                    clients.insert(std::pair<uint8_t, sockaddr_in>(header, cli_addr));
                }
#endif
                switch (header) {
                    case 0x37: {
                        Robot::ReceiveNavigationInfo pkg{};
                        UserLib::unpack(pkg, buffer);
                        callback(pkg);
                        break;
                    }
                    default: {
                        Robot::Auto_aim_control vc;
                        UserLib::unpack(vc, buffer);
                        callback_key(vc.header, vc);
                        break;
                    }
                }
            }
        }
    }

    Server_socket_interface::Server_socket_interface(std::string name)
        : port_num(11451),
          name(name) {
        sockfd = socket(AF_INET, SOCK_DGRAM, 0);
        if (sockfd < 0) {
            std::perror("UDP socket");
            return;
        }

        serv_addr.sin_family = AF_INET;
#ifdef CONFIG_INFANTRY_TUNNEL
        serv_addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
#else
        serv_addr.sin_addr.s_addr = INADDR_ANY;
#endif
        serv_addr.sin_port = htons(port_num);

        if (bind(sockfd, (sockaddr *)&serv_addr, sizeof(serv_addr)) < 0) {
            std::perror("UDP bind 11451");
            close(sockfd);
            sockfd = -1;
        }
    }

    void Server_socket_interface::add_client(uint8_t header, std::string ip, int port) {
        sockaddr_in client;
        client.sin_family = AF_INET;
        client.sin_addr.s_addr = inet_addr(ip.c_str());
        client.sin_port = htons(port);
        clients.insert(std::pair<uint8_t, sockaddr_in>(header, client));
    }

    Server_socket_interface::~Server_socket_interface() {
        if (sockfd >= 0) close(sockfd);
    }
}  // namespace IO
