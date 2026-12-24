#ifndef __SOCKET_INTERFACE__
#define __SOCKET_INTERFACE__

#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <atomic>
#include <cstdio>
#include <cstring>
#include <map>

#include "io_callback.hpp"
#include "robot.hpp"
#include "utils.hpp"

namespace IO
{
    class Server_socket_interface : public Callback<Robot::ReceiveNavigationInfo>, public Callback_key<uint8_t, Robot::Auto_aim_control>

    {
       public:
        Server_socket_interface(std::string name);
        ~Server_socket_interface();
        void task();
        void add_client(uint8_t header, std::string ip, int port);

#ifdef CONFIG_BUBIN
        // IO::insert 先启动接收线程。等客户端和回调都注册好再分发数据。
        void start_auto_aim() { auto_aim_ready.store(true); }
#endif

        template<typename T>
        void send(const T &pkg) {
            if (sockfd < 0) return;
            uint8_t header = *(uint8_t *)(&pkg);
            const auto it = clients.find(header);
            if (it == clients.end()) return;
            auto n = sendto(
                sockfd,
                (const char *)(&pkg),
                sizeof(pkg),
                MSG_CONFIRM | MSG_DONTWAIT,
                (const struct sockaddr *)&it->second,
                sizeof(it->second));
            if(n == -1) {
                LOG_ERR("error socket send");
            }  
        }

       private:
#ifdef CONFIG_BUBIN
        std::atomic<bool> auto_aim_ready{false};
#endif
        int64_t port_num;
        int sockfd;

        sockaddr_in serv_addr;
        std::map<uint8_t, sockaddr_in> clients;

        char buffer[256];

       public:
        std::string name;

       private:
    };
}  // namespace IO
#endif

using SOCKET = IO::Server_socket_interface;
