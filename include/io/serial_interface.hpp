#ifndef __SERIAL_INTERFACE__
#define __SERIAL_INTERFACE__
#include <exception>
#include <functional>

#include "io_callback.hpp"
#include "link_log.hpp"
#include "serial/serial.h"
#include "types.hpp"
#include "utils.hpp"

namespace IO
{

    class Serial_interface : serial::Serial, public Callback<Types::ReceivePacket_IMU, Types::ReceivePacket_RC_CTRL, Types::ReceivePacket_DmImu>
    {
       public:
        enum class Protocol { Legacy, DmImu };
        Serial_interface(std::string port_name, int baudrate, int simple_timeout,
                         Protocol protocol = Protocol::Legacy);
        Serial_interface() = delete;
        ~Serial_interface();
        void task();
        template<typename T>
        void send(const T &val) {
            try {
                write(reinterpret_cast<const uint8_t *>(&val), sizeof(T));
            } catch (const std::exception &e) {
                if (link.failed()) std::fprintf(stderr, "Serial[%s] write failed: %s\n", name.c_str(), e.what());
                try {
                    if (isOpen()) {
                        close();
                    }
                } catch (const std::exception &close_error) {
                    LOG_ERR("serial close failed (%s): %s\n", name.c_str(), close_error.what());
                    // exit(-1);
                }
            }
        }

       private:
        inline void enumerate_ports();
        inline int unpack(uint8_t pkg_id);

       public:
        Types::ReceivePacket_IMU imu_pkg;
        Types::ReceivePacket_RC_CTRL rc_pkg;
        std::string name;

       private:
        uint8_t buffer[256];
        LinkLog link;
        const Protocol protocol;
    };
}  // namespace IO
#endif

using SERIAL = IO::Serial_interface;
