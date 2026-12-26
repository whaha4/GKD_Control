#include <array>
#include <cassert>
#include "io/dm_imu_frame.hpp"

int main() {
    const std::array<uint8_t, 19> captured_gyro{0x55, 0xaa, 1, 2, 0x84, 0x70, 0x51, 0x3c, 0x58, 0xa0,
                                                0x8b, 0x3a, 0x58, 0xa0, 0x0b, 0xbb, 0x82, 0xa1, 0x0a};
    const std::array<uint8_t, 19> captured_euler{0x55, 0xaa, 1, 3, 0x35, 0x3e, 0x0c, 0xc0, 0xd9, 0xbb,
                                                 0xd2, 0xc0, 0x1a, 0xc0, 0x2e, 0xc1, 0x7d, 0x75, 0x0a};
    assert(IO::decode_dm_imu(captured_gyro));
    assert(IO::decode_dm_imu(captured_euler));
    std::array<uint8_t, 19> frame{0x55, 0xaa, 1, 2, 0, 0, 0x80, 0x3f, 0, 0, 0, 0x40,
                                  0, 0, 0x40, 0x40, 0xe1, 0x63, 0x0a};
    auto gyro = IO::decode_dm_imu(frame);
    assert(gyro && gyro->frame_type == 2 && gyro->gyro[0] == 1 && gyro->gyro[2] == 3);
    for (auto &byte : frame) {
        byte ^= 1;
        assert(!IO::decode_dm_imu(frame));
        byte ^= 1;
    }
    for (size_t size = 0; size < frame.size(); ++size)
        assert(!IO::decode_dm_imu(std::span(frame).first(size)));
    frame[3] = 3;
    frame[16] = 0x82;
    frame[17] = 0x26;
    auto euler = IO::decode_dm_imu(frame);
    assert(euler && euler->frame_type == 3 && euler->euler_deg[1] == 2);
}
