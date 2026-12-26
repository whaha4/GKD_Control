#pragma once

#include <cstdint>
#include <cstring>
#include <optional>
#include <span>
#include "types.hpp"

namespace IO {
    inline uint16_t dm_imu_crc(std::span<const uint8_t> bytes) {
        uint16_t crc = 0xffff;
        for (uint8_t byte : bytes) {
            uint16_t entry = (crc & 0xff00) ^ (byte << 8);
            for (int bit = 0; bit < 8; ++bit)
                entry = (entry << 1) ^ ((entry & 0x8000) ? 0x1021 : 0);
            crc = (crc << 8) ^ entry;
        }
        return crc;
    }

    inline std::optional<Types::ReceivePacket_DmImu> decode_dm_imu(std::span<const uint8_t> frame) {
        if (frame.size() != 19 || frame[0] != 0x55 || frame[1] != 0xaa || frame.back() != 0x0a ||
            (frame[3] != 2 && frame[3] != 3)) return std::nullopt;
        const uint16_t expected = frame[16] | (frame[17] << 8);
        if (dm_imu_crc(frame.first(16)) != expected) return std::nullopt;

        Types::ReceivePacket_DmImu packet{};
        packet.frame_type = frame[3];
        auto &values = frame[3] == 2 ? packet.gyro : packet.euler_deg;
        std::memcpy(values, frame.data() + 4, sizeof(values));
        return packet;
    }
}
