#pragma once

#include <linux/can.h>

#include <algorithm>
#include <atomic>
#include <bit>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <optional>
#include <mutex>
#include <thread>
#include <string>
#include <vector>

#include "device/deviece_base.hpp"
#include "actuator.hpp"
#include "can.hpp"
#include "types.hpp"

namespace Hardware {
    // 达妙电机（DM-J4310-2EC / DM-J4340-2EC）MIT 模式和速度模式的打包和解包。
    // 依据：达妙使用说明书 V1.3 / V1.4（电机版本 V1.1）p.12~19。
    // 2026-12-05 在一台 DM-J4340-2EC 上实测：使能帧、失能帧、速度 MIT 帧（kp = 0）按这里的格式发出，
    // 电机转动；反馈帧的位域和映射用实际回帧核对过。kp > 0 的位置闭环和速度模式还没有上过真机。
    // 位置、速度、力矩都是输出轴的量：rad、rad/s、N·m。
    namespace DMProtocol {
        // 无符号数和物理量之间的线性映射范围，必须和驱动器的寄存器一致：
        // 0x15 PMAX、0x16 VMAX、0x17 TMAX。
        struct Ranges {
            float pmax;    // rad
            float vmax;    // rad/s
            float tmax;    // N·m
            float kp_max;  // N·m/rad
            float kd_max;  // N·m·s/rad
        };

        // DM-J4340-2EC：pmax/vmax/tmax 是 2026-12-05 从电机寄存器读到的值。
        // kp_max/kd_max 没有寄存器可读，取手册默认值；实测数据与之自洽。
        inline constexpr Ranges kDM4340{12.5f, 10.f, 28.f, 500.f, 5.f};
        // DM-J4310-2EC：2026-12-17 从电机寄存器读到 PMAX=18.849 rad、VMAX=30、TMAX=10。
        // （手册默认表里的 PMAX=12.5 与这块电机不符。）
        inline constexpr Ranges kDM4310{18.849f, 30.f, 10.f, 500.f, 5.f};

        inline constexpr uint8_t kDisabled = 0;  // 反馈里的状态：失能
        inline constexpr uint8_t kEnabled = 1;   // 反馈里的状态：使能；大于 1 都是故障

        // x 线性映射到 [0, 2^bits - 1]，四舍五入并限幅。非有限值取中点，也就是 0。
        inline uint16_t to_uint(float x, float min, float max, int bits) {
            const float top = static_cast<float>((1u << bits) - 1);
            if (!std::isfinite(x)) {
                x = (min + max) * 0.5f;
            }
            x = std::clamp(x, min, max);
            return static_cast<uint16_t>(std::lround((x - min) * top / (max - min)));
        }

        inline float to_float(uint16_t u, float min, float max, int bits) {
            return static_cast<float>(u) * (max - min) / static_cast<float>((1u << bits) - 1) + min;
        }

        // MIT 指令帧：CAN ID 是电机的接收 ID，8 个字节
        //   D0 D1            p_des   16 位  -pmax ~ +pmax
        //   D2、D3 的高 4 位  v_des   12 位  -vmax ~ +vmax
        //   D3 的低 4 位、D4  kp      12 位  0 ~ kp_max
        //   D5、D6 的高 4 位  kd      12 位  0 ~ kd_max
        //   D6 的低 4 位、D7  t_ff    12 位  -tmax ~ +tmax
        // 全 0 的 8 字节不是零指令（无符号 0 对应负满量程）。零指令是 p = v = kp = kd = t_ff = 0。
        inline can_frame encode_mit(float p, float v, float kp, float kd, float t_ff,
                                    uint32_t can_id, const Ranges &ranges) {
            const uint16_t p_raw = to_uint(p, -ranges.pmax, ranges.pmax, 16);
            const uint16_t v_raw = to_uint(v, -ranges.vmax, ranges.vmax, 12);
            const uint16_t kp_raw = to_uint(kp, 0.f, ranges.kp_max, 12);
            const uint16_t kd_raw = to_uint(kd, 0.f, ranges.kd_max, 12);
            const uint16_t t_raw = to_uint(t_ff, -ranges.tmax, ranges.tmax, 12);
            can_frame frame{};
            frame.can_id = can_id;
            frame.len = 8;
            frame.data[0] = static_cast<uint8_t>(p_raw >> 8);
            frame.data[1] = static_cast<uint8_t>(p_raw & 0xff);
            frame.data[2] = static_cast<uint8_t>(v_raw >> 4);
            frame.data[3] = static_cast<uint8_t>((v_raw << 4) | (kp_raw >> 8));
            frame.data[4] = static_cast<uint8_t>(kp_raw & 0xff);
            frame.data[5] = static_cast<uint8_t>(kd_raw >> 4);
            frame.data[6] = static_cast<uint8_t>((kd_raw << 4) | (t_raw >> 8));
            frame.data[7] = static_cast<uint8_t>(t_raw & 0xff);
            return frame;
        }

        // 速度模式的指令帧 ID：0x200 + 电机的接收 ID
        inline constexpr uint32_t kVelocityModeBase = 0x200;

        // 速度模式指令：4 个字节，float 小端，单位 rad/s。非有限值按 0 发。
        inline can_frame encode_velocity(float velocity, uint32_t can_id) {
            can_frame frame{};
            frame.can_id = kVelocityModeBase + can_id;
            frame.len = 4;
            const uint32_t raw = std::bit_cast<uint32_t>(std::isfinite(velocity) ? velocity : 0.f);
            for (int i = 0; i < 4; ++i) {
                frame.data[i] = static_cast<uint8_t>(raw >> (8 * i));
            }
            return frame;
        }

        // 使能：FF FF FF FF FF FF FF FC；失能：末字节是 FD。
        // 发到所用模式的指令帧 ID（MIT 模式是接收 ID，速度模式是 0x200 + 接收 ID），电机都会回一帧反馈。
        inline can_frame encode_enable(uint32_t can_id, bool enable) {
            can_frame frame{};
            frame.can_id = can_id;
            frame.len = 8;
            for (int i = 0; i < 7; ++i) {
                frame.data[i] = 0xff;
            }
            frame.data[7] = enable ? 0xfc : 0xfd;
            return frame;
        }

        // 解包后的一帧反馈
        struct Feedback {
            uint8_t id;           // 低 4 位
            uint8_t status;       // 高 4 位
            uint16_t position_raw;
            uint16_t velocity_raw;
            uint16_t torque_raw;
            float position;       // rad
            float velocity;       // rad/s
            float torque;         // N·m
            uint8_t tmos;
            uint8_t trot;
        };

        // 反馈帧（Master ID 上的 8 字节）：
        //   D0            状态 << 4 | 电机 ID
        //   D1 D2         位置，16 位
        //   D3、D4 的高 4 位  速度，12 位
        //   D4 的低 4 位、D5   力矩，12 位
        //   D6            驱动板温度
        //   D7            电机线圈温度
        // 长度不是 8，或者 ID 低 4 位对不上的帧返回 nullopt。
        inline std::optional<Feedback> decode(const can_frame &frame, uint16_t id, const Ranges &ranges) {
            if (frame.len != 8 || (frame.data[0] & 0x0f) != (id & 0x0f)) {
                return std::nullopt;
            }
            Feedback feedback{};
            feedback.id = frame.data[0] & 0x0f;
            feedback.status = frame.data[0] >> 4;
            feedback.position_raw = static_cast<uint16_t>(frame.data[1] << 8 | frame.data[2]);
            feedback.velocity_raw = static_cast<uint16_t>(frame.data[3] << 4 | frame.data[4] >> 4);
            feedback.torque_raw = static_cast<uint16_t>((frame.data[4] & 0x0f) << 8 | frame.data[5]);
            feedback.position = to_float(feedback.position_raw, -ranges.pmax, ranges.pmax, 16);
            feedback.velocity = to_float(feedback.velocity_raw, -ranges.vmax, ranges.vmax, 12);
            feedback.torque = to_float(feedback.torque_raw, -ranges.tmax, ranges.tmax, 12);
            feedback.tmos = frame.data[6];
            feedback.trot = frame.data[7];
            return feedback;
        }

        // 读寄存器（只读，电机会立即回复）：发到 0x7FF，数据 = CANID_L CANID_H 0x33 寄存器号
        inline can_frame encode_read_register(uint32_t can_id, uint8_t reg) {
            can_frame frame{};
            frame.can_id = 0x7ff;
            frame.len = 8;
            frame.data[0] = static_cast<uint8_t>(can_id);
            frame.data[1] = static_cast<uint8_t>(can_id >> 8);
            frame.data[2] = 0x33;
            frame.data[3] = reg;
            return frame;
        }

        // 读寄存器的回复（在 Master ID 上）：CANID_L CANID_H 0x33 寄存器号 数值(4 字节小端)。
        // 对不上这台电机、这个寄存器的帧返回 nullopt。
        inline std::optional<uint32_t> decode_read_reply(const can_frame &frame, uint16_t id, uint8_t reg) {
            if (frame.len != 8 || frame.data[0] != (id & 0xff) || frame.data[1] != (id >> 8) ||
                frame.data[2] != 0x33 || frame.data[3] != reg) {
                return std::nullopt;
            }
            return static_cast<uint32_t>(frame.data[4]) | static_cast<uint32_t>(frame.data[5]) << 8 |
                   static_cast<uint32_t>(frame.data[6]) << 16 | static_cast<uint32_t>(frame.data[7]) << 24;
        }
    }

    enum class DMMotorType {
        DM4310 = 4310,
        DM4340 = 4340
    };

    // 控制模式。电机只认它自己的控制模式寄存器（0x0A，CTRL_MODE）对应的指令帧，两边要一致。
    enum class DMControlMode {
        MIT,       // 寄存器值 1：set() 是目标角度 (rad)
        Velocity,  // 寄存器值 3：set() 是目标速度 (rad/s)
    };

    struct DMMotorConfig {
        DMMotorType type_;
        std::string can_name_;
        int id_;          // CAN ID（接收 ID，寄存器 0x08），范围 1~15
        int master_id_;   // Master ID（反馈 ID，寄存器 0x07）
        float kp_;        // MIT 位置环 kp (N·m/rad)
        float kd_;        // MIT 位置环 kd (N·m·s/rad)
        DMControlMode mode_ = DMControlMode::MIT;
        int send_period_ms_ = 1;  // 指令帧发送周期（ms）；反馈通常随指令帧返回，频率随之降低
        // 映射范围（寄存器 0x15~0x17）。电机的这几个寄存器改过、和型号默认值不一样时才需要给。
        std::optional<DMProtocol::Ranges> ranges_;

        // master_id 按手册的惯例取 CAN ID + 0x10；kp、kd 的默认值没有上过真机
        DMMotorConfig(const DMMotorType type, const std::string &can_name, const int id,
                      const float kp = 10.f, const float kd = 1.5f, const int send_period_ms = 1) :
            DMMotorConfig(type, can_name, id, id + 0x10, kp, kd, send_period_ms) {}

        DMMotorConfig(const DMMotorType type, const std::string &can_name, const int id, const int master_id,
                      const float kp, const float kd, const int send_period_ms = 1) :
            type_(type), can_name_(can_name), id_(id), master_id_(master_id), kp_(kp), kd_(kd),
            send_period_ms_(send_period_ms) {}

        // 速度模式：电机的寄存器 0x0A 要是 3。电机内部做速度闭环，不用 kp、kd。
        static DMMotorConfig velocity(const DMMotorType type, const std::string &can_name, const int id,
                                      const int master_id, const int send_period_ms = 1) {
            DMMotorConfig config(type, can_name, id, master_id, 0.f, 0.f, send_period_ms);
            config.mode_ = DMControlMode::Velocity;
            return config;
        }
    };

    class DMMotor;

    namespace DMMotorManager {
        // 只登记（挂反馈回调、加入发送表），不使能
        extern void register_motor(DMMotor &motor);
        void unregister_motor(DMMotor &motor);
    }

    class DMMotor final : public Actuator, public Device::DeviceBase {
    public:
        // 反馈帧的原始字段
        struct Message {
            uint8_t status = 0;     // 高 4 位：0 失能，1 使能，其余是故障
            uint8_t id = 0;         // 低 4 位：电机 ID
            uint16_t position = 0;  // 0~65535 线性对应 -PMAX~+PMAX
            uint16_t velocity = 0;  // 0~4095 线性对应 -VMAX~+VMAX，无符号，零点在中间
            uint16_t torque = 0;    // 0~4095 线性对应 -TMAX~+TMAX
            uint8_t tmos = 0;       // 驱动板温度
            uint8_t trot = 0;       // 电机线圈温度
        };

        // 换算后的输出轴物理量
        struct Data {
            float position = 0.f;   // 输出轴角度 (rad)，多圈，范围 -PMAX~+PMAX
            float velocity = 0.f;   // 输出轴角速度 (rad/s)
            float torque = 0.f;     // 输出力矩 (N·m)
        };

        struct Can_info {
            std::string can_name_;
            uint32_t can_id_ = 0;     // 指令帧的 ID；0 表示配置无效
            uint32_t master_id_ = 0;  // 反馈帧的 ID
        };

        const DMProtocol::Ranges ranges_;  // 映射范围
        const float kp_;                   // MIT 位置环 kp (N·m/rad)
        const float kd_;                   // MIT 位置环 kd (N·m·s/rad)
        const DMControlMode mode_;         // 控制模式
        Can_info can_info;
        std::string motor_name_;
        Message motor_measure_{};
        Data data_{};

        struct FeedbackSnapshot {
            Message raw;
            Data data;
            std::chrono::steady_clock::time_point received{};
        };
        // 控制线程通过快照读取同一帧的数据。
        FeedbackSnapshot feedback() const;
        bool offline() const;
        explicit DMMotor(const DMMotorConfig &config);
        ~DMMotor() override;

        DMMotor(const DMMotor &) = delete;
        DMMotor(DMMotor &&) = delete;

        // 收到一帧反馈：解包并换算成物理量。ID 低 4 位对不上的帧丢弃。
        void unpack(const can_frame &frame);

        // MIT 模式：目标输出轴角度 (rad)，经过 controller 链，速度前馈为 0。
        // 速度模式：目标输出轴速度 (rad/s)，同 set_velocity()。
        void set(float x) override;

        // 速度模式：目标输出轴速度 (rad/s)，经过 controller 链。电机内部做速度闭环。
        void set_velocity(float velocity);

        // MIT 模式：目标角度 (rad)、速度前馈 (rad/s)，位置同样经过 controller 链。
        // 电机内部做位置闭环：
        //   力矩 = kp × (目标角度 - 反馈角度) + kd × (前馈速度 - 反馈速度) + 前馈力矩。
        // 前馈力矩的单位是 N·m，默认 0。
        // 可为本条指令指定阻尼和刚度，未指定时使用电机配置。
        void set_pos_vel(float position, float velocity, float torque_feedforward = 0.f,
                         std::optional<float> command_kd = std::nullopt,
                         std::optional<float> command_kp = std::nullopt);
        // One MIT frame per new torque sample. Subsequent set_pos_vel calls
        // restore the configured gains and periodic transmission.
        void set_mit_torque(float nm);

        // 登记（挂反馈回调、加入发送表）并发使能帧。
        // 使能之后必须有一次新的 set() 才会发指令，否则一直发零指令（MIT 是零力矩，速度模式是零速度）。
        void enable();

        // 发失能帧和零指令，清掉目标和故障锁存。再次 enable() 后要重新 set()。
        void disable();

        bool registered() const { return registered_; }
        uint8_t status() const { return status_; }
        bool faulted() const { return fault_latched_; }
        DMControlMode mode() const { return mode_; }
        float target() const {
            std::lock_guard lock(state_mutex_);
            return mode_ == DMControlMode::Velocity ? target_velocity_ : target_;
        }

        // DMMotorManager 的发送线程每毫秒检查一次，按各自 send_period_ms_ 发送
        void send_frame(IO::Can_interface &can, const std::chrono::steady_clock::time_point &now);
        int send_period_ms_ = 1;
        std::chrono::steady_clock::time_point next_send_{};

    private:
        friend void DMMotorManager::register_motor(DMMotor &motor);
        friend void DMMotorManager::unregister_motor(DMMotor &motor);

        void clear_target_locked();
        void check_timeout_locked();
        mutable std::mutex state_mutex_;
        bool running_feedback_ = false;
        bool disable_pending_ = false;
        bool registered_ = false;
        bool enabled_ = false;
        bool has_target_ = false;     // 使能后是否收到过新的目标
        std::atomic<bool> fault_latched_{false};  // 报过故障就锁住，直到 disable()
        std::atomic<uint8_t> status_{0xff};       // 0xff 表示还没收到过反馈
        float target_ = 0.f;
        float target_velocity_ = 0.f;
        float target_torque_ = 0.f;   // MIT 的前馈力矩 (N·m)
        std::optional<float> command_kd_, command_kp_;
        bool torque_only_ = false;
        bool torque_sent_ = false;
        std::chrono::steady_clock::time_point feedback_time_{};

        bool previous_enabled_ = false;  // 以下两项只有发送线程读写
        std::chrono::steady_clock::time_point last_special_{};
    };

    namespace DMMotorManager {
        struct CanBlock {
            IO::Can_interface *can_ = nullptr;
            std::vector<DMMotor *> motors_;
        };

        // 启动 1 kHz 的发送线程
        extern void start();
    }
}  // namespace Hardware
