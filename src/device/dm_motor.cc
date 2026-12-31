#include "dm_motor.hpp"

#include "dji_motor.hpp"
#include "io.hpp"
#include "logger.hpp"

#include <mutex>
#include <thread>
#include <unordered_map>

namespace Hardware {

    namespace {
        // 反馈超过这么久没更新就当作掉线，指令归零
        constexpr uint32_t kOfflineMs = 150;  // 与 Python FEEDBACK_TIMEOUT_S 一致
        // 使能帧：状态切换时立即发一次，之后按这个周期重发
        constexpr auto kEnablePeriod = std::chrono::milliseconds(50);
        constexpr auto kControlPeriod = std::chrono::milliseconds(1);

        DMProtocol::Ranges ranges_of(const DMMotorType type) {
            return type == DMMotorType::DM4340 ? DMProtocol::kDM4340 : DMProtocol::kDM4310;
        }

        uint32_t command_id_of(const DMMotor &motor) {
            return motor.can_info.can_id_ +
                   (motor.mode() == DMControlMode::Velocity ? DMProtocol::kVelocityModeBase : 0);
        }
    }

    DMMotor::DMMotor(const DMMotorConfig &config) :
        DeviceBase(kOfflineMs),
        ranges_(config.ranges_ ? *config.ranges_ : ranges_of(config.type_)),
        kp_(config.kp_),
        kd_(config.kd_),
        mode_(config.mode_),
        send_period_ms_(std::max(1, config.send_period_ms_)) {
        const auto &type = config.type_;
        const auto &can_name = config.can_name_;
        const auto id = config.id_;
        const auto master_id = config.master_id_;
        can_info.can_name_ = can_name;
        motor_name_ = "{DM" + std::to_string(static_cast<int>(type)) + "#" + can_name + "#" + std::to_string(id) + "}";
        for (float limit : {ranges_.pmax, ranges_.vmax, ranges_.tmax, ranges_.kp_max, ranges_.kd_max}) {
            if (!std::isfinite(limit) || limit <= 0.f) {
                LOG_ERR("Motor error[%s]: invalid Damiao protocol range\n", motor_name_.c_str());
                return;
            }
        }
        // 反馈帧只用低 4 位区分电机，所以 CAN ID 限制在 1~15
        if (id >= 1 && id <= 15 && master_id >= 0 && master_id <= 0x7ff) {
            can_info.can_id_ = static_cast<uint32_t>(id);
            can_info.master_id_ = static_cast<uint32_t>(master_id);
        } else {
            LOG_ERR("Motor error[%s]: invalid Damiao CAN ID %d or Master ID 0x%X (CAN ID must be 1~15, Master ID 0~0x7FF)\n",
                    motor_name_.c_str(), id, static_cast<unsigned>(master_id));
            can_info.can_id_ = 0;
            can_info.master_id_ = 0;
        }
    }

    DMMotor::~DMMotor() {
        if (registered_) {
            DMMotorManager::unregister_motor(*this);
        }
    }

    DMMotor::FeedbackSnapshot DMMotor::feedback() const {
        std::lock_guard lock(state_mutex_);
        return {motor_measure_, data_, feedback_time_};
    }

    bool DMMotor::offline() const {
        std::lock_guard lock(state_mutex_);
        return DeviceBase::offline();
    }

    void DMMotor::unpack(const can_frame &frame) {
        if (frame.can_id != can_info.master_id_) {
            return;
        }
        const auto feedback = DMProtocol::decode(frame, static_cast<uint16_t>(can_info.can_id_), ranges_);
        if (!feedback) {
            return;
        }
        std::lock_guard lock(state_mutex_);
        check_timeout_locked();
        motor_measure_.status = feedback->status;
        motor_measure_.id = feedback->id;
        motor_measure_.position = feedback->position_raw;
        motor_measure_.velocity = feedback->velocity_raw;
        motor_measure_.torque = feedback->torque_raw;
        motor_measure_.tmos = feedback->tmos;
        motor_measure_.trot = feedback->trot;

        data_.position = feedback->position;
        data_.velocity = feedback->velocity;
        data_.torque = feedback->torque;
        feedback_time_ = std::chrono::steady_clock::now();

        status_ = feedback->status;
        if (enabled_ && feedback->status == DMProtocol::kEnabled) {
            running_feedback_ = true;
        }
        if (!enabled_ && feedback->status == DMProtocol::kDisabled) {
            disable_pending_ = false;
        }
        if (feedback->status > DMProtocol::kEnabled) {
            fault_latched_ = true;
        }
        update_time();
    }

    void DMMotor::set(const float x) {
        if (mode_ == DMControlMode::Velocity) {
            set_velocity(x);
        } else {
            set_pos_vel(x, 0.f);
        }
    }

    void DMMotor::set_velocity(float velocity) {
        std::lock_guard lock(state_mutex_);
        if (!enabled_) return;
        torque_only_ = false;
        velocity = velocity >> controller;
        if (!std::isfinite(velocity)) {
            has_target_ = false;
            return;
        }
        target_velocity_ = std::clamp(velocity, -ranges_.vmax, ranges_.vmax);
        has_target_ = true;
    }

    void DMMotor::set_pos_vel(float position, float velocity, const float torque_feedforward,
                              std::optional<float> command_kd, std::optional<float> command_kp) {
        std::lock_guard lock(state_mutex_);
        if (!enabled_) return;
        torque_only_ = false;
        position = position >> controller;
        if (!std::isfinite(position) ||
            (command_kd && (!(*command_kd >= 0.f && *command_kd <= ranges_.kd_max) ||
                       !std::isfinite(velocity) || !std::isfinite(torque_feedforward)))) {
            clear_target_locked();
            return;
        }
        command_kd_ = command_kd;
        command_kp_ = command_kp;
        target_ = std::clamp(position, -ranges_.pmax, ranges_.pmax);
        target_velocity_ = std::isfinite(velocity) ? std::clamp(velocity, -ranges_.vmax, ranges_.vmax) : 0.f;
        target_torque_ = std::isfinite(torque_feedforward) ? std::clamp(torque_feedforward, -ranges_.tmax, ranges_.tmax) : 0.f;
        has_target_ = true;
    }

    void DMMotor::set_mit_torque(float nm) {
        std::lock_guard lock(state_mutex_);
        if (!enabled_ || mode_ != DMControlMode::MIT) return;
        command_kd_.reset();
        command_kp_.reset();
        torque_only_ = has_target_ = true;
        torque_sent_ = false;
        target_ = target_velocity_ = 0;
        target_torque_ = std::isfinite(nm) ? std::clamp(nm, -ranges_.tmax, ranges_.tmax) : 0.f;
    }

    void DMMotor::enable() {
        DMMotorManager::register_motor(*this);
        std::lock_guard lock(state_mutex_);
        check_timeout_locked();
        if (disable_pending_ && DeviceBase::offline()) {
            return;
        }
        if (registered_ && !enabled_) {
            clear_target_locked();
            status_ = 0xff;  // 等待本次使能后的确认
            disable_pending_ = false;
            enabled_ = true;
        }
    }

    void DMMotor::clear_target_locked() {
        command_kd_.reset();
        command_kp_.reset();
        torque_only_ = false;
        has_target_ = false;
        target_ = 0.f;
        target_velocity_ = 0.f;
        target_torque_ = 0.f;
    }

    void DMMotor::check_timeout_locked() {
        if (running_feedback_ && DeviceBase::offline()) {
            clear_target_locked();
            enabled_ = false;
            running_feedback_ = false;
            disable_pending_ = true;
        }
    }

    void DMMotor::disable() {
        std::lock_guard lock(state_mutex_);
        disable_pending_ = disable_pending_ || enabled_;
        enabled_ = false;
        running_feedback_ = false;
        fault_latched_ = false;
        clear_target_locked();
    }

    void DMMotor::send_frame(IO::Can_interface &can, const std::chrono::steady_clock::time_point &now) {
        std::lock_guard lock(state_mutex_);
        check_timeout_locked();
        const bool enabled = enabled_;
        // 未使能时也周期性发送失能帧，让电机在待机时持续回传位置/状态，
        // 对应 Python 版未使能时周期性发送 DISABLE_DATA 轮询反馈的行为。
        // 指令帧的 ID：MIT 模式是接收 ID，速度模式是 0x200 + 接收 ID。使能、失能帧也发到这个 ID。
        const uint32_t command_id = command_id_of(*this);
        if (enabled != previous_enabled_ || now - last_special_ >= kEnablePeriod) {
            can.send(DMProtocol::encode_enable(command_id, enabled));
            last_special_ = now;
            previous_enabled_ = enabled;
        }
        if (!enabled) {
            return;
        }
        // 只有已使能、在线、状态正常、且使能后收到过新的目标，才发指令；其余时候发零指令
        const bool command = enabled && has_target_ && !fault_latched_ && !DeviceBase::offline() &&
                             status_ == DMProtocol::kEnabled;
        if (mode_ == DMControlMode::Velocity) {
            can.send(DMProtocol::encode_velocity(command ? target_velocity_ : 0.f, can_info.can_id_));
            return;
        }
        if (command && torque_only_) {
            if (!torque_sent_) {
                torque_sent_ = can.send(DMProtocol::encode_mit(
                    0, 0, 0, 0, target_torque_, can_info.can_id_, ranges_));
            }
        } else if (command) {
            const float kp = command_kp_.value_or(kp_);
            const float kd = command_kd_.value_or(kd_);
            can.send(DMProtocol::encode_mit(target_, target_velocity_, kp, kd, target_torque_, can_info.can_id_, ranges_));
        } else {
            can.send(DMProtocol::encode_mit(0.f, 0.f, 0.f, 0.f, 0.f, can_info.can_id_, ranges_));
        }
    }

    namespace DMMotorManager {

        std::unordered_map<std::string, CanBlock> motors_map;
        std::mutex data_lock;
        std::jthread task_handle;

        void register_motor(DMMotor &motor) {
            std::unique_lock lock(data_lock);
            if (motor.registered_ || motor.can_info.can_id_ == 0) {
                return;
            }
            auto can_interface = IO::io<CAN>[motor.can_info.can_name_];
            if (can_interface == nullptr) {
                LOG_ERR("Motor error[%s]: can device is invalid\n", motor.motor_name_.c_str());
                return;
            }
            auto &[can_, motors_] = motors_map[motor.can_info.can_name_];
            can_ = can_interface;

            const uint32_t id = motor.can_info.can_id_;
            const uint32_t master_id = motor.can_info.master_id_;
            const auto command_id = command_id_of(motor);
            if (master_id == 0x7ff) {
                LOG_ERR("Motor error[%s]: feedback ID overlaps a command ID\n", motor.motor_name_.c_str());
                return;
            }
            for (const auto other_motor: motors_) {
                if (other_motor->can_info.can_id_ == id || other_motor->can_info.master_id_ == master_id ||
                    command_id_of(*other_motor) == master_id || other_motor->can_info.master_id_ == command_id) {
                    LOG_ERR("Motor error[%s, %s]: A can conflict occurred when registering motor\n",
                            other_motor->motor_name_.c_str(), motor.motor_name_.c_str());
                    return;
                }
            }
            // 达妙只比较帧 ID 的低 8 位。同一条总线上 ID 相同的 DJI 电调（反馈和指令都在 0x200 + ID）
            // 发出的帧会被它当成自己的指令，所以这种组合直接拒绝。
            // 这里只检查已经注册的 DJI 电机：要先注册 3508，再注册达妙。
            const auto dji_block = DJIMotorManager::motors_map.find(motor.can_info.can_name_);
            if (dji_block != DJIMotorManager::motors_map.end()) {
                for (const auto dji_motor: dji_block->second.motors_) {
                    const int dji_id = dji_motor->can_info.callback_flag;
                    constexpr uint32_t group_ids[] = {0x1ff, 0x200, 0x2ff};  // DJIMotorCanID order
                    const auto group_id = group_ids[static_cast<int>(dji_motor->can_info.can_id_)];
                    if ((dji_id & 0xff) == static_cast<int>(id & 0xff) || dji_id == static_cast<int>(master_id) ||
                        group_id == master_id || group_id == command_id) {
                        LOG_ERR("Motor error[%s, %s]: conflicting Damiao and DJI CAN addresses\n",
                                dji_motor->motor_name_.c_str(), motor.motor_name_.c_str());
                        return;
                    }
                }
            }

            // 分支 Callback_key 没有 try_register 接口，冲突已在上面手工检查
            motors_.reserve(motors_.size() + 1);
            can_->register_callback_key(master_id, [&motor](const can_frame &frame) {
                motor.unpack(frame);
            });
            motors_.push_back(&motor);
            motor.registered_ = true;
        }

        void unregister_motor(DMMotor &motor) {
            std::lock_guard lock(data_lock);
            auto &block = motors_map.at(motor.can_info.can_name_);
            motor.disable();
            motor.send_frame(*block.can_, std::chrono::steady_clock::now());
            block.can_->unregister_callback_key(motor.can_info.master_id_);
            std::erase(block.motors_, &motor);
            motor.registered_ = false;
        }

        void task(std::stop_token stop) {
            auto next = std::chrono::steady_clock::now();
            while (!stop.stop_requested()) {
                const auto now = std::chrono::steady_clock::now();
                data_lock.lock();
                for (auto &[can_name, can_block]: motors_map) {
                    if (can_block.can_ == nullptr) {
                        continue;
                    }
                    for (const auto motor: can_block.motors_) {
                        if (now < motor->next_send_) {
                            continue;
                        }
                        motor->send_frame(*can_block.can_, now);
                        const auto period = std::chrono::milliseconds(motor->send_period_ms_);
                        motor->next_send_ += period;
                        if (motor->next_send_ <= now) {
                            motor->next_send_ = now + period;
                        }
                    }
                }
                data_lock.unlock();
                next += kControlPeriod * (1 + (now - next) / kControlPeriod);
                std::this_thread::sleep_until(next);
            }
        }

        void start() {
            std::lock_guard lock(data_lock);
            if (!task_handle.joinable()) {
                task_handle = std::jthread(task);
            }
        }
    }
}  // namespace Hardware
