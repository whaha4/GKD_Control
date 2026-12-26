#pragma once

#include <atomic>
#include <cmath>
#include <cstdint>

namespace InfantryTunnelSafety {
static_assert(std::atomic<bool>::is_always_lock_free);
inline std::atomic<bool> stop_requested{false};
inline std::atomic<bool> stopped{false};
inline constexpr int park_timeout_s = 15;

struct RcSnapshot {
    int ch0 = 0, ch1 = 0, ch2 = 0, ch3 = 0, ch4 = 0;
    int s1 = 0, s2 = 0;
    uint64_t rx_ms = 0;
    bool valid = false;
    uint64_t neutral_epoch = 0;
    bool unlocked = false;

    bool fresh(uint64_t now, uint64_t timeout_ms) const {
        return valid && rx_ms != 0 && now >= rx_ms && now - rx_ms < timeout_ms;
    }

    bool centered(int deadband) const {
        const auto inside = [deadband](int ch) { return ch >= -deadband && ch <= deadband; };
        return inside(ch0) && inside(ch1) && inside(ch2) && inside(ch3);
    }

    // 在接收线程记录中断。即使两次控制周期之间又收到了回中帧，也不能接续旧计时。
    void stamp(uint64_t now, bool valid_frame, bool drive_switch, int deadband,
               uint64_t timeout_ms) {
        if (!fresh(now, timeout_ms) || !valid_frame || !drive_switch || !centered(deadband))
            ++neutral_epoch;
        rx_ms = now;
        valid = valid_frame;
    }
};

// 每帧在接收线程更新，避免两个控制周期之间的拨杆切换被吞掉。
struct ShootSwitches {
    bool friction = false;
    bool trigger = false;
    bool saw_s2_off = false;
    bool wait_release = true;
    bool check_speed = true;

    void reset_trigger() {
        trigger = false;
        wait_release = true;
        check_speed = true;
    }

    void update(bool allowed, bool s2_up, bool can_trigger, bool released, bool pressed) {
        if (!allowed) {
            *this = {};
            return;
        }
        // 归位结束或故障复位后，不能沿用之前的 S2 上位。
        if (!s2_up) saw_s2_off = true;
        friction = saw_s2_off && s2_up;
        if (!friction || !can_trigger) return reset_trigger();
        if (released) wait_release = false;
        trigger = !wait_release && pressed;
        if (!trigger) check_speed = true;
    }
};

inline bool friction_at_speed(float target, float ratio, float left, float right) {
    return target > 0.f && ratio > 0.f && std::isfinite(target) &&
           std::isfinite(left) && std::isfinite(right) &&
           left >= target * ratio && -right >= target * ratio;
}

struct NeutralHold {
    enum State { idle, started, waiting, ready };
    uint64_t first_ms = 0, epoch = 0;

    State update(const RcSnapshot &rc, bool eligible, uint64_t hold_ms) {
        if (!eligible) {
            first_ms = 0;
            return idle;
        }
        if (!first_ms || epoch != rc.neutral_epoch || rc.rx_ms < first_ms) {
            epoch = rc.neutral_epoch;
            first_ms = rc.rx_ms;
            return started;
        }
        // 同一帧重复读取不能推进计时。
        return rc.rx_ms - first_ms >= hold_ms ? ready : waiting;
    }
};

// 调用方持有 infantry_tunnel_mtx。故障交给云台线程锁定，期间恢复收帧也不能恢复旧驾驶授权。
template<class RobotSet>
bool drive_allowed(RobotSet &rs, bool fresh, bool drive_switch) {
    if (rs.infantry_tunnel_drive && !fresh && !rs.infantry_tunnel_fault) {
        rs.infantry_tunnel_fault_reason = "Chassis RC timeout or invalid frame";
        rs.infantry_tunnel_fault = true;
    }
    return rs.infantry_tunnel_drive && !rs.infantry_tunnel_fault && fresh && drive_switch;
}

constexpr bool valid_limit(float limit, float tmax) {
    return limit > 0 && limit < tmax;
}

inline bool torque_trip(float torque, float limit, float tmax) {
    return !valid_limit(limit, tmax) || !std::isfinite(torque) || std::abs(torque) >= limit;
}
}  // namespace InfantryTunnelSafety
