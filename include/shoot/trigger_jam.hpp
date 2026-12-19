#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace Shoot {
// bubin 拨弹 DM4310（速度模式）卡弹检测与短暂反转脱困。
// 前进指令下速度长时间很低而力矩偏高，判定为卡弹：反向转一段“back_time”
// 把挤住的弹丸退开，然后恢复前进。连续多次反转仍卡住则报故障，交给外部锁定。
struct TriggerJam {
    enum class State : uint8_t { Feed = 0, Reverse = 1, Cooldown = 2 };

    struct Config {
        float speed_threshold = 1.0f;   // rad/s：|反馈速度| 低于此值视为堵转
        float torque_threshold = 3.0f;  // N·m：|反馈力矩| 高于此值视为受阻
        float detect_time = 0.15f;      // s：堵转持续该时间才判定卡弹
        float back_speed = 4.0f;        // rad/s：反转脱困速度（方向与前进相反）
        float back_time = 0.15f;        // s：反转持续时间（约 back_speed*back_time 弧度）
        float cooldown_time = 0.10f;    // s：反转后恢复前进、暂不判卡的窗口
        float clear_time = 0.30f;       // s：连续正常转动该时间清零重试计数
        int max_retries = 3;            // 连续反转达到该次数后再次判卡则报故障
    };

    State state = State::Feed;
    float timer = 0.0f;       // 当前状态计时（s）
    float clear_timer = 0.0f; // 正常转动累计时间（s）
    int retries = 0;          // 本轮射击连续脱困次数
    bool just_tripped = false;  // 本周期刚进入反转（日志用）
    bool just_cleared = false;  // 本周期刚恢复正常并清零重试计数（日志用）
    bool fault = false;         // 重试次数耗尽仍未解除

    void reset() { *this = {}; }

    float step(const Config &p, float forward, float velocity, float torque, float dt) {
        just_tripped = false;
        just_cleared = false;
        if (!std::isfinite(forward) || !std::isfinite(velocity) ||
            !std::isfinite(torque) || !std::isfinite(dt) || dt <= 0.0f) {
            reset();
            return std::isfinite(forward) ? forward : 0.0f;
        }
        // 目标速度为 0 时不做卡弹判定，也不反转。
        if (std::abs(forward) < 0.05f) {
            reset();
            return forward;
        }
        dt = std::min(dt, 0.05f);
        const float forward_sign = std::copysign(1.0f, forward);
        const float back = -forward_sign * std::max(0.0f, p.back_speed);

        switch (state) {
            case State::Feed: {
                if (std::abs(velocity) >= p.speed_threshold) {
                    clear_timer += dt;
                    if (clear_timer >= p.clear_time) {
                        clear_timer = 0.0f;
                        if (retries > 0) {
                            retries = 0;
                            just_cleared = true;
                        }
                    }
                } else {
                    clear_timer = 0.0f;
                }
                const bool stalled = std::abs(velocity) < p.speed_threshold &&
                                     std::abs(torque) > p.torque_threshold;
                timer = stalled ? timer + dt : 0.0f;
                if (timer >= p.detect_time) {
                    timer = 0.0f;
                    if (retries >= p.max_retries) {
                        fault = true;
                        return 0.0f;
                    }
                    ++retries;
                    state = State::Reverse;
                    just_tripped = true;
                    return back;
                }
                return forward;
            }
            case State::Reverse:
                timer += dt;
                if (timer >= p.back_time) {
                    timer = 0.0f;
                    state = State::Cooldown;
                }
                return back;
            case State::Cooldown:
                timer += dt;
                if (timer >= p.cooldown_time) {
                    timer = 0.0f;
                    state = State::Feed;
                }
                return forward;
        }
        return forward;
    }
};
}  // namespace Shoot
