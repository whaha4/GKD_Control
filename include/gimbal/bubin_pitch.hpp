#pragma once

#include <algorithm>
#include <cmath>
#include <optional>

namespace Gimbal::BubinPitch {
inline constexpr float neck_torque_ceiling_nm = 10.f;  // DM4340 软件指令上限
inline constexpr float bottom_margin_deg = 0.80f; // 给惯性和静差预留的行程
// 上升规划使用输出轴角度和速度。前视量和制动余量来自离线模型。
inline constexpr float rise_lead_deg = 5.f;
inline constexpr float approach_final_deg_s = 10.f;
inline float rise_speed(float cmd, float actual, float measured, float correction,
                        float zone, float entry, float brake, float vmax) {
    constexpr float preview_s = .015f, margin_deg = .5f, brake_delay_s = .050f;
    const float projected = actual + preview_s * std::max(0.f, measured);
    const float room = std::max(0.f, zone - margin_deg - std::max(cmd, projected));
    // 预留制动响应时间，解 (v² - entry²)/(2a) + (v - entry) * delay = room。
    const float offset = brake * brake_delay_s;
    const float v0 = entry + offset;
    const float cap = std::sqrt(v0 * v0 + 2.f * brake * room) - offset;
    // 最后 6° 逐渐撤掉速度变化修正，平滑接到低速段。
    return std::clamp(cap + correction * std::clamp(room / 6.f, 0.f, 1.f), 0.f, vmax);
}

// 自由升降数据的初始拟合。角度为颈部输出轴 rad，限制到采样范围内。
inline float neck_gravity(float angle) {
    angle = std::clamp(angle, -2.34f, -1.18f);
    return -1.60f * std::sin(angle) - 1.13f * std::cos(angle);
}
inline float head_gravity(float neck_angle) {
    return -0.68f + 0.26f * std::cos(std::clamp(neck_angle, -2.34f, -1.18f));
}

struct MitCommand {
    float velocity = 0.f, tff = 0.f, estimated = 0.f;
};

// kp_motor = 0。速度误差只由 MIT Kd 计算一次。按本帧速度估算合力矩，
// 约束 t_ff 和估算值。实际驱动器仍受延迟、量化影响，估计值不能保证实测峰值。
inline MitCommand mit_command(float target, float measured, float kd, float base,
                              float limit, float& integral, float di,
                              bool forbid_negative = false, bool forbid_positive = false) {
    limit = std::clamp(limit, 0.f, neck_torque_ceiling_nm);
    if (forbid_negative) target = std::max(0.f, target);
    if (forbid_positive) target = std::min(0.f, target);
    // 不允许单独的速度前馈在静止时就超过限幅。
    if (kd > 0.f) target = std::clamp(target, -limit/kd, limit/kd);
    const float damping = kd * (target - measured);
    float lo = std::max(-limit, -limit - damping);
    float hi = std::min( limit,  limit - damping);
    if (forbid_negative) lo = std::max(lo, 0.f);
    if (forbid_positive) hi = std::min(hi, 0.f);
    // 极小的软件限幅可能小于被动阻尼，此时撤销主动驱动，不能反向加力抵消保护。
    if (lo > hi || limit == 0.f) {
        integral = 0.f;
        return {0.f, 0.f, -kd * measured};
    }
    integral = std::clamp(integral, -limit, limit);
    const float raw = base + integral;
    if ((raw < hi || di < 0.f) && (raw > lo || di > 0.f))
        integral = std::clamp(integral + di, -limit, limit);
    const float ff = std::clamp(base + integral, lo, hi);
    return {target, ff, ff + damping};
}

// 允许从限位外单向、限速回到行程内，不能把上电角度当成新的行程端点。
inline float travel(float cmd, float step, float lo, float hi) {
    return std::clamp(cmd + step, std::min(cmd, lo), std::max(cmd, hi));
}

// 下行使用线性斜坡，仅按剩余距离限制目标速度。单位 °、°/s、°/s²。
inline float ramp_speed(float speed, float request, float remaining, float end_speed,
                        float accel, float dt) {
    if (accel <= 0.f || request == 0.f) return 0.f;
    // 每剩 1° 允许多 6°/s。下行末端保留爬行速度，避免无限逼近终点。
    const float cap = std::max(.8f, end_speed + 6.f * std::max(0.f, remaining));
    const float goal = std::clamp(request, -cap, cap);
    return speed + std::clamp(goal - speed, -accel * dt, accel * dt);
}

struct Dwell {
    double start = -1;
    bool elapsed(bool condition, double now, double seconds) {
        if (!condition) {
            start = -1;
            return false;
        }
        if (start < 0) start = now;
        return now - start >= seconds;
    }
};

// B 模式使用电机坐标，deg 和 rate 都以 4310 编码器正向为正。
// 切入 B 时从实测角向标定水平点过渡，首次手动或联动输入结束回平。
struct Target {
    float deg = 0.f, rate = 0.f, integral_deg_s = 0.f;
    bool manual = false, centering = false, linked = false;

    void update(bool enabled, float measured, std::optional<float> stick_deg,
                float speed, float step, float dt);
};
}  // namespace Gimbal::BubinPitch
