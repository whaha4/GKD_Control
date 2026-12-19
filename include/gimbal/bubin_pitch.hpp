#pragma once

#include <algorithm>
#include <cmath>

namespace Gimbal::BubinPitch {
inline constexpr float bottom_margin_deg = 0.80f; // 给惯性和静差预留的行程

// 位置误差在起动时积累。追上规划速度后，逐步撤去推动超速的那部分力矩，
// 仍保留负载补偿、实际制动力及静态位置保持。速度单位 rad/s。
inline float tracking_torque(float feedback, float ref, float measured) {
    if (measured * ref <= 0.f) return feedback;
    const float excess = std::abs(measured) - std::abs(ref);
    if (excess <= 0.f) return feedback;
    if (feedback * measured > 0.f)
        feedback *= std::max(0.f, 1.f - excess / .22f);
    return feedback - std::copysign(std::min(1.f, 2.0f * excess), measured);
}


// 自由升降数据的初始拟合。角度为颈部输出轴 rad，限制到采样范围内。
inline float neck_gravity(float angle) {
    angle = std::clamp(angle, -2.34f, -1.18f);
    return -1.60f * std::sin(angle) - 1.13f * std::cos(angle);
}
inline float head_gravity(float neck_angle) {
    return -0.68f + 0.26f * std::cos(std::clamp(neck_angle, -2.34f, -1.18f));
}

// 只对平滑的规划量求差分。停止或切换方向时不把单拍的突变当作实际加速度。
struct RateReference {
    float rate = 0.f, accel = 0.f;
    void update(float request, float max_accel, float dt, float limit) {
        request = std::clamp(request, -limit, limit);
        if (dt <= 0 || dt > .02f || request == 0.f || rate * request < 0.f) {
            rate = accel = 0.f;
            return;
        }
        const float dv = std::clamp(request - rate, -max_accel * dt, max_accel * dt);
        rate = std::clamp(rate + dv, -limit, limit);
        accel = dv / dt;  // 限速强制截断的部分不参与惯性前馈
    }
};

struct MitCommand {
    float velocity = 0.f, tff = 0.f, estimated = 0.f;
};

// kp_motor = 0。速度误差只由 MIT Kd 计算一次。按本帧速度估算合力矩，
// 约束 t_ff 和估算值。实际驱动器仍受延迟、量化影响，独立反馈保护不可省略。
inline MitCommand mit_command(float target, float measured, float kd, float base,
                              float limit, float& integral, float di,
                              bool forbid_negative = false, bool forbid_positive = false) {
    limit = std::clamp(limit, 0.f, 5.f);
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

// 从低速接近起点到标称顶位平滑撤掉前馈，顶位外不再主动给速度。
inline float approach_weight(float angle, float start, float end) {
    const float x = std::clamp((end - angle) / (end - start), 0.f, 1.f);
    return x * x * (3.f - 2.f * x);
}

// 根据实测速度超前扣除制动距离。速度使用 °/s，加速度使用 °/s²。
// 原斜坡已计算规划速度的停车距离，此处只扣除额外动能及约 25 ms 的响应距离。
inline float brake_room(float room, float closing, float plan, float accel) {
    closing = std::max(0.f, closing);
    return std::max(0.f, room - .025f * closing -
        std::max(0.f, closing * closing - plan * plan) / (2.f * std::max(1.f, accel)));
}


// 允许从限位外单向、限速回到行程内，不能把上电角度当成新的行程端点。
inline float travel(float cmd, float step, float lo, float hi) {
    return std::clamp(cmd + step, std::min(cmd, lo), std::max(cmd, hi));
}

// 限加加速度的速度规划。根据距低速段的距离提前制动，保留加速度回零的余量。
struct NeckRamp {
    float accel = 0;
    float advance(float speed, float request, float remaining, float end_speed,
                  float zone, float max_accel, float jerk, float dt) {
        if (dt <= 0) return speed;
        if (max_accel <= 0 || jerk <= 0) { accel = 0; return 0; }
        const float vmax = std::abs(request);
        const float end = std::min(end_speed, vmax);
        const float reserve = std::min(0.55f, vmax * (0.5f * max_accel / jerk + dt));
        // 下行最后一小段用连续斜率接到末速，避免速度上限突然变平产生停顿。
        float dist = std::max(0.f, remaining - reserve);
        if (request < 0.f && reserve > 0.f && remaining < 2.f * reserve) {
            const float room = std::max(remaining, 0.f);
            dist = room * room / (4.f * reserve);
        }
        const float braking = std::min(max_accel, (vmax*vmax - end*end) /
                                       (2.f * std::max(0.1f, zone - reserve)));
        const float cap = std::sqrt(end*end + 2.f * braking * dist);
        const float goal = std::copysign(std::min(vmax, cap), request);
        const float dv = goal - speed;
        const float da = jerk * dt;
        if (std::abs(dv) < 0.12f && std::abs(accel) < da * 0.5f) {
            accel = 0.f;
            return goal;
        }
        const float desired = std::copysign(std::min(max_accel,
            std::sqrt(2.f * jerk * std::abs(dv) + 0.25f * da * da) - 0.5f * da), dv);
        accel = std::clamp(accel + std::clamp(desired - accel, -da, da),
                           -max_accel, max_accel);
        // 安全停顿及越界优先，不因加速度惯性继续加速。
        if (request == 0 && accel * speed > 0) accel = 0;
        if (request == 0 && std::abs(speed) <= std::abs(accel * dt)) {
            accel = 0;
            return 0;
        }
        return speed + accel * dt;
    }
};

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

struct NeckGuard {
    Dwell stall, approach, level;

    const char *fault(double now, bool approaching, bool tracking, float error,
                      float speed, float approach_timeout, float stall_timeout) {
        if (approach.elapsed(approaching, now, approach_timeout))
            return "颈部接近限位超时，未确认接触";
        if (stall.elapsed(tracking && std::abs(error) >= 4.0f && std::abs(speed) < 2.0f,
                          now, stall_timeout))
            return "颈部跟踪误差过大且持续低速，疑似堵转";
        return nullptr;
    }
};

// 角度和速度均使用世界系的度、度/秒。这里不做电机方向转换。
struct Target {
    float deg = 0, rate = 0;
    bool suspended = false;
    float weight = 1.f;

    float advance(float request, float accel, float dt, float lo, float hi,
                  float pitch, float raw, float margin) {
        // 快速转向时两个估计可能差数度。暂停推进目标和外环，恢复时保留原目标。
        const float gap = std::abs(pitch - raw);
        suspended = gap > (suspended ? 1.5f : 3.0f);
        // 分歧渐增时平滑减弱外环。严重分歧立即停，恢复时用 0.25 s 淡入。
        const float confidence = std::clamp((3.f - gap) / 1.5f, 0.f, 1.f);
        const float target = confidence * confidence * (3.f - 2.f * confidence);
        weight = suspended ? 0.f : std::min(target, weight + 4.f * std::max(0.f, dt));
        if (suspended || request == 0 || accel <= 0 || dt <= 0) {
            rate = 0;
            return 0;
        }
        const float lower = lo + margin, upper = hi - margin;
        const float room = request > 0 ? upper - std::max({deg, pitch, raw})
                                       : std::min({deg, pitch, raw}) - lower;
        const float braking = std::sqrt(2.f * accel * std::max(0.f, room));
        if (request * rate < 0) rate = 0;
        rate += std::clamp(request - rate, -accel * dt, accel * dt);
        rate = std::clamp(rate, -braking, braking);
        const float prev = deg;
        deg = std::clamp(deg + rate * dt, lower, upper);
        return (deg - prev) / dt;
    }
};

// 两个估计任一接近边界就减速，越界后始终允许向内恢复。
inline float limit_step(float step, float sign, float pitch, float raw,
                        float lo, float hi, float dt, float zone) {
    const float room = sign * step > 0 ? hi - std::max(pitch, raw)
                                       : std::min(pitch, raw) - lo;
    if (room <= 0) return 0;
    if (room >= zone) return step;
    // 以剩余距离限制外推速度，同时限制单拍位移。
    return std::copysign(std::min(std::abs(step), room * std::min(1.f, 10.f * dt)), step);
}

}  // namespace Gimbal::BubinPitch
