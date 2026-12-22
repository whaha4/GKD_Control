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
    const float excess = std::max(0.f, closing * closing - plan * plan);
    return std::max(0.f, room - .025f * closing - .5f * excess / std::max(1.f, accel));
}

// 下行末端遇阻时适当减弱制动，脱离阻力后提前收回修正。单位 °、°/s、N·m。
struct BottomTrim {
    float filtered = 0.f;
    bool valid = false;
    float update(float remaining, float plan, float measured, float dt) {
        if (plan >= 0.f || remaining >= 2.f || dt <= 0.f || dt > .020f) {
            valid = false;
            return 0.f;
        }
        if (!valid) filtered = measured;
        valid = true;
        filtered += dt / (.015f + dt) * (measured - filtered);
        // 只在下行速度回升时做短时预测。最后 0.3° 撤掉向下修正，保留制动。
        const float predicted = measured + 1.5f * std::min(0.f, measured - filtered);
        const float weight = std::min(1.f, 2.f - remaining);
        constexpr float gain = 4.f * 0.01745329252f; // 4 N·m/(rad/s)
        if (predicted < plan)
            return weight * std::min(.30f, gain * (plan - predicted));
        // 仅在慢于规划且低于 8°/s 时辅助下行，正常减速时不额外制动。
        const float deficit = std::max(0.f, predicted - std::max(plan, -8.f));
        const float fade = std::clamp(remaining / .30f, 0.f, 1.f);
        return -weight * fade * std::min(.30f, gain * deficit);
    }
};

// 允许从限位外单向、限速回到行程内，不能把上电角度当成新的行程端点。
inline float travel(float cmd, float step, float lo, float hi) {
    return std::clamp(cmd + step, std::min(cmd, lo), std::max(cmd, hi));
}

// 限加加速度的速度规划。根据距低速段的距离提前制动，保留加速度回零的余量。
struct NeckRamp {
    float accel = 0;
    BottomTrim bottom_trim;
    float advance(float speed, float request, float remaining, float end_speed,
                  float zone, float max_accel, float jerk, float dt) {
        if (dt <= 0) return speed;
        if (max_accel <= 0 || jerk <= 0) { accel = 0; return 0; }
        const float vmax = std::abs(request);
        const float end = std::min(end_speed, vmax);
        // 输入可以覆盖 float 的有限范围，用 double 计算乘积和速度平方以免溢出。
        const float reserve = static_cast<float>(std::min(0.55, vmax * (0.5 * max_accel / jerk + dt)));
        // 平滑收敛到末速。上行在入段前摊开减速，避免实速先掉下去再回升。
        // 下行保留原斜坡余量。两向的实际行程边界仍由调用方约束。
        const float d = std::max(0.f, remaining);
        const float blend = request > 0.f ? 4.f * reserve : reserve;
        const float dist = blend > 0.f ? d * d / (d + blend) : d;
        const double vmax2 = static_cast<double>(vmax) * vmax;
        const double braking = std::min<double>(max_accel, (vmax2 - end*end) /
                                                 (2.0 * std::max(0.1f, zone - reserve)));
        // 高速下不能用起步加速度推断机构一定来得及刹停。按剩余行程预留
        // 制动距离，270°/s² 仅用于估计停车距离，起步和加速仍用用户设定。
        constexpr double brake_reference = 270.0;
        const double cap = std::sqrt(end*end + 2.0 * std::min(braking, brake_reference) * dist);
        const float goal = std::copysign(static_cast<float>(std::min<double>(vmax, cap)), request);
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

// 连续制动包络，解 v * delay + v² / (2a) <= room。角度用度，时间用秒。
inline float stopping_rate(float room, float decel, float delay) {
    if (room <= 0.f || decel <= 0.f) return 0.f;
    const float dv = decel * delay;
    return (2.f * decel * room) / (std::sqrt(dv*dv + 2.f*decel*room) + dv);
}

// 角度和角速度均在世界系。摇杆回中冻结目标，姿态分歧时停止推进。
struct Target {
    float deg = 0.f, rate = 0.f;
    bool suspended = false;
    float weight = 1.f;
    float integral_deg_s = 0.f;
    float last_request = 0.f;

    // 穿过摇杆死区仍记住上次方向。只有反打才进入制动，末端回弹不切断纠偏。
    bool brake_on_reversal(float request, float encoder_rate, float imu_rate) {
        if (request == 0.f) return false;
        const float sign = std::copysign(1.f, request);
        if (request * last_request < 0.f &&
            std::min(sign * encoder_rate, sign * imu_rate) < -5.f) return true;
        last_request = request;
        return false;
    }

    void update(float request, float dt, float gap, float lo, float hi) {
        suspended = gap > (suspended ? 1.5f : 3.f);
        const float confidence = std::clamp((3.f - gap) / 1.5f, 0.f, 1.f);
        weight = suspended ? 0.f : std::min(confidence * confidence * (3.f - 2.f * confidence),
                                             weight + 4.f * dt);
        const float prev = deg;
        if (!suspended) deg = std::clamp(deg + request * dt, lo, hi);
        rate = (deg - prev) / dt;
    }
};

}  // namespace Gimbal::BubinPitch
