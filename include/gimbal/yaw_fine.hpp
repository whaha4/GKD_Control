#pragma once
#include <algorithm>
#include <cmath>

namespace Gimbal::InfantryTunnelYaw {
// Fixed, supervised follow experiment. No trajectories or gains come from TCP.
struct Fine {
    struct Gains {
        float kp = 20, damp = .7f, ff = .6f, follow = 1.6f, kd = 10, lead = 1.0f, accel = 350;
        template<class T> void read(const T &p) {
            *this = {p.yaw_pos_kp, p.yaw_damp_nm_s_per_rad, p.yaw_rate_ff,
                     p.follow_kp, p.follow_kd, p.follow_rate_ff, p.yaw_accel_deg_s2};
        }
        template<class T> void apply(T &p) const {
            p.yaw_pos_kp = kp;
            p.yaw_damp_nm_s_per_rad = damp;
            p.yaw_rate_ff = ff;
            p.follow_kp = follow;
            p.follow_kd = kd;
            p.follow_rate_ff = lead;
            p.yaw_accel_deg_s2 = accel;
        }
    };
    struct Metrics {
        float rms = 0, overshoot = 0, rebound = 0, settling = 0, angle = 0, effort = 0;
        float score() const {
            auto grade = [](float v, float scale) { return 1.f / (1.f + v / scale); };
            return 30*grade(rms,2) + 20*grade(overshoot,10) + 20*grade(rebound,1)
                 + 15*grade(settling,.4f) + 10*grade(angle,1) + 5*grade(effort,1);
        }
    };
    // Group 0 is a short travel check. Group 1 is the baseline, 2..15 vary
    // seven coordinates in pairs, 16..17 refine, 18 repeats the baseline,
    // 19..20 repeat the provisional winner. Rank only complete paired legs.
    static constexpr int count = 20;
    Gains base{}, trial{}, center{}, winner{}, previous{};
    Metrics measured{}, result{};
    float first_score = 0, base_repeat = 0, repeat = 0, initial_best = -1;
    float elapsed = 0;
    int winner_id = 0;
    bool checked = false, accepted = false;
    double speed_sq = 0, cruise_s = 0, angle_sq = 0, effort_sq = 0, total_s = 0;
    int leg = 0, reversals = 0, sign = 0;
    float signed_wheel_time = 0, moving_time = 0, quiet = 0, stop_peak = 0;
    float excessive = 0;

    void begin() {
        const auto saved = base;
        *this = {};
        base = center = winner = trial = saved;
    }
    void next(int id) {
        if (id == 1 || id == 18) { trial = base; return; }
        if (id >= 19) { trial = winner; return; }
        if (id % 2 == 0) center = winner;
        trial = center;
        const float d = id % 2 ? 1.f : -1.f;
        switch ((id - 2) / 2) {
            case 0: trial.kp += d * 2; break;
            case 1: trial.damp += d * .12f; break;
            case 2: trial.ff += d * .08f; break;
            case 3: trial.follow += d * .15f; break;
            case 4: trial.kd += d * 2; break;
            case 5: trial.lead += d * .05f; break;
            case 6: trial.accel += d * 40; break;
            case 7: trial.kp += d; trial.damp += d * .05f; break;
        }
    }
    void rank(int id, float &score, float &best) {
        measured.rms = std::sqrt(speed_sq / cruise_s);
        measured.angle = std::sqrt(angle_sq / total_s);
        measured.effort = std::sqrt(effort_sq / total_s);
        result = measured;
        previous = trial;
        score = result.score();
        if (id == 1) first_score = score;
        if (id <= 17 && score > initial_best) {
            winner = trial;
            initial_best = best = score;
            winner_id = id;
        }
        if (id == 18) base_repeat = score;
        if (id == 19) repeat = score;
        if (id == 20) {
            // Both repeats must beat the stronger baseline by a full point.
            accepted = winner_id != 1 && std::min(score,repeat) > std::max(first_score,base_repeat) + 1;
            if (!accepted) { winner = base; winner_id = 1; best = (first_score + base_repeat) / 2; }
            else best = (initial_best + score + repeat) / 3;
        }
    }
    void reset_leg() {
        signed_wheel_time = moving_time = quiet = stop_peak = excessive = 0;
        reversals = sign = 0;
    }

    template<class Input>
    const char *step(const Input &x, float dt, float seconds, float origin, float &target,
                     float &rate, int &completed, float &score, float &best, bool &advance) {
        elapsed = seconds;
        const bool probe = !checked;
        const float speed = probe ? 5.f : 20.f;
        const float span = probe ? 3.f : 43.f;
        const float duration = probe ? 1.8f : 3.6f;
        const float ramp = probe ? .15f : speed / trial.accel;
        const float stop_at = span / speed + ramp * .5f;
        const float t = seconds - leg * duration;
        const float dir = leg ? -1.f : 1.f;
        const float u = std::clamp(t, 0.f, stop_at);
        const float distance = u < ramp ? .5f * speed * u * u / ramp : speed * (u - .5f * ramp);
        const float offset = leg ? span - distance : distance;
        target = std::remainder(origin + offset, 360.f);
        rate = t >= stop_at ? 0 : dir * speed * std::min(1.f, u / ramp);
        const float delta = std::remainder(x.world - target, 360.f);
        const float error = std::abs(delta);
        if (!std::isfinite(x.wheel_mean) || !std::isfinite(x.current) || error >= 4)
            return "Invalid feedback or yaw error >= 4 deg";
        const float progress = dir * x.gyro;
        // FOLLOW_GIMBAL can still be catching up after the 3 degree probe.
        // Only wheel evidence gets extra time, never the trajectory or scoring.
        if (t < stop_at + (probe ? .25f : 0.f)) {
            if (t > .35f && dir * x.wheel_mean < -.025f)
                return "Chassis direction mismatch";
            if (dir * x.wheel_mean > .01f) signed_wheel_time += dt;
        }
        if (t < stop_at) {
            if (progress > speed * .35f) moving_time += dt;
            if (t > .35f && progress < -speed * .6f) return "Gimbal direction mismatch";
            if (t > ramp + .35f && std::abs(progress - speed) > .65f * speed)
                excessive += dt;
            if (excessive > .25f) return "Excessive speed error";
            measured.overshoot = std::max(measured.overshoot, 100 * (progress / speed - 1));
            if (t > ramp + .35f) {
                speed_sq += dt * (progress - speed) * (progress - speed);
                cruise_s += dt;
            }
        } else {
            const float tail = t - stop_at;
            stop_peak = std::max(stop_peak, dir * delta);
            measured.rebound = std::max(measured.rebound, stop_peak - dir * delta);
            if (error > .5f || std::abs(x.gyro) > 4 || std::abs(x.relative) > 1.5f || x.wheel_peak > .04f) {
                measured.settling = std::max(measured.settling, tail);
                quiet = 0;
            } else quiet += dt;
            if (std::abs(x.gyro) > 6) {
                const int s = x.gyro > 0 ? 1 : -1;
                if (sign && sign != s && ++reversals >= 3) return "Persistent oscillation";
                sign = s;
            }
        }
        angle_sq += dt * error * error;
        effort_sq += dt * (x.torque*x.torque + x.current*x.current / 4000000.f);
        total_s += dt;
        if (t < duration) return nullptr;
        if (moving_time < (probe ? .12f : 1.4f)) return "Insufficient gimbal response";
        if (signed_wheel_time < (probe ? .025f : 1.f))
            return leg ? "Insufficient reverse follow time" : "Insufficient forward follow time";
        if (quiet < .18f || std::abs(x.velocity) > 5) return "Not stable for 180 ms";
        reset_leg();
        if (++leg == 1) return nullptr;
        if (!probe) {
            if (cruise_s < 3 || total_s < 7.1) return "Insufficient samples";
            rank(++completed, score, best);
        }
        checked = true;
        if (completed < count) next(completed + 1);
        target = origin;
        rate = elapsed = 0;
        leg = 0;
        speed_sq = cruise_s = angle_sq = effort_sq = total_s = 0;
        measured = {};
        advance = true;
        return nullptr;
    }
};
} // namespace Gimbal::InfantryTunnelYaw
