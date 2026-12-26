#pragma once

#include "yaw_fine.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <sstream>
#include <string>

namespace Gimbal::InfantryTunnelYaw {
// All accesses except the immutable startup flag are under Robot_set::infantry_tunnel_mtx.
// The network can request a fixed experiment, never supply its trajectory or gains.
struct Sweep {
    using Clock = std::chrono::steady_clock;
    using Time = Clock::time_point;
    enum Phase { idle, waiting, running, done, aborted };
    bool enabled = false, follow = false, ready = false;
    const char *cancel = nullptr;  // First request only. Always a string literal.
    bool fine = false;
    bool local = false; // Selected at process startup only. A local run is one-shot.
    bool saw_middle = false;
    Time up_since{}, last_rc{}, confirm_since{};
    Fine search{};
    Phase phase = idle;
    Time heartbeat{}, requested{}, start{}, last{};
    int completed = 0;
    float origin = 0, target = 0, rate = 0;
    float last_score = -1, best_score = -1, best_kp = 0, best_damp = 0;
    double loss = 0, seconds = 0;
    float overshoot = 0, residual = 0;
    bool positive = false, negative = false;
    float follow_tail = 0;
    bool wheels_moved = false;

    bool active() const { return phase == waiting || phase == running; }
    bool allow_follow(Time now) const {
        return enabled && follow && phase == running && !cancel && supervised(now) &&
               now - last < std::chrono::milliseconds(30);
    }
    bool supervised(Time now) const {
        if (!local) return now < heartbeat;
        return fine && follow && last_rc != Time{} && now >= last_rc &&
               now - last_rc < std::chrono::milliseconds(100);
    }
    float kp() const { return 12.f + 4.f * (completed / 3); }
    float damp() const { return 0.5f + 0.3f * (completed % 3); }

    template<class Tune> void override_gains(Tune &t) const {
        if (phase != running) return;
        if (fine) {
            search.trial.apply(t);
            t.yaw_ki = 0;
            t.yaw_max_torque_nm = std::min(1.5f, t.yaw_max_torque_nm);
            return;
        }
        t.yaw_pos_kp = kp();
        t.yaw_damp_nm_s_per_rad = damp();
        t.yaw_ki = 0;
        t.yaw_max_torque_nm = std::min(1.5f, t.yaw_max_torque_nm);
    }

    void stop(const char *reason = "ID7 stop requested") {
        ready = false;
        if (active() && !cancel) cancel = reason;
    }
    void locked() {
        stop();
        if (enabled) phase = aborted;
    }

    void request(Time now) {
        if (fine) search.begin();
        wheels_moved = false;
        follow_tail = 0;
        cancel = nullptr;
        ready = positive = negative = false;
        completed = 0;
        loss = seconds = overshoot = residual = 0;
        last_score = best_score = -1;
        best_kp = best_damp = 0;
        phase = waiting;
        requested = last = now;
    }

    std::string command(const std::string &line, Time now, double elapsed) {
        if (line == "YSTOP" || line.starts_with("YSTOP ")) {
            // Unknown stop tags still stop. Never store client-provided text.
            if (line == "YSTOP BUTTON") stop("ID7 stop button pressed");
            else if (line == "YSTOP ESC") stop("ID7 Esc pressed");
            else if (line == "YSTOP REPORT") stop("ID7 ranking window closed");
            else if (line == "YSTOP CLOSE") stop("ID7 GUI closed");
            else if (line == "YSTOP DISCONNECT") stop("ID7 host disconnected");
            else if (line == "YSTOP RX") stop("ID7 telemetry timeout (150 ms)");
            else if (line == "YSTOP UI") stop("ID7 GUI timeout (250 ms)");
            else if (line == "YSTOP LIMIT") stop("ID7 host tuning timeout");
            else if (line == "YSTOP DATA") stop("ID7 invalid telemetry");
            else if (line == "YSTOP QUEUE") stop("ID7 telemetry queue full");
            else if (line == "YSTOP REJECT") stop("ID7 command rejected");
            else stop();
            return "OK YSTOP\n";
        }
        if (!enabled) return "ERR yaw bench disabled\n";
        if (local) return "ERR local yaw requires remote control switch\n";
        std::istringstream in(line);
        std::string op, extra;
        double stamp;
        if (!(in >> op >> stamp) || in >> extra || !std::isfinite(stamp) ||
            stamp < 0 || stamp > elapsed + .001 || elapsed - stamp > .15) {
            if (op == "YKEEP") stop("ID7 stale or invalid timestamp");
            return "ERR stale yaw telemetry\n";
        }
        if (op == (fine ? "YFINE" : follow ? "YFSTART" : "YSTART")) {
            if (!ready || active()) return "ERR yaw not ready\n";
            request(now);
        } else if (op != "YKEEP" || !active() || cancel || now >= heartbeat) {
            return "ERR yaw inactive\n";
        }
        heartbeat = now + std::chrono::milliseconds(250);
        return "OK " + op + "\n";
    }

    struct Input {
        bool safe, up, middle;
        float world, relative, velocity, gyro, torque, command;
        float wheel_peak = 0, wheel_mean = 0, current = 0;
        std::uint64_t rc_rx_ms = 0;
        bool log_ok = false;
    };

    // Return a reason for immediate latched shutdown in the gimbal thread.
    const char *tick(Time now, Input x) {
        if (!enabled) return nullptr;
        const bool sane = x.safe && std::isfinite(x.world) && x.wheel_peak < (follow ? .25f : .04f) &&
            std::abs(x.relative) < 8 && std::abs(x.velocity) < 55 &&
            std::abs(x.gyro) < 55 && std::abs(x.torque) < 2.5f;
        const bool still = sane && x.wheel_peak < .025f && std::abs(x.relative) < 1 &&
            std::abs(x.velocity) < 4 && std::abs(x.gyro) < 4 &&
            std::abs(std::remainder(x.command - x.world, 360.f)) < .5f;
        ready = !local && phase != aborted && !active() && still && x.up;
        if (local && (phase == idle || active())) {
            if (!fine || !follow) return "ID7 invalid tuning configuration";
            if (!x.log_ok) return "ID7 log write failed";
            const Time frame{std::chrono::milliseconds(x.rc_rx_ms)};
            const bool gap = frame < last_rc || frame - last_rc >= std::chrono::milliseconds(100);
            last_rc = frame;
            if (phase == idle) {
                // The first S2 up -> middle is only for homing. Require B hold
                // in middle, then a new full second of stable S2 up frames.
                if (gap || !still || !supervised(now) || (!x.middle && !x.up)) {
                    saw_middle = false;
                    up_since = {};
                    return nullptr;
                }
                if (x.middle) {
                    saw_middle = true;
                    up_since = {};
                } else if (saw_middle) {
                    if (up_since == Time{}) up_since = frame;
                    if (frame - up_since >= std::chrono::seconds(1)) request(now);
                }
                return nullptr;
            }
            if (gap || !supervised(now)) return "ID7 RC timeout or invalid frame";
            if (phase == waiting) {
                if (now < last || now - last > std::chrono::milliseconds(30))
                    return "ID7 confirmation cycle exceeded 30 ms";
                last = now;
            }
        }
        if (!active()) return nullptr;
        if (cancel) return cancel;
        if (!local && now >= heartbeat) return "ID7 heartbeat timeout (250 ms)";
        if (!x.safe) return "ID7 safety interlock";
        if (!sane) {
            if (!(x.wheel_peak < (follow ? .25f : .04f))) return "ID7 wheel overspeed";
            if (!(std::abs(x.relative) < 8)) return "ID7 relative yaw reached 8 deg";
            if (!(std::abs(x.torque) < 2.5f)) return "ID7 torque reached 2.5 Nm";
            return "ID7 speed limit or invalid feedback";
        }
        if (phase == waiting) {
            if (now - requested >= std::chrono::seconds(10)) return "ID7 confirmation timeout";
            if (!x.up && !x.middle) return "ID7 invalid S2 position";
            if (!still) return "ID7 motion during confirmation";
            if (local) {
                if (x.up && confirm_since != Time{}) return "ID7 confirmation cancelled";
                if (x.middle && !x.up) {
                    if (confirm_since == Time{}) confirm_since = last_rc;
                    if (last_rc - confirm_since < std::chrono::milliseconds(300)) return nullptr;
                }
            }
            if (x.up) return nullptr;
            phase = running;
            start = last = now;
            origin = target = x.command;
        }
        const double dt = std::chrono::duration<double>(now - last).count();
        last = now;
        if (!x.middle) return "ID7 S2 not centered";
        if (dt < 0 || dt > .030) return "ID7 cycle exceeded 30 ms";
        if (now - requested > std::chrono::seconds(fine ? 165 : 70))
            return "ID7 tuning timeout";
        const float displacement = std::remainder(x.world - origin, 360.f);
        if (fine) {
            if (!follow || std::abs(displacement) >= (search.checked ? 48.f : 6.f))
                return "ID7 travel limit or follow disabled";
            bool advance = false;
            const char *reason = search.step(x, static_cast<float>(dt),
                std::chrono::duration<float>(now - start).count(), origin, target, rate,
                completed, last_score, best_score, advance);
            if (advance) {
                start = now;
                best_kp = search.winner.kp;
                best_damp = search.winner.damp;
                if (completed == Fine::count) phase = done;
            }
            return reason;
        }
        if (std::abs(displacement) >= 6 || std::abs(std::remainder(target - x.world, 360.f)) >= 4)
            return "ID7 tuning error limit";

        // Four 1.5 s legs: 0 -> +3 -> 0 -> -3 -> 0 degrees. Each begins with
        // a 0.4 s smoothstep, followed by a 1.1 s hold. Score on the NUC clock.
        double elapsed = std::chrono::duration<double>(now - start).count();
        if (elapsed >= 6) {
            if (follow && (!wheels_moved || follow_tail > 1.5f || x.wheel_peak > .04f))
                return "ID7 chassis failed to follow or settle";
            if (!positive || !negative || residual > .8f || std::abs(displacement) > .6f ||
                std::abs(x.velocity) > 5 || std::abs(x.gyro) > 5 || seconds < 5.9)
                return "ID7 insufficient response or settling";
            last_score = static_cast<float>(std::sqrt(loss / seconds)) + .6f * overshoot +
                         residual + .25f * follow_tail;
            if (best_score < 0 || last_score < best_score) {
                best_score = last_score;
                best_kp = kp();
                best_damp = damp();
            }
            target = origin;
            rate = 0;
            if (++completed == 9) {
                phase = done;
                return nullptr;
            }
            start = now;
            loss = seconds = overshoot = residual = 0;
            positive = negative = false;
            follow_tail = 0;
            wheels_moved = false;
            elapsed = 0;
        }
        constexpr float points[] = {0, 3, 0, -3, 0};
        const int leg = static_cast<int>(elapsed / 1.5);
        const float t = static_cast<float>(elapsed - 1.5 * leg);
        const float u = std::min(1.f, t / .4f);
        const float delta = points[leg + 1] - points[leg];
        const float offset = points[leg] + delta * u * u * (3 - 2 * u);
        target = std::remainder(origin + offset, 360.f);
        rate = delta * 15 * u * (1 - u);
        const float error = displacement - offset;
        loss += dt * (error * error + .0004f * x.gyro * x.gyro + .01f * x.torque * x.torque);
        seconds += dt;
        if (t >= .4f) {
            overshoot = std::max(overshoot, delta > 0 ? error : -error);
            if (leg == 0 && displacement > 1.5f) positive = true;
            if (leg == 2 && displacement < -1.5f) negative = true;
        }
        if (t >= 1.25f) residual = std::max(residual, std::abs(error));
        if (follow) {
            // Let the chassis catch up. Judge residual alignment only in the final
            // 250 ms, never treat nonzero motor speed at release as yaw overshoot.
            wheels_moved |= x.wheel_peak > .01f;
            if (t >= 1.25f) follow_tail = std::max(follow_tail, std::abs(x.relative));
        }
        return nullptr;
    }
};
}
