#include <cassert>
#include <iostream>
#include "gimbal/yaw_sweep.hpp"
#include "gimbal/infantry_tunnel_yaw.hpp"

using Gimbal::InfantryTunnelYaw::Sweep;
using namespace std::chrono_literals;
struct Tune {
    float follow_kp = 1.6f, follow_kd = 10, follow_rate_ff = 1.0f, yaw_accel_deg_s2 = 350;
    float yaw_rate_ff = 0.6f;
    float yaw_pos_kp = 20, yaw_ki = 0, yaw_damp_nm_s_per_rad = .5f;
    float yaw_max_torque_nm = 5, yaw_rel_limit_nm = 1.2f, yaw_rel_kp = 12, yaw_rel_damp = 0;
};

int main() {
    Sweep s;
    Sweep::Time now{};
    Sweep::Input input{true, true, false, 179, 0, 0, 0, 0, 179};
    assert(s.command("YSTART 0", now, 0).starts_with("ERR"));
    s.enabled = true;
    assert(!s.tick(now, input) && s.ready);
    auto coupled = s;
    coupled.follow = true;
    assert(coupled.command("YSTART 0", now, 0).starts_with("ERR"));
    assert(coupled.command("YFSTART 0", now, 0).starts_with("OK"));
    assert(!coupled.allow_follow(now));
    assert(s.command("YSTART 0", now, .3).starts_with("ERR"));
    assert(s.command("YSTART 0", now, 0).starts_with("OK"));
    assert(!s.tick(now, input) && s.phase == Sweep::waiting);
    auto cancelled = s;
    cancelled.command("YSTOP", now, 0);
    assert(cancelled.tick(now, input));
    assert(cancelled.command("YKEEP 0", now, 0).starts_with("ERR"));
    input.up = false;
    input.middle = true;
    assert(!s.tick(now, input) && s.phase == Sweep::running);
    assert(!coupled.tick(now, input) && coupled.allow_follow(now));
    assert(!s.allow_follow(now) && !coupled.allow_follow(now + 30ms));
    auto overspeed = coupled;
    auto bad = input;
    bad.wheel_peak = .25f;
    assert(overspeed.tick(now + 5ms, bad));
    overspeed.stop();
    assert(!overspeed.allow_follow(now));
    auto no_follow = coupled;
    for (int i = 1; i <= 10800; ++i) {
        const auto t = now + i * 5ms;
        auto x = input;
        x.world = coupled.target;
        // Synthetic catch-up motion after each leg. Late relative error settles.
        x.relative = i % 300 < 170 ? 1.8f : .15f;
        x.wheel_peak = i % 300 < 170 ? .06f : 0;
        if (i % 300 == 0) x.wheel_peak = 0;
        if (i % 10 == 0) coupled.command("YKEEP 0", t, 0);
        assert(!coupled.tick(t, x));
        if (i <= 1200) {
            if (i % 10 == 0) no_follow.command("YKEEP 0", t, 0);
            x.wheel_peak = 0;
            assert(bool(no_follow.tick(t, x)) == (i == 1200));
        }
    }
    assert(coupled.phase == Sweep::done && !coupled.allow_follow(now + 54s));
    assert(s.command("YSTART 0", now, 0).starts_with("ERR"));
    for (int fault = 0; fault < 12; ++fault) {
        auto copy = s;
        auto x = input;
        auto when = now + 5ms;
        switch (fault) {
            case 0: copy.stop(); break;
            case 1: x.safe = false; break;
            case 2: x.middle = false; break;
            case 3: x.velocity = -56; break;
            case 4: x.relative = 8; break;
            case 5: x.world = NAN; break;
            case 6: x.torque = -2.6f; break;
            case 7: x.gyro = NAN; break;
            case 8: when = now + 35ms; break;
            case 9: when = now + 250ms;
                assert(copy.command("YKEEP 0", when, 0).starts_with("ERR")); break;
            case 10: x.world -= 4.1f; break;
            case 11: copy.command("YSTOP", now, 0); break;
        }
        assert(copy.tick(when, x));
        copy.locked();
        assert(copy.phase == Sweep::aborted && !copy.active());
        assert(!copy.tick(when, {true, true, false, 0, 0, 0, 0, 0, 0}) && !copy.ready);
        assert(copy.command("YSTART 0", when, 0).starts_with("ERR"));
        Tune t;
        copy.override_gains(t);
        assert(t.yaw_pos_kp == 20 && t.yaw_max_torque_nm == 5);
    }
    auto stuck = s;
    for (int i = 1; i <= 1200; ++i) {
        auto t = now + i * 5ms;
        if (i % 10 == 0) stuck.command("YKEEP 0", t, 0);
        assert(bool(stuck.tick(t, input)) == (i == 1200));
    }
    // Deterministic toy plant with MIT velocity damping. Not a hardware estimate.
    Gimbal::InfantryTunnelYaw::Controller controller;
    controller.reset(true);
    float position = 0, velocity = 0, minimum = 1e6;
    int count = 0;
    for (int i = 1; i < 11000 && s.active(); ++i) {
        now += 5ms;
        if (i % 10 == 0) assert(s.command("YKEEP 0", now, 0).starts_with("OK"));
        input.world = std::remainder(179.f + position, 360.f);
        input.relative = position;
        input.velocity = input.gyro = velocity;
        assert(!s.tick(now, input));
        if (s.completed != count) {
            assert(s.completed == ++count);
            minimum = std::min(minimum, s.last_score);
        }
        Tune t;
        s.override_gains(t);
        if (!s.active()) break;
        assert(t.yaw_max_torque_nm == 1.5f && std::abs(s.rate) <= 11.26f);
        assert(std::abs(std::remainder(s.target - 179, 360.f)) <= 3.001f);
        const auto rad = Gimbal::InfantryTunnelYaw::rad;
        controller.rate = s.rate;
        float torque = controller.step(t, true, s.target, input.world, velocity * rad, .005f);
        input.torque = torque - 1.5f * velocity * rad;
        velocity += .005f * input.torque / (.08f * rad);
        position += .005f * velocity;
    }
    assert(s.phase == Sweep::done && count == 9 && minimum == s.best_score);
    Tune restored;
    s.override_gains(restored);
    assert(restored.yaw_max_torque_nm == 5 && restored.yaw_pos_kp == 20);
    std::cout << "PASS: nine trials, wrap, score, rollback, stuck sensor, cancellation and interlocks\n";
}
