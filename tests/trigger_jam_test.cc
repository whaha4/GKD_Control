#include <cassert>
#include <cmath>

#include "shoot/trigger_jam.hpp"

int main() {
    using Shoot::TriggerJam;
    using State = TriggerJam::State;
    const TriggerJam::Config cfg;
    const float dt = 0.005f;

    for (float forward : {-10.f, 10.f}) {
        // 正常转动：保持前进目标，不触发。
        {
            TriggerJam j;
            for (int i = 0; i < 200; ++i) {
                assert(j.step(cfg, forward, forward * 0.99f, 1.0f, dt) == forward);
                assert(j.state == State::Feed);
                assert(j.retries == 0 && !j.fault && !j.just_tripped);
            }
        }
        // 卡弹：力矩高，持续 detect_time 后判定并立即反转（不再要求低速）。
        {
            TriggerJam j;
            float cmd = forward;
            bool tripped = false;
            for (int i = 0; i < 200; ++i) {
                cmd = j.step(cfg, forward, 0.1f, 13.0f, dt);
                if (j.just_tripped) {
                    tripped = true;
                    break;
                }
                assert(cmd == forward && j.state == State::Feed);
            }
            assert(tripped && j.retries == 1);
            assert(j.state == State::Reverse);
            assert(cmd == -std::copysign(cfg.back_speed, forward));
            // 反转期间持续输出反向速度。
            for (int i = 0; i < 100 && j.state == State::Reverse; ++i) {
                cmd = j.step(cfg, forward, 0.1f, 13.0f, dt);
                assert(cmd == -std::copysign(cfg.back_speed, forward));
            }
            assert(j.state == State::Cooldown);
            // 反转结束后恢复前进，并有一段不判卡的恢复窗口。
            for (int i = 0; i < 100 && j.state == State::Cooldown; ++i) {
                cmd = j.step(cfg, forward, 0.1f, 13.0f, dt);
                assert(cmd == forward && !j.just_tripped);
            }
            assert(j.state == State::Feed);
            // 恢复正常转动足够久后清零重试计数。
            bool cleared = false;
            for (int i = 0; i < 200 && !cleared; ++i) {
                cmd = j.step(cfg, forward, forward * 0.99f, 1.0f, dt);
                assert(cmd == forward);
                cleared = j.just_cleared;
            }
            assert(cleared && j.retries == 0);
        }
        // 判卡只看力矩：即使速度正常，力矩持续高于阈值也判卡。
        {
            TriggerJam j;
            bool tripped = false;
            for (int i = 0; i < 200; ++i) {
                const float cmd = j.step(cfg, forward, forward * 0.99f, 13.0f, dt);
                if (j.just_tripped) {
                    tripped = true;
                    assert(j.state == State::Reverse);
                    assert(cmd == -std::copysign(cfg.back_speed, forward));
                    break;
                }
                assert(cmd == forward);
            }
            assert(tripped && j.retries == 1);
        }
        // 力矩低于阈值，或超过阈值但未持续 detect_time，不判卡。
        {
            TriggerJam j;
            for (int i = 0; i < 200; ++i) {
                assert(j.step(cfg, forward, 0.0f, 2.0f, dt) == forward);
                assert(j.state == State::Feed && !j.just_tripped);
            }
            for (int i = 0; i < 20; ++i) {  // 0.10 s < detect_time 0.15 s
                assert(j.step(cfg, forward, 0.0f, 13.0f, dt) == forward);
                assert(j.state == State::Feed && !j.just_tripped);
            }
            for (int i = 0; i < 200; ++i) {
                assert(j.step(cfg, forward, 0.0f, 5.0f, dt) == forward);
                assert(j.state == State::Feed && !j.just_tripped);
            }
        }
    }

    // 连续卡弹且一直没恢复正常转动：达到上限后报故障。
    {
        TriggerJam j;
        const float forward = -10.f;
        int trips = 0;
        bool faulted = false;
        for (int cycle = 0; cycle < 10 && !faulted; ++cycle) {
            for (int i = 0; i < 1000; ++i) {
                const float cmd = j.step(cfg, forward, 0.0f, 13.0f, dt);
                if (j.fault) {
                    faulted = true;
                    assert(cmd == 0.0f);
                    break;
                }
                if (j.just_tripped) {
                    ++trips;
                    break;
                }
            }
            if (faulted) break;
            for (int i = 0; i < 1000 && j.state != State::Feed; ++i)
                j.step(cfg, forward, 0.0f, 13.0f, dt);
            assert(j.state == State::Feed);
        }
        assert(faulted && trips == cfg.max_retries && j.retries == cfg.max_retries);
    }

    // 零目标/非法输入：复位且不反转。
    {
        TriggerJam j;
        for (int i = 0; i < 100 && !j.just_tripped; ++i) j.step(cfg, -10.f, 0.0f, 13.0f, dt);
        assert(j.state == State::Reverse);
        assert(j.step(cfg, 0.0f, 0.0f, 0.0f, dt) == 0.0f);
        assert(j.state == State::Feed && j.retries == 0 && j.timer == 0.0f);
        assert(j.step(cfg, NAN, 0.0f, 0.0f, dt) == 0.0f);
        assert(j.state == State::Feed && j.retries == 0);
        assert(j.step(cfg, -10.f, NAN, 0.0f, dt) == -10.f);
        assert(j.state == State::Feed);
        assert(j.step(cfg, -10.f, 0.0f, 5.0f, 0.0f) == -10.f);
        assert(j.state == State::Feed);
    }
    return 0;
}
