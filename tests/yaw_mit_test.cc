#include "gimbal/yaw_mit.hpp"
#include <cassert>

using namespace Gimbal::BubinYaw;
using namespace std::chrono_literals;
using M = MitTrial;

int main() {
    M m;
    M::Time now{1s};
    M::Input x{179, -93.16f * rad, 0, 0, 0, 0, 0, 0, .005f, 18.849f, true, false};
    auto step = [&] { now += 5ms; return m.tick(now, x); };
    assert(!m.request(M::Kind::relative, 1, now));
    m.enabled = true;
    auto prepare = [&] {
        m.reset();
        x = {179, -93.16f * rad, 0, 0, 0, 0, 0, 0, .005f, 18.849f, true, false};
        for (int j=0; j<65; ++j) assert(!step());
        assert(m.ready && m.phase == M::idle && m.out.position == x.encoder_rad);
    };
    auto middle = [&] { x.up = false; x.middle = true; };
    auto confirm = [&] {
        for (int i=0; i<21; ++i) assert(!step() && m.phase == M::waiting);
        middle();
    };
    prepare();
    for (auto bad : {"YPOS ABS 100 1", "YPOS REL 3.1 1", "YPOS REL nan 1",
                     "YPOS REL 1 0", "YPOS REL 1 1.01", "YPOS REL 1 1 junk", "YPOS X 2 1"})
        assert(m.command(bad, now, 1).starts_with("ERR"));
    assert(!m.request(M::Kind::relative, 1, now + 26ms));
    assert(m.command("YPOS ABS -179 1",now,1) == "OK YPOS\n");
    assert(!m.request(M::Kind::relative, 3, now));
    assert(!step() && m.phase == M::waiting && m.out.position == x.encoder_rad);
    confirm();
    assert(!step() && m.phase == M::moving && m.goal == -179 && m.out.error == 2);
    assert(m.out.limited && std::abs(m.out.position - x.encoder_rad - 1.5f * rad) < 1e-6);
    x.world = -179.5f;
    x.encoder_rad -= rad;
    assert(!step() && !m.out.limited && std::abs(m.out.position - x.encoder_rad - .5f * rad) < 1e-6);
    x.world = -179;
    x.wheel_peak = .04f;
    for(int j=0; j<60; ++j) assert(!step());
    assert(m.phase == M::moving && m.out.position == x.encoder_rad);
    x.wheel_peak = 0;
    for(int j=0; j<42; ++j) assert(!step());
    assert(m.phase == M::settled);
    x.world += .6f;
    assert(!step() && m.phase == M::idle);
    for (float dir : {-1.f, 1.f}) {
        prepare();
        assert(m.request(M::Kind::relative, dir, now));
        confirm();
        assert(!step() && std::abs(m.out.estimate - dir * M::kp * rad) < 1e-5);
        m.disconnect(); // native NUC request lives independently
        assert(!step() && m.phase == M::moving);
        x.stick = -dir;
        assert(!step() && m.phase == M::manual && m.out.rate == -dir * M::jog_speed);
        const auto angle = m.goal;
        x.stick = 0;
        assert(!step() && m.goal == angle && m.out.rate == 0);
        x.stick = dir;
        assert(!step());
        m.hold();
        assert(!step() && m.goal == x.world && m.out.rate == 0);
        assert(!step() && m.out.rate == 0);
    }
    prepare();
    assert(m.request(M::Kind::relative, 1, now, true));
    m.disconnect();
    middle();
    assert(!step() && m.phase == M::cancelled && m.goal == x.world);
    prepare();
    assert(m.request(M::Kind::relative, 1, now, true));
    middle();
    assert(!step() && m.phase == M::cancelled); // stale switch cannot authorize motion
    prepare();
    assert(m.request(M::Kind::relative, 1, now, true));
    confirm();
    assert(!step() && m.phase == M::moving);
    m.disconnect();
    assert(!step() && m.phase == M::cancelled && m.goal == x.world);
    prepare();
    assert(m.request(M::Kind::relative, -1, now));
    for (int i=0; i<2001; i++) assert(!step());
    middle();
    assert(!step() && m.goal == x.world);
    prepare();
    assert(m.request(M::Kind::relative, -2, now));
    confirm();
    assert(!step());
    for (int i=0; i<599; i++) assert(!step());
    assert(step());  // 3 seconds without settling
    prepare(); x.world = NAN; assert(step());
    prepare(); x.relative = -8; assert(step());
    prepare(); x.world_rate = 55; assert(step());
    prepare(); x.rotor_rad_s = 55 * rad; assert(step());
    prepare(); x.wheel_peak = NAN; assert(step());
    prepare(); x.up = false; assert(step());
    prepare(); x.torque = 2.6f; assert(step());
    prepare(); x.wheel_peak = .25f; assert(step());
    prepare(); x.world -= 4.f; assert(step());
    prepare(); x.encoder_rad = -19; assert(step());
    prepare(); x.rotor_rad_s = -.94f; x.world -= 2; assert(step());
    prepare(); now += 25ms; assert(step());
    prepare(); m.reset(); assert(m.enabled && !m.active && !m.ready && !m.out.position);
}
