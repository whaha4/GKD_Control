// No CAN, serial, motor or robot threads. Run with assertions enabled.
#include "infantry_tunnel_safety.hpp"
#include <cassert>
#include <cstdio>
#include <string>

using namespace InfantryTunnelSafety;
namespace {
constexpr uint64_t timeout_ms = 100, hold_ms = 400;
constexpr int deadband = 35;

struct Radio {
    RcSnapshot rc{};
    NeutralHold hold{};
    bool drive_switch = true;

    void frame(uint64_t t, bool valid = true, bool drive = true, int stick = 0) {
        drive_switch = drive;
        rc.ch3 = stick;
        rc.stamp(t, valid, drive, deadband, timeout_ms);
    }
    NeutralHold::State poll(uint64_t t) {
        return hold.update(rc, rc.fresh(t, timeout_ms) && drive_switch &&
                           rc.centered(deadband), hold_ms);
    }
};

struct Robot {
    bool infantry_tunnel_drive = false, infantry_tunnel_fault = false;
    std::string infantry_tunnel_fault_reason;
};

void check_neutral() {
    Radio r;
    assert(r.poll(1) == NeutralHold::idle);
    for (uint64_t t = 100; t <= 450; t += 50) {
        r.frame(t, true, true, -35);
        assert(r.poll(t) == (t == 100 ? NeutralHold::started : NeutralHold::waiting));
    }
    r.frame(499);
    assert(r.poll(499) == NeutralHold::waiting);
    assert(r.poll(500) == NeutralHold::waiting); // no new frame
    r.frame(500);
    assert(r.poll(500) == NeutralHold::ready);
    assert(r.poll(600) == NeutralHold::idle);

    for (int fault = 0; fault < 4; ++fault) {
        Radio s;
        for (uint64_t t = 100; t <= 450; t += 50) {
            s.frame(t);
            assert(s.poll(t) != NeutralHold::ready);
        }
        // No poll at the interruption. Only the first recovered frame is seen.
        if (fault == 0) s.frame(480, false);
        if (fault == 1) s.frame(480, true, false);
        if (fault == 2) s.frame(480, true, true, 36);
        const uint64_t restart = fault == 3 ? 550 : 500;
        s.frame(restart);
        assert(s.poll(restart) == NeutralHold::started);
        for (uint64_t t = restart + 50; t < restart + hold_ms; t += 50) {
            s.frame(t);
            assert(s.poll(t) == NeutralHold::waiting);
        }
        s.frame(restart + hold_ms);
        assert(s.poll(restart + hold_ms) == NeutralHold::ready);
    }
}

void check_drive() {
    Radio r;
    Robot rs;
    assert(!drive_allowed(rs, false, true) && !rs.infantry_tunnel_fault);
    r.frame(100);
    assert(!r.rc.fresh(99, timeout_ms));
    rs.infantry_tunnel_drive = true;
    assert(drive_allowed(rs, r.rc.fresh(199, timeout_ms), true));
    assert(!drive_allowed(rs, true, false) && !rs.infantry_tunnel_fault);
    assert(!drive_allowed(rs, r.rc.fresh(200, timeout_ms), true));
    assert(rs.infantry_tunnel_fault && !rs.infantry_tunnel_fault_reason.empty());
    r.frame(201);
    assert(!drive_allowed(rs, r.rc.fresh(201, timeout_ms), true));
    rs.infantry_tunnel_fault_reason = "other fault";
    assert(!drive_allowed(rs, false, true) && rs.infantry_tunnel_fault_reason == "other fault");
    rs.infantry_tunnel_fault = false;
    r.frame(202, false);
    assert(!drive_allowed(rs, r.rc.fresh(202, timeout_ms), true) && rs.infantry_tunnel_fault);
}

void check_torque(float limit, float tmax) {
    for (float sign : {-1.f, 1.f}) {
        assert(!torque_trip(sign * 5.f, limit, tmax));
        assert(!torque_trip(sign * (limit - .01f), limit, tmax));
        assert(torque_trip(sign * limit, limit, tmax));
        assert(torque_trip(sign * tmax, limit, tmax));
    }
    assert(torque_trip(NAN, limit, tmax) && torque_trip(INFINITY, limit, tmax));
    assert(torque_trip(0, 30, tmax) && torque_trip(0, tmax, tmax));
    assert(torque_trip(0, 0, tmax));
}
}  // namespace

int main() {
    check_neutral();
    check_drive();
    check_torque(10.f, 28.f);
    check_torque(9.5f, 10.f);
    std::puts("PASS: continuous neutral, RC timeout and latch, feedback torque");
}
