#include "gimbal/yaw_sweep.hpp"
#include <cassert>
#include <iostream>
using namespace std::chrono_literals;
using Gimbal::InfantryTunnelYaw::Sweep;

struct Local {
    Sweep s;
    Sweep::Time now{5s};
    Sweep::Input x{true, true, false, 179, 0, 0, 0, 0, 179};
    Local() {
        s.enabled=s.local=s.fine=s.follow=true;
        x.log_ok=true;
    }
    const char *step(bool up, bool fresh=true) {
        now+=5ms;
        x.up=up;
        x.middle=!up;
        if (fresh) x.rc_rx_ms=std::chrono::duration_cast<std::chrono::milliseconds>(now.time_since_epoch()).count();
        if (s.phase==Sweep::running) {
            x.command=x.world=s.target;
            x.gyro=s.rate;
            x.wheel_mean=s.rate/270;
            x.wheel_peak=std::abs(x.wheel_mean);
        }
        return s.tick(now,x);
    }
    void wait() {
        for(int i=0;i<300;++i) assert(!step(true) && s.phase==Sweep::idle);
        for(int i=0;i<300;++i) assert(!step(false) && s.phase==Sweep::idle);
        for(int i=0;i<200;++i) assert(!step(true) && s.phase==Sweep::idle);
        assert(!step(true) && s.phase==Sweep::waiting && !s.allow_follow(now));
    }
    void run() {
        wait();
        for(int i=0;i<60;++i) assert(!step(false) && s.phase==Sweep::waiting);
        assert(!step(false) && s.phase==Sweep::running && s.allow_follow(now));
    }
};

int main() {
    Local a;
    a.run();
    assert(a.s.command("YFINE 0",a.now,0).starts_with("ERR"));
    assert(a.s.command("YKEEP 0",a.now,0).starts_with("ERR"));
    for (int i=0; i<31000 && a.s.active(); ++i) assert(!a.step(false));
    assert(a.s.phase==Sweep::done && a.s.completed==20 && !a.s.allow_follow(a.now));
    for(int i=0;i<350;++i) assert(!a.step(i<250) && a.s.phase==Sweep::done);
    Local b;
    b.wait();
    assert(!b.step(false) && b.step(true));
    Local c;
    c.wait();
    for (int i=0;i<1999;++i) assert(!c.step(true));
    assert(c.step(true));
    for (int failure=0; failure<7; ++failure) {
        Local r;
        r.run();
        const char *why=nullptr;
        switch(failure) {
        case 0: why=r.step(true); break;
        case 1:
            for(int i=0;i<19;++i) assert(!r.step(false,false));
            assert(!r.s.allow_follow(r.now+5ms));
            why=r.step(false,false); break;
        case 2: r.x.log_ok=false; why=r.step(false); break;
        case 3: r.x.safe=false; why=r.step(false); break;
        case 4: r.now+=30ms; why=r.step(false); break;
        case 5: r.x.torque=2.5f; why=r.step(false); break;
        case 6: r.s.stop(); why=r.step(false); break;
        }
        assert(why);
        r.s.locked();
        for(int i=0;i<350;++i) {
            r.step(i<250);
            assert(!r.s.allow_follow(r.now) && r.s.phase==Sweep::aborted);
        }
    }
    Local no_log;
    no_log.x.log_ok=false;
    assert(no_log.step(true));
    std::cout << "PASS: offline 20 groups, S2 confirmation, RC expiry, log failure and one-shot lock\n";
}
