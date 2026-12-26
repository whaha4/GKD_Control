#include "gimbal/yaw_sweep.hpp"
#include <cassert>
#include <chrono>
#include <iostream>
using Gimbal::InfantryTunnelYaw::Sweep;
using Gimbal::InfantryTunnelYaw::Fine;
using namespace std::chrono_literals;

struct Tune {
    float yaw_pos_kp=20, yaw_damp_nm_s_per_rad=.7f, yaw_rate_ff=.6f, yaw_ki=0;
    float follow_kp=1.6f, follow_kd=10, follow_rate_ff=1.0f, yaw_accel_deg_s2=350;
    float yaw_max_torque_nm=5;
};

struct Rig {
    Sweep s;
    Sweep::Time now{};
    Sweep::Input x{true,true,false,179,0,0,0,0,179};
    Rig() {
        s.enabled=s.follow=s.fine=true;
        assert(!s.tick(now,x) && s.ready);
        assert(s.command("YFSTART 0",now,0).starts_with("ERR"));
        assert(s.command("YFINE 0",now,0).starts_with("OK"));
        x.up=false; x.middle=true;
        assert(!s.tick(now,x) && s.phase==Sweep::running);
    }
    const char *step(bool bad=false, bool flat=false, float wheel=NAN) {
        now+=5ms;
        if (now.time_since_epoch()%50ms==0ms) assert(s.command("YKEEP 0",now,0).starts_with("OK"));
        x.command=x.world=s.target;
        const float noise=(!flat && s.search.trial.kp<20 && (!bad || s.completed<18)) ? 0 : 2;
        x.gyro=s.rate + (s.rate==0 ? 0 : noise);
        x.wheel_mean=std::isnan(wheel) ? s.rate/270 : wheel;
        x.wheel_peak=std::abs(x.wheel_mean);
        return s.tick(now,x);
    }
};

int main() {
    for (int mode=0; mode<5; ++mode) {
        Rig r;
        const char *trip=nullptr;
        for (int i=1; i<=720 && !trip; ++i) {
            // Second leg only: the chassis starts moving after the yaw ramp ends.
            const float t=(i-360)*.005f;
            float wheel=0;
            if (mode==0 && t>.71f && t<.81f) wheel=-.03f;
            if (mode==1 && t>.71f && t<.81f) wheel=.03f;
            if (mode==2 && t>1.f && t<1.1f) wheel=-.03f;
            if (mode==3 && i==510) wheel=-.03f;
            trip=i<=360 ? r.step() : r.step(false,false,wheel);
        }
        assert((trip==nullptr)==(mode==0));
        assert(r.s.search.checked==(mode==0));
        if (mode==1) assert(std::string(trip).find("direction mismatch")!=std::string::npos);
        if (mode>=2) assert(std::string(trip).find("reverse follow time")!=std::string::npos);
    }
    for (auto cmd : {"YSTOP REPORT","YSTOP RX","YSTOP UI","YSTOP ESC","YSTOP OTHER","YKEEP 0"}) {
        Rig r;
        r.s.command(cmd,r.now,.2);
        const char *first=r.s.tick(r.now,r.x);
        assert(first && !r.s.allow_follow(r.now));
        r.s.stop("TCP closed");
        assert(first==r.s.tick(r.now,r.x));
        if (std::string(cmd)=="YSTOP REPORT") assert(std::string(first).find("ranking")!=std::string::npos);
        if (std::string(cmd)=="YSTOP OTHER") assert(std::string(first).find("OTHER")==std::string::npos);
        if (std::string(cmd)=="YKEEP 0") assert(std::string(first).find("timestamp")!=std::string::npos);
    }
    for (int run=0;run<3;run++) {
        Rig r;
        auto &s=r.s;
        int n=0;
        while(s.active()) {
            Tune t;
            s.override_gains(t);
            assert(t.yaw_max_torque_nm==1.5f);
            assert(t.follow_kp==s.search.trial.follow && t.follow_kd==s.search.trial.kd);
            assert(t.yaw_rate_ff==s.search.trial.ff && t.follow_rate_ff==s.search.trial.lead);
            assert(std::abs(s.rate)<=20 && std::abs(std::remainder(s.target-179,360.f))<=43.001f);
            assert(!r.step(run==1,run==2));
            ++n;
            assert(n<31000);
        }
        assert(s.phase==Sweep::done && s.completed==20 && s.search.checked);
        assert(!s.allow_follow(r.now) && s.rate==0 && s.target==179);
        assert(s.search.accepted==(run==0));
        assert(s.best_kp==(run==0 ? 18 : 20));
        Tune restored;
        s.override_gains(restored);
        assert(restored.yaw_pos_kp==20 && restored.yaw_max_torque_nm==5);
    }
    for (int fault=0;fault<10;fault++) {
        Rig r;
        for(int i=0;i<810;i++) assert(!r.step());
        assert(r.s.search.checked);
        switch(fault) {
            case 0:r.s.stop();break;
            case 1:r.x.middle=false;break;
            case 2:r.x.gyro=55;break;
            case 3:r.x.wheel_peak=.25f;break;
            case 4:r.x.safe=false;break;
            case 5:r.now+=250ms;break;
            case 6:r.x.current=NAN;break;
            case 7:r.x.world=179+48;break;
            case 8:r.x.relative=8;break;
            case 9:r.x.torque=2.5f;break;
        }
        assert(r.s.tick(r.now,r.x));
        r.s.locked();
        assert(!r.s.allow_follow(r.now) && !r.s.search.accepted);
        assert(r.s.command("YFINE 0",r.now,0).starts_with("ERR"));
    }
    Rig stuck;
    const char *why=nullptr;
    for(int i=0;i<400 && !why;i++) {
        stuck.now+=5ms;
        stuck.s.command("YKEEP 0",stuck.now,0);
        why=stuck.s.tick(stuck.now,stuck.x);
    }
    assert(why);
    std::cout<<"PASS: fine search, baseline replay, repeat rejection, envelope, rollback and trips\n";
}
