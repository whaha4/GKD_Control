// Offline 5 ms pitch-controller exercise. No thread, CAN, serial or motor registration.
// Build and run with bash tests/run_bubin_pitch.sh dynamics [trace.csv].
//
// This is a sensitivity check, not a physical calibration. The load curves,
// actuator time constant and IMU delay are approximations. Nominal inertia and
// friction roughly match the 20261219_161332 moving portions with no top contact.
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdio>
#include <memory>
#include "gimbal/gimbal_temp.hpp"
#include "robot_type_config.hpp"

namespace {
using G = Gimbal::GimbalT;
using State = G::NeckState;
constexpr double rad = 0.017453292519943295;
constexpr double dt = .005;
constexpr double top = -67.3;
constexpr double head_at_top = 142.2;
constexpr double low = Config::Bubin::neck_min_deg;
constexpr double kd = 1.5;

struct Load {
    const char *name;
    double nJ, hJ, coupling, nF, hF, gravity, tau, raw_tau;
};
constexpr Load cases[] = {
    {"fit", .055, .007, -.005, .52, .10, 1., .020, .035},
    {"delay", .115, .015, -.009, .95, .16, 1., .022, .060},
    {"nominal", .110, .016, -.010, 1.00, .17, 1., .005, .040},
    {"light",   .075, .011, -.005,  .65, .10, .90, .003, .025},
    {"heavy",   .135, .021, -.013, 1.15, .20, 1.10, .009, .060},
};

void feedback(Hardware::DMMotor &m, double deg, double vel, double torque) {
    can_frame f{};
    f.can_id = m.can_info.master_id_;
    f.len = 8;
    f.data[0] = 0x10 | m.can_info.can_id_;
    m.unpack(f);
    m.data_ = {float(deg*rad),float(vel),float(torque)};
}

struct Rig {
    G g{Config::gimbal_config};
    Load L;
    double n=low, h=head_at_top+low-top;  // degrees
    double nv=0,hv=0,nt=0,ht=0,raw=0;     // rad/s, N m and degrees
    double impact_v=-1, drop=0;           // first upper-stop speed (deg/s), then largest retreat (deg)
    const char *phase="initial";
    std::FILE *trace;
    double pitch() const { return n-top-(h-head_at_top); }
    double nload() const {
        return L.gravity*(-.67-1.10*std::cos(n*rad)-2.25*std::sin(n*rad));
    }
    double hload() const {
        return L.gravity*(-1.05+.26*std::cos(n*rad)-.42*std::sin(n*rad));
    }
    explicit Rig(Load load, std::FILE *file) : L(load),trace(file) {
        g.robot_set = std::make_shared<Robot::Robot_set>();
        g.armed = true;
        g.sample.has_quat = g.sample.has_gyro = true;
        g.neck_cmd_deg = g.neck_target_deg = g.prev_neck_actual_deg = n;
        g.head_cmd_deg = g.head_target_deg = h;
        nt=nload();
        ht=hload();
    }

    void tick(int sw, float stick=0, float stuck_pitch_deg=0) {
        feedback(g.neck_motor,n,nv,nt);
        feedback(g.head_motor,h,hv,ht);
        feedback(g.yaw_motor,Config::Bubin::yaw_zero_deg,0,0);
        g.sample.pitch = (stuck_pitch_deg ? stuck_pitch_deg : raw)*rad;
        g.pitch_filt_valid = true;
        g.pitch_filt_rad = (stuck_pitch_deg ? stuck_pitch_deg : pitch())*rad;
        g.pitch_rate_deg_s = stuck_pitch_deg ? 0. : (nv-hv)/rad;
        g.now_s += dt;
        g.bubin_apply_controls(0,stick,0,0,S1_MIDDLE,sw,dt);
        g.bubin_demo_tick(dt);
        assert(!g.neck_motor.registered() && !g.head_motor.registered() && !g.yaw_motor.registered());
        if (!g.armed) return;
        const double nref=g.neck_mit_vel_rad_s, href=g.head_mit_vel_rad_s;
        if (trace) std::fprintf(trace,"%s,%s,%.3f,%d,%d,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f\n",
            L.name,phase,g.now_s,int(g.neck_state),int(g.level_paused),n,g.neck_cmd_deg,nv/rad,
            g.neck_plan_deg_s,nref/rad,nt,g.neck_tff_log,h,hv/rad,href/rad,ht,g.head_tff_log,
            pitch(),raw,g.pitch_target.deg,g.neck_integral);

        constexpr int sub=10;
        constexpr double ds=dt/sub;
        const double det=L.nJ*L.hJ-L.coupling*L.coupling;
        for(int k=0;k<sub;++k) {
            // Motor-local MIT damping and a first-order torque response.
            nt += (g.neck_tff_log + kd*(nref-nv) - nt)*(ds/(ds+L.tau));
            ht += (g.head_tff_log + kd*(href-hv) - ht)*(ds/(ds+std::min(.006, L.tau)));
            const double tn=nt-nload()-L.nF*std::tanh(nv/.028) - (L.nJ<.06 ? .44*nv : 0.);
            const double th=ht-hload()-L.hF*std::tanh(hv/.028);
            nv += ds*(L.hJ*tn-L.coupling*th)/det;
            hv += ds*(L.nJ*th-L.coupling*tn)/det;
            n+=nv*ds/rad;
            h+=hv*ds/rad;
            if(n>=top && nv>0) {
                // Inelastic upper stop. Do not clamp bottom: measure overshoot.
                if(impact_v<0) impact_v=nv/rad;
                n=top;
                hv += L.coupling*nv/L.hJ;
                nv=0;
            }
            if(impact_v>=0) drop=std::max(drop,top-n);
            raw += (pitch()-raw)*(ds/(ds+L.raw_tau));
        }
        assert(std::isfinite(n) && std::isfinite(h));
    }

    template<class Done>
    bool run(const char *name,int sw,double timeout,Done done) {
        phase=name;
        const double start=g.now_s, n0=n;
        impact_v=-1;
        drop=0;
        double approach_s=0,approach_sat_s=0,confirm_peak=-1;
        double min_n=n,max_v=0,min_v=0,max_p=0,max_gap=0,approach_v=-1,at_low=0,sat=0;
        int pauses=0;
        bool reached=false;
        for(int j=0;g.armed && j<int(timeout/dt); ++j) {
            const bool prev=g.level_paused;
            const auto state=g.neck_state;
            const double prev_n=n,prev_v=nv/rad;
            tick(sw);
            if(g.neck_state==State::Approach) {
                if(state!=State::Approach) approach_v=prev_v; // feedback used to enter this state
                approach_s+=dt;
                const double tff=std::abs(g.neck_tff_log);
                if(tff>=4.99) approach_sat_s+=dt;
                if(g.contact_since_s>=0) confirm_peak=std::max(confirm_peak,tff);
            }
            if(g.level_paused && !prev && g.neck_state!=State::Hold) ++pauses;
            if(n<=low && prev_n>low) at_low=std::max(at_low,-nv/rad);
            if(std::abs(g.neck_tff_log)>=4.99 && g.neck_state==State::Free) sat+=dt;
            min_n=std::min(n,min_n);
            min_v=std::min(nv/rad,min_v);
            max_v=std::max(nv/rad,max_v);
            max_p=std::max(std::abs(pitch()),max_p);
            max_gap=std::max(std::abs(pitch()-raw),max_gap);
            if(done()) { reached=true; break; }
        }
        std::printf("%s %-10s %-8s t=%.3f start=%.2f end=%.2f low=%.3f v=[%.1f,%.1f] approach=%.1f cross=%.1f pitch=%.2f gap=%.2f pauses=%d sat=%.3f",
            L.name,name,!g.armed?"LOCK":reached?"done":"TIMEOUT",g.now_s-start,n0,n,min_n,min_v,max_v,
            approach_v,at_low,max_p,max_gap,pauses,sat);
        if(sw==S2_MIDDLE)
            std::printf(" impact_deg_s=%.2f approach_s=%.3f approach_sat_s=%.3f confirm_peak_nm=%.3f drop_deg=%.4f",
                impact_v,approach_s,approach_sat_s,confirm_peak,drop);
        std::putchar('\n');
        // Regression bounds for these five models only. Hardware guards are independent.
        if (min_n < low - .001 || pauses != 0 || max_v > 100. || min_v < -100. ||
            max_p > 3. || approach_v > 18.) return false;
        if (sw==S2_MIDDLE && (impact_v<=0. || impact_v>13. || approach_s>.88 ||
            approach_sat_s>0. || confirm_peak<=0. || confirm_peak>3.5 || drop>.05)) return false;
        return reached && g.armed;
    }
    bool encoder_limit(float stuck_pitch_deg) {
        // At upper preload with a centered stick, both IMU angles report a fixed value.
        n=top;
        h=head_at_top;
        g.neck_cmd_deg=g.prev_neck_actual_deg=g.contact_angle_deg=n;
        g.head_cmd_deg=g.head_target_deg=h;
        g.gravity_hold_nm=nt=nload();
        ht=hload();
        g.preload_nm=Config::Bubin::preload_torque_nm;
        g.mode='B';
        g.neck_state=State::Hold;
        double peak=0;
        for (int j=0; j<1400 && g.armed; ++j) {
            tick(S2_MIDDLE,0,stuck_pitch_deg);
            const double relative=Config::Bubin::encoder_rel_zero_deg+n-h;
            peak=std::max(peak,std::abs(relative));
            if (g.pitch_target.deg!=0.f || !std::isfinite(relative)) return false;
        }
        std::printf("%s stuck=%+.1f encoder_peak=%.3f armed=%d\n", L.name,stuck_pitch_deg,peak,int(g.armed));
        return g.armed && peak > 18. && peak <= Config::Bubin::encoder_rel_limit_deg;
    }
    bool test() {
        auto hold=[&]{return g.neck_state==State::Hold && g.mode=='B';};
        if(!run("raise",S2_MIDDLE,6,hold))return false;
        double at_bottom=-1;
        if(!run("lower",S2_DOWN,6,[&]{
            if(n>low+1.0 || std::abs(nv/rad)>3.) at_bottom=-1;
            else if(at_bottom<0) at_bottom=g.now_s;
            return at_bottom>=0 && g.now_s-at_bottom>.50;
        }))return false;
        if(!run("return",S2_MIDDLE,6,hold))return false;
        if(!run("part_down",S2_DOWN,4,[&]{return n<-102.;}))return false;
        const double before=n;
        double min_after=before;
        if(!run("reverse",S2_MIDDLE,6,[&]{min_after=std::min(min_after,n);return hold();}))return false;
        std::printf("%s reversal travel %.2f deg\n",L.name,before-min_after);
        if(before - min_after > 5.)return false;
        // Under upper preload, check both signs of a manual pitch request.
        double peak=0;
        phase="jog";
        for(float input:{660.f,0.f,-660.f,0.f})
            for(int k=0; k<160 && g.armed; ++k) {
                tick(S2_MIDDLE,input);
                peak=std::max(peak,std::abs(pitch()));
            }
        std::printf("%s manual pitch max=%.2f deg armed=%d\n",L.name,peak,int(g.armed));
        return g.armed && peak > 13. && peak < 15.;
    }
};
}
int main(int argc,char **argv) {
    auto *file=argc>1 ? std::fopen(argv[1],"w") : nullptr;
    if(argc>1 && !file)return 2;
    if(file)std::fputs("case,phase,time,state,paused,neck,cmd,v,plan,mit_vel,tau,tff,head,head_v,head_mit_vel,head_tau,head_tff,pitch,raw,target,integral\n",file);
    bool ok=true;
    for(const auto &l:cases) {
        Rig r(l,file);
        if(!r.test())ok=false;
        for(float reading : {-2.f,2.f,-10.f,10.f}) {
            Rig fault(l,nullptr);
            if (!fault.encoder_limit(reading)) ok=false;
        }
    }
    if(file) std::fclose(file);
    return ok?0:1;
}
