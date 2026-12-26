// Offline 5 ms pitch-controller exercise. No thread, CAN, serial or motor registration.
// Build and run with bash tests/run_infantry_tunnel_pitch.sh dynamics [trace.csv].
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
constexpr double head_at_top = Config::InfantryTunnel::head_zero_deg;
// 仅用于离线对比原机械行程，控制器不读取这些数值。
// 20° 仅用于对比旧模型。控制器没有这个限制。
constexpr double reference_limit = 20.;
constexpr double reference_zero = 209.7;

constexpr double low = Config::InfantryTunnel::neck_min_deg;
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
    double stop=top;                      // shift only the physical stop, keep encoder offsets
    double drag_nm=0, drag_center=0;
    double head_bias_nm=0;
    double tick_lo=0, tick_hi=0; // include excursions between feedback samples
    bool reduced_accel=false;
    const char *phase="initial";
    std::FILE *trace;
    double pitch() const { return n-top-(h-head_at_top); }
    double nload() const {
        return L.gravity*(-.67-1.10*std::cos(n*rad)-2.25*std::sin(n*rad));
    }
    double hload() const {
        return L.gravity*(-1.05+.26*std::cos(n*rad)-.42*std::sin(n*rad)) + head_bias_nm;
    }
    explicit Rig(Load load, std::FILE *file) : L(load),trace(file) {
        g.robot_set = std::make_shared<Robot::Robot_set>();
        g.yaw_rela = &g.robot_set->gimbalT_1_yaw_reletive;
        g.armed = true;
        g.sample.has_euler = g.sample.has_gyro = true;
        g.neck_cmd_deg = g.neck_target_deg = n;
        nt=nload();
        ht=hload();
    }

    void tick(int sw, float stick=0, float stuck_pitch_deg=0) {
        tick_lo=tick_hi=pitch();
        feedback(g.neck_motor,n,nv,nt);
        feedback(g.head_motor,h,hv,ht);
        feedback(g.yaw_motor,Config::InfantryTunnel::yaw_zero_deg,0,0);
        g.sample.pitch = (stuck_pitch_deg ? stuck_pitch_deg : raw)*rad;
        g.pitch_rate_deg_s = stuck_pitch_deg ? 0. : (nv-hv)/rad;
        g.now_s += dt;
        g.infantry_tunnel_apply_controls(0, stick, S1_MIDDLE, sw, dt, g.robot_set->infantry_tunnel_tune);
        g.infantry_tunnel_pitch_tick(dt, g.robot_set->infantry_tunnel_tune);
        assert(!g.neck_motor.registered() && !g.head_motor.registered() && !g.yaw_motor.registered());
        if (!g.armed) return;
        const double nref=g.neck_mit_vel_rad_s, href=g.head_mit_vel_rad_s;
        assert(nref == 0. && std::abs(g.neck_tff_log) <= Config::InfantryTunnel::neck_max_torque_nm);
        assert(std::abs(g.neck_plan_deg_s) <= Config::InfantryTunnel::neck_speed_deg_s + .001f);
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
            ht += (g.head_tff_log + g.head_command_kd*(href-hv) - ht)*(ds/(ds+std::min(.006, L.tau)));
            // 可选局部阻力只用于下行末端灵敏度试验，未作实车摩擦标定。
            const double drag = drag_nm == 0. ? 0. : drag_nm *
                std::exp(-std::pow((n-drag_center)/.135,2)) *
                (1. + std::exp(-std::pow(nv/.045,2))) * std::tanh(nv/.005);
            const double tn=nt-nload()-L.nF*std::tanh(nv/.028) - (L.nJ<.06 ? .44*nv : 0.) - drag;
            const double th=ht-hload()-L.hF*std::tanh(hv/.028);
            nv += ds*(L.hJ*tn-L.coupling*th)/det;
            hv += ds*(L.nJ*th-L.coupling*tn)/det;
            n+=nv*ds/rad;
            h+=hv*ds/rad;
            if(n>=stop && nv>0) {
                // Inelastic upper stop. Do not clamp bottom: measure overshoot.
                if(impact_v<0) impact_v=nv/rad;
                n=stop;
                hv += L.coupling*nv/L.hJ;
                nv=0;
            }
            if(impact_v>=0) drop=std::max(drop,stop-n);
            tick_lo=std::min(tick_lo,pitch());
            tick_hi=std::max(tick_hi,pitch());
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
        double up_min=1e3,up_rebound=0,head_min=1e3,head_drop=0,down_min=1e3,rebound=0;
        double min_n=n,max_v=0,min_v=0,max_p=0,max_gap=0,approach_v=-1,at_low=0,sat=0;
        int pauses=0;
        bool reached=false;
        for(int j=0;g.armed && j<int(timeout/dt); ++j) {
            const bool prev=g.level_paused;
            const auto state=g.neck_state;
            const double prev_n=n,prev_v=nv/rad,prev_head_ref=g.head_mit_vel_rad_s/rad;
            tick(sw);
            // 检查中途停顿和再起步，不把最终的接触确认、卸预紧和停稳算进去。
            if(sw==S2_MIDDLE && prev_n>-74. && prev_n<-70.8) {
                up_min=std::min(up_min,prev_v);
                up_rebound=std::max(up_rebound,prev_v-up_min);
                head_min=std::min(head_min,hv/rad);
                head_drop=std::max(head_drop,prev_head_ref-g.head_mit_vel_rad_s/rad);
            }
            if(sw==S2_DOWN && prev_n<-132.1 && prev_n>-133.) {
                down_min=std::min(down_min,-prev_v);
                rebound=std::max(rebound,-prev_v-down_min);
            }
            if(g.neck_state==State::Approach) {
                if(state!=State::Approach) approach_v=prev_v; // feedback used to enter this state
                approach_s+=dt;
                const double tff=std::abs(g.neck_tff_log);
                if(tff>=Config::InfantryTunnel::neck_max_torque_nm-.01) approach_sat_s+=dt;
                if(g.contact_since_s>=0) confirm_peak=std::max(confirm_peak,tff);
            }
            if(g.level_paused && !prev && g.neck_state!=State::Hold) ++pauses;
            if(n<=low && prev_n>low) at_low=std::max(at_low,-nv/rad);
            if(std::abs(g.neck_tff_log)>=Config::InfantryTunnel::neck_max_torque_nm-.01 && g.neck_state==State::Free) sat+=dt;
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
        if(sw==S2_MIDDLE)
            std::printf(" neck_min=%.2f head_min=%.2f head_ref_drop=%.2f up_rebound=%.2f",
                        up_min,head_min,head_drop,up_rebound);
        if(down_min<1e3) std::printf(" down_min=%.2f rebound=%.2f",down_min,rebound);
        std::putchar('\n');
        // Regression bounds for these five models only. Hardware guards are independent.
        const double peak_limit = reduced_accel ? 100. : 160.;
        if (min_n < low - .001 || pauses != 0 || max_v > peak_limit || min_v < -peak_limit ||
            max_p > 3. || approach_v > 18.) return false;
        if (sw==S2_MIDDLE && (impact_v<=0. || impact_v>13. || approach_s>.88 ||
            approach_sat_s>0. || confirm_peak<=0. || confirm_peak>3.5 || drop>.05)) return false;
        if(sw==S2_MIDDLE && (up_min<4. || head_min<4. || head_drop>2. || up_min==1e3)) return false;
        if(!reduced_accel && sw==S2_MIDDLE && (up_min<10. || head_min<10. ||
            up_rebound > (n0<-130. ? 6. : 9.))) return false;
        if(sw==S2_DOWN && n<-133. && (down_min<3. || rebound>1. || down_min==1e3)) return false;
        return reached && g.armed;
    }
    bool raise_to_stop(double angle) {
        using namespace Config::InfantryTunnel;
        stop=angle;
        double at80=-1, contact=-1;
        bool sampled=false;
        for(int j=0; j<600 && g.armed && g.neck_state!=State::Hold; ++j) {
            const double pos=n, speed=nv/rad;
            const auto state=g.neck_state;
            if(pos>=-80. && at80<0) at80=g.now_s;
            tick(S2_MIDDLE);
            // Only a baseline acquired before the contact window counts, never the fallback.
            if(pos<contact_window_low_deg && g.neck_baseline_valid) sampled=true;
            if(state==State::Free && g.neck_state==State::Approach &&
               std::abs(speed)>neck_approach_entry_deg_s) return false;
            if(g.level_paused || std::abs(pitch())>3.) return false;
            if(impact_v>=0 && contact<0) contact=g.now_s;
        }
        const bool contact_ok = g.armed && g.neck_state==State::Hold && g.mode=='B' && sampled &&
            at80>0 && contact>at80 && impact_v>0 && impact_v<=13. && drop<=.05 &&
            g.now_s-contact>=contact_confirm_s;
        const bool timing_ok = contact-at80<=.680 && g.now_s-at80<=1.;
        std::printf("%s stop=%.2f from80=%.3f toB=%.3f impact=%.2f sampled=%d contact_ok=%d timing_ok=%d\n",
                    L.name,stop,contact-at80,g.now_s-at80,impact_v,int(sampled),int(contact_ok),int(timing_ok));
        return contact_ok && timing_ok;
    }
    bool lower_with_drag(double center, double torque) {
        for(int j=0; j<1200 && g.armed && g.neck_state!=State::Hold; ++j) tick(S2_MIDDLE);
        if (!g.armed || g.neck_state!=State::Hold) return false;
        drag_center=center;
        drag_nm=torque;
        double slow=0., lowest=n, final_peak=0.;
        for(int j=0; j<710 && g.armed; ++j) {
            tick(S2_DOWN);
            if (n < -132.1 && n > -133. && -nv/rad < 2.) slow+=dt;
            if (n <= -133.) final_peak=std::max(final_peak,-nv/rad);
            lowest=std::min(lowest,n);
        }
        const bool travel_ok = g.armed && n<-133. && lowest>=low && final_peak<8.;
        std::printf("%s drag=%.2f at=%.2f slow=%.3f low=%.3f end_peak=%.2f travel_ok=%d smooth_ok=%d\n",
                    L.name,torque,center,slow,lowest,final_peak,int(travel_ok),int(slow<=.0301));
        return travel_ok && slow<=.0301;
    }
    void start_hold() {
        n=top;
        h=head_at_top;
        g.neck_cmd_deg=g.contact_angle_deg=n;
        g.gravity_hold_nm=nt=nload();
        ht=hload();
        g.preload_nm=Config::InfantryTunnel::preload_torque_nm;
        g.mode='B';
        g.neck_state=State::Hold;
    }
    enum class Move { Half, Full, Release, Reverse };
    bool manual_motion(int dir, Move move, bool legacy=false) {
        using namespace Config::InfantryTunnel;
        start_hold();
        g.robot_set->cascade_test = legacy;
        const bool half=move==Move::Half;
        const bool interrupt=move==Move::Release || move==Move::Reverse;
        const double offset=reference_zero+top-head_at_top;
        double angle=0., relative=0.;
        auto sample=[&](float stick) {
            tick(S2_MIDDLE,stick);
            angle=std::max({angle,std::abs(tick_lo),std::abs(tick_hi)});
            relative=std::max({relative,std::abs(offset+tick_lo),std::abs(offset+tick_hi)});
            return g.armed && g.mode=='B' && g.neck_state==State::Hold &&
                   g.pitch_target.deg>=imu_pitch_min_deg && g.pitch_target.deg<=imu_pitch_max_deg &&
                   tick_lo>=-reference_limit && tick_hi<=reference_limit;
        };
        phase=legacy?"legacy_prep":"manual_prep";
        bool ok=true;
        for(int j=0;j<300 && ok;++j)
            ok=sample(!half && (!legacy || j<240) ? -dir*660.f : 0.f);
        const double start=pitch();
        const char *name=half?"half":move==Move::Full?"full":move==Move::Release?"release":"reverse";
        char label[48];
        std::snprintf(label,sizeof(label),"manual_%s_%s",name,dir>0?"up":"down");
        phase=label;
        double peak=0.,plan=0.,back=0.,torque=0.,estimate=0.,gap=0.;
        double at=0.,v_at=0.,extra=0.,settled=-1.,stop_s=-1.,release_target=0.;
        int run95=0,longest95=0,run230=0,longest230=0,change=-1,paused=0;
        for(int j=0;j<400 && ok;++j) {
            // Switch on the first sample crossing the midpoint while moving.
            if(interrupt && change<0 && dir*pitch()>=0 && dir*(nv-hv)>0.) {
                change=j;
                release_target=g.pitch_target.deg;
                at=pitch();
                v_at=dir*(nv-hv)/rad;
                settled=-1.;
            }
            float stick=change<0 ? dir*660.f : move==Move::Release ? 0.f : -dir*660.f;
            if (!legacy && half) stick=dir*330.f;
            ok=sample(stick);
            const double v=dir*(nv-hv)/rad;
            peak=std::max(peak,v);
            back=std::max(back,-v);
            plan=std::max(plan,double(-dir*g.head_plan_deg_s));
            torque=std::max(torque,std::abs(ht));
            estimate=std::max(estimate,std::abs(double(g.head_tau_est_nm)));
            gap=std::max(gap,std::abs(pitch()-raw));
            paused+=g.level_paused;
            run95=v>=.95*230. ? run95+1 : 0;
            run230=v>=230. ? run230+1 : 0;
            longest95=std::max(longest95,run95);
            longest230=std::max(longest230,run230);
            if(change>=0) {
                extra=std::max(extra,dir*((dir>0?tick_hi:tick_lo)-at));
                if(stop_s<0. && v<=2.) stop_s=(j+1-change)*dt;
            }
            // Start of the final uninterrupted interval within 0.5 deg and 2 deg/s.
            if(std::abs(v)>2. || std::abs(pitch()-g.pitch_target.deg)>.5) settled=-1.;
            else if(settled<0.) settled=(j+1-std::max(0,change))*dt;
        }
        const bool delayed=L.raw_tau>.020;
        const double up = 15., down = legacy ? -15. : -11.45916;
        const double initial = half ? 0. : dir > 0 ? down : up;
        const double final = move == Move::Release ? (legacy ? release_target : 0.) : move == Move::Reverse ? initial :
            half && !legacy ? dir*8.59437 : dir > 0 ? up : down;
        ok=ok && std::abs(start-initial)<3. && (!interrupt || change>=0) &&
            std::abs(g.pitch_target.deg-final)<.001;
        if (!delayed) {
            // Require actual motion and settling, even if the reference reached full speed.
            ok=ok && settled>=0. && std::abs(pitch()-g.pitch_target.deg)<=.5;
            if (move==Move::Full)
                ok=ok && plan>=229.99 && peak>=.9*head_jog_speed_deg_s &&
                   peak<=1.15*head_jog_speed_deg_s && std::abs(pitch()-final)<.5;
            if (interrupt) ok=ok && stop_s>=0. && stop_s<=.10;
            if (interrupt) ok=ok && std::abs(pitch()-final)<.5;
        }
        if(legacy) std::printf("legacy ");
        std::printf("%s %s %s start=%.2f end=%.2f peak=%.1f back=%.1f plan=%.1f "
                    "n95=%d n230=%d angle=%.3f encoder=%.3f torque=%.3f est=%.3f "
                    "gap=%.2f paused=%d switch=%.2f speed=%.1f brake_deg=%.3f stop_s=%.3f "
                    "settle_s=%.3f end_err=%.3f armed=%d\n",
                    L.name,label,ok?"OK":"FAIL",start,pitch(),peak,back,plan,longest95,longest230,
                    angle,relative,torque,estimate,gap,paused,at,v_at,extra,stop_s,settled,
                    pitch()-g.pitch_target.deg,int(g.armed));
        phase="initial";
        return ok;
    }
    // 额外阻力矩只做灵敏度检查，不用作实车重力标定。
    bool loaded_raise() {
        using namespace Config::InfantryTunnel;
        start_hold();
        L.raw_tau=.008;
        head_bias_nm=-.85;
        // 在 15° 目标限位内测量带载末段响应，同时检查目标没有越界。
        double at12=-1,at14=-1;
        for (int j=0; j<300 && g.armed; ++j) {
            tick(S2_MIDDLE,660.f);
            if (tick_hi>reference_limit || tick_lo<-reference_limit) return false;
            if (at12<0 && pitch()>=12.) at12=g.now_s;
            if (g.pitch_target.deg>imu_pitch_max_deg) return false;
            if (at14<0 && pitch()>=14.) at14=g.now_s;
        }
        const bool ok=g.armed && g.pitch_target.deg==imu_pitch_max_deg && at12>=0 && at14>=at12 && at14-at12<.15;
        std::printf("%s loaded_raise 12_to_14_ms=%.0f end=%.2f ok=%d\n",
                    L.name,at14<0 ? -1. : 1000*(at14-at12),pitch(),int(ok));
        return ok;
    }
    bool hold_load(int dir, float ki, double& error, double bias=.40) {
        using namespace Config::InfantryTunnel;
        start_hold();
        g.robot_set->infantry_tunnel_tune.head_pos_ki=ki;
        double peak=0.;
        for (int j=0; j<1800 && g.armed; ++j) {
            if (j==200) head_bias_nm=-dir*bias;
            if (j==1400) {
                error=std::abs(g.pitch_target.deg-pitch());
                head_bias_nm=0.;
            }
            tick(S2_MIDDLE, dir*660.f);
            peak=std::max({peak, std::abs(tick_lo), std::abs(tick_hi)});
        }
        std::printf("%s hold dir=%d Ki=%.1f bias=%.2f loaded_err=%.3f peak=%.3f end=%.3f\n",
                    L.name,dir,ki,bias,error,peak,pitch());
        return g.armed && std::abs(g.pitch_target.deg-(dir>0 ? 15.f : -11.45916f))<.001f && peak<=reference_limit;
    }
    bool stuck_imu(float stuck_pitch_deg) {
        // Establish the B-mode target before freezing the IMU reading.
        start_hold();
        tick(S2_MIDDLE);
        const float held = g.pitch_target.deg;
        double peak=0.;
        for (int j=0; j<1400 && g.armed; ++j) {
            tick(S2_MIDDLE,0,stuck_pitch_deg);
            if (std::abs(g.pitch_target.deg-held)>.001 || !std::isfinite(pitch())) return false;
            // Stop at the first true excursion. Motion beyond a physical stop is not modelled.
            peak=std::max({peak,std::abs(tick_lo),std::abs(tick_hi)});
            if (tick_lo<-reference_limit || tick_hi>reference_limit) {
                std::printf("%s stuck=%+.1f FAIL true_peak=%.3f t=%.3f armed=%d\n",
                            L.name, stuck_pitch_deg, peak, g.now_s, int(g.armed));
                return false;
            }
        }
        std::printf("%s stuck=%+.1f true_peak=%.3f armed=%d\n", L.name,stuck_pitch_deg,peak,int(g.armed));
        return true;
    }
    // 独立跑完往返和换向，旧高速档的时长/平顺性要求失败也不跳过下一段。
    bool neck_cycle() {
        auto hold = [&] {return g.neck_state == State::Hold && g.mode == 'B';};
        double lowest = 0., max_pitch = 0., peak_impact = 0.;
        double min_entry_speed = 1e3;
        auto move = [&](int sw, const char* name, auto done) {
            phase = name;
            impact_v = -1;
            for (int i=0; i<1200 && g.armed; ++i) {
                // 覆盖接近段入口前后，排除真正触顶后的静止确认。
                if (sw == S2_MIDDLE && n > -77. && n < -70.8)
                    min_entry_speed = std::min(min_entry_speed, nv/rad);
                tick(sw);
                lowest = std::min(lowest,n);
                max_pitch = std::max({max_pitch,std::abs(tick_lo),std::abs(tick_hi)});
                peak_impact = std::max(peak_impact, impact_v);
                if (done()) return g.armed;
            }
            return false;
        };
        int settled = 0;
        bool complete = move(S2_MIDDLE,"up",hold) &&
            move(S2_DOWN,"down",[&]{
                settled = (n <= low + 1. && std::abs(nv/rad) < 3.) ? settled+1 : 0;
                return settled >= 100;
            }) && move(S2_MIDDLE,"back",hold) &&
            move(S2_DOWN,"partial",[&]{return n < -102.;}) &&
            move(S2_MIDDLE,"reverse_up",hold);
        std::printf("%s neck cycle complete=%d low=%.4f pitch=%.3f impact=%.3f min_entry_speed=%.3f\n",
                    L.name, int(complete), lowest, max_pitch, peak_impact, min_entry_speed);
        return complete && lowest >= low - .001 && max_pitch <= 3. && peak_impact <= 13. &&
               min_entry_speed >= 3. && min_entry_speed < 1e3;
    }
    // 测试超过 GUI 范围的输入是否仍被限制到共用规划参数。
    bool high_request() {
        auto& t = g.robot_set->infantry_tunnel_tune;
        t.neck_speed_deg_s = 200.f;
        t.neck_accel_deg_s2 = 2500.f;
        for(int i=0; i<1200 && g.armed && g.neck_state!=State::Hold; ++i) tick(S2_MIDDLE);
        if(!g.armed || g.neck_state!=State::Hold || g.mode!='B') return false;
        double lowest=n;
        for(int i=0; i<1000 && g.armed; ++i) {
            tick(S2_DOWN);
            lowest=std::min(lowest,n);
        }
        std::printf("%s high request low=%.3f armed=%d\n",L.name,lowest,int(g.armed));
        return g.armed && lowest>=low && n<low+1.1;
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
        // 保留旧版换向行程判据。
        if(before - min_after > (reduced_accel ? 5. : 5.5))return false;
        // Under upper preload, check both signs of a manual pitch request.
        double peak=0;
        phase="jog";
        for(float input:{660.f,0.f,-660.f,0.f})
            for(int k=0; k<160 && g.armed; ++k) {
                tick(S2_MIDDLE,k<13 ? input : 0.f);
                if(tick_lo<-reference_limit || tick_hi>reference_limit)
                    return false;
                peak=std::max({peak,std::abs(tick_lo),std::abs(tick_hi)});
            }
        std::printf("%s manual pitch max=%.2f deg armed=%d\n",L.name,peak,int(g.armed));
        return g.armed && peak > 13.;
    }
};
}
int main(int argc,char **argv) {
    auto *file=argc>1 ? std::fopen(argv[1],"w") : nullptr;
    if(argc>1 && !file)return 2;
    if(file)std::fputs("case,phase,time,state,paused,neck,cmd,v,plan,mit_vel,tau,tff,head,head_v,head_mit_vel,head_tau,head_tff,pitch,raw,pitch_target_deg,neck_integral\n",file);
    bool ok=true;
    int manual_ok=0,legacy_ok=0,stuck_ok=0,cycle_ok=0;
    for(const auto &l:cases) {
        Rig cycle(l,file);
        if (cycle.neck_cycle()) ++cycle_ok; else ok=false;
        Rig r(l,file);
        std::printf("default %.0f/%.0f\n", Config::InfantryTunnel::neck_speed_deg_s, Config::InfantryTunnel::neck_accel_deg_s2);
        if(!r.test())ok=false;
        std::puts("reduced acceleration 60/450");
        Rig previous(l,nullptr);
        previous.reduced_accel=true;
        auto& t=previous.g.robot_set->infantry_tunnel_tune;
        t.neck_speed_deg_s=60.f;
        t.neck_accel_deg_s2=450.f;
        if(!previous.test())ok=false;
        Rig loaded(l,nullptr);
        if(!loaded.loaded_raise())ok=false;
        for(int dir : {1,-1}) {
            Rig p(l,nullptr), pi(l,nullptr);
            p.L.raw_tau=pi.L.raw_tau=.008;
            double before=0., after=0.;
            if (!p.hold_load(dir,0.f,before) ||
                !pi.hold_load(dir,Config::InfantryTunnel::head_pos_ki,after) ||
                after>.25 || after>=before) ok=false;
            // 保留 25–60 ms 的长延迟，检查大偏载、高 Ki 突然卸载的最坏行程。
            Rig delayed(l,nullptr);
            if (!delayed.hold_load(dir,30.f,after,.60)) ok=false;
        }
        for(bool lagged : {false,true}) for(int dir : {1,-1})
            for(auto motion : {Rig::Move::Half,Rig::Move::Full,Rig::Move::Release,Rig::Move::Reverse}) {
                // Typical manual trace (190427, ~8 ms raw lag) and the original
                // 25–60 ms stress cases, used to compare B-mode world pitch tracking with different IMU delays.
                Rig manual(l,lagged ? nullptr : file);
                if (!lagged) manual.L.raw_tau=.008;
                if (lagged) std::printf("lagged ");
                if(manual.manual_motion(dir,motion)) ++manual_ok; else ok=false;
                Rig legacy(l,nullptr);
                legacy.L.raw_tau=manual.L.raw_tau;
                if(legacy.manual_motion(dir,motion,true)) ++legacy_ok; else ok=false;
            }
        // Nominal top, both ends of the recent contact range, and the original rig.
        for(double angle:{-68.71,-68.,-67.8,top}) {
            Rig rise(l,nullptr);
            if(!rise.raise_to_stop(angle))ok=false;
        }
        for(double at:{-132.56,-132.8}) for(double drag:{.10,.20,.30}) {
            Rig friction(l,nullptr);
            if(!friction.lower_with_drag(at,drag))ok=false;
        }
        Rig stress(l,nullptr);
        if(!stress.high_request())ok=false;
        for(float reading : {-2.f,2.f,-10.f,10.f}) {
            Rig fault(l,nullptr);
            if (fault.stuck_imu(reading)) ++stuck_ok; else ok=false;
        }
    }
    std::printf("cycles=%d/5 world=%d/80 stuck=%d/20 legacy=%d/80\n",cycle_ok,manual_ok,stuck_ok,legacy_ok);
    if(file) std::fclose(file);
    return ok?0:1;
}
