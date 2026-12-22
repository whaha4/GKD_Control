# 大 Pitch（颈部 DM4340）完整控制链路

对应代码：`src/gimbal/gimbal_temp.cc`（`bubin_apply_controls` / `bubin_demo_tick`）、`include/gimbal/bubin_pitch.hpp`、`include/configs/config_bubin.hpp`。当前为机械限位版（`NeckState = {Free, Approach, Hold, Release}`）。

---

## 0. 总链路（一个控制周期内部）

```text
┌────────────────────────────── bubin_task_run() 主循环（~500Hz) ─────────────────────────────┐
│                                                                                              │
│  IMU.snapshot() ──▶ 故障标志检查 ──▶ armed? 更新世界yaw / 互补滤波pitch                       │
│                                                                                              │
│  遥控 RC ──▶ rc_ok / centered / s1,s2 ──▶ ┌───────────────────────────────────────────┐      │
│                                           │ BubinState 状态机                          │      │
│                                           │ Locked ⇄ Drive ⇄ Hold                      │      │
│                                           │ 使能: 回中0.4s+陀螺零偏→bubin_try_arm()    │      │
│                                           │ 归位: HomingStep::Raise → YawZero          │      │
│                                           └───────────────────┬───────────────────────┘      │
│                                                               ▼                              │
│                                              bubin_apply_controls()                          │
│                                          (RC开关 → neck_key_dir / mode / pitch请求)           │
│                                                               ▼                              │
│                                              bubin_demo_tick(dt)                             │
│  ┌──────────────────────────────────────────────────────────────────────────────────────┐    │
│  │ ① 电机反馈保护(offline/status/力矩/速度/温度) ───────────────┐                        │    │
│  │ ② 取 neck/head 实测角速度、相对角、IMU pitch、计算 stale/age  │                        │    │
│  │ ③ 头部(small pitch)有限幅/目标/输出                          │                        │    │
│  │ ④ 计算 level_ok / still_level / settled ◀────────────────────┘                        │    │
│  │ ⑤ NeckState 状态机: Free / Approach / Hold / Release                                  │    │
│  │ ⑥ 颈部规划: neck_vel_deg_s / approach_plan / neck_cmd_deg                             │    │
│  │ ⑦ NeckGuard 超时/堵转检查                                                             │    │
│  │ ⑧ 颈部力矩合成 → mit_command() → neck_motor.set_pos_vel()                             │    │
│  │ ⑨ 头部输出 / yaw 输出 / 遥测发布                                                      │    │
│  └──────────────────────────────────────────────────────────────────────────────────────┘    │
│                     ▲                                                                         │
│                     └── 反馈：neck 编码器角度/速度/力矩，head 编码器，IMU ◀── 电机           │
└──────────────────────────────────────────────────────────────────────────────────────────────┘
任意检查失败 → bubin_lock(reason) → 三台电机 disable + BubinState=Locked + NeckState=Free
```

---

## 1. 使能与归位链路

```text
Locked (未使能/刚锁定)
   │
   ├─ RC 失效 / 未回中 / S2 不在允许位置 ──▶ 保持 Locked（复位零偏累计）
   │
   ├─ 连续 0.4s：rc_ok && 回中 && s2 != UP  ──▶ neutral_hold 计时 + 采集陀螺零偏
   │
   └─ neutral_hold ready ──▶ 固定零偏 ↔ bubin_try_arm()
                                │
                                ├─ 底盘4轮反馈 ✓ / 摩擦轮反馈 ✓ / 3台电机 online ✓ / IMU gyro+quat ✓
                                ├─ 否则：日志“使能失败”，保持 Locked
                                └─ 通过：
                                    neck_cmd = neck_target = neck_now
                                    mode='A'，NeckState=Free，homing=true
                                    homing_step=Raise
                                    使能 neck/head/yaw，0.5s 超时确认 status==1
                                    │
                                    ▼
                      ┌──────────── HomingStep::Raise ────────────┐
                      │ homing期间 bubin_apply_controls 直接返回    │
                      │ 每拍：Free→neck_key_dir=+1                  │
                      │       Approach→key_dir=0                    │
                      │       Hold→跳到 YawZero                     │
                      │ (靠 Free→Approach→Hold 这条主链走到顶位)    │
                      └─────────────────────────────────────────────┘
                                    │
                                    ▼
                      ┌──── HomingStep::YawZero ────┐
                      │ yaw_target → 0 (30°/s)       │
                      │ 条件: |rel|<1.0°, |tgt|<0.2°,|v|≤5°/s 持续0.1s │
                      │ 超时→锁定；完成→homing=false │
                      └─────────────────────────────┘
```

---

## 2. 遥控开关到颈部指令的映射链路

```text
S1 开关：  UP = 射击(冻结脖子)    MIDDLE = 正常
S2 开关：  UP = 冻结/保持(BubinState Hold)   MIDDLE = 抬/进入手动   DOWN = 下降
摇杆 ch1： 右杆上下，仅 mode B && NeckState==Hold && S2 != UP 时有效（小 Pitch 用）

bubin_apply_controls():
┌──────────────────────────────────────────────────────────────────────────────────────┐
│ 1. homing? → 走 homing_step，返回                                                    │
│ 2. NeckState==Release && (S1==UP || S2!=DOWN)                                        │
│        → NeckState=Hold, preload=0.5, mode='B'   (撤销下降，恢复顶位预紧)             │
│ 3. 若 S1==UP || S2==UP:                                                              │
│       Hold → mode='B'（取消“准备下降”，保持顶位预紧）                                 │
│       Approach → 取消接近，回 Free（cmd=实测角，key_dir=0，vel=0）                    │
│       Free → 冻结位置（neck_frozen=true，cmd=当前角）                                 │
│ 4. 否则：neck_frozen=false                                                            │
│       若 S2==MIDDLE:                                                                  │
│           Hold → mode='B'（进入手动）                                                 │
│           非B(mode A) && Free → neck_key_dir=+1（请求上行）                           │
│           Approach/Release → key_dir=0                                                │
│       若 S2==DOWN:                                                                    │
│           Hold && mode=='B' → 日志“准备下降”，pitch_target清零，mode='A'（头先回平）   │
│           Approach → 取消接近回 Free                                                  │
│           Free && cmd>neck_min+0.8+0.05 → neck_key_dir=-1（请求下行）                 │
│           Release → key_dir=0                                                         │
│ 5. pitch_slow = (S1==UP || fire_quiet>0)                                              │
│    pitch_request = (mode B && Hold && S2!=UP) ? ch1轴值×速度 : 0                      │
└──────────────────────────────────────────────────────────────────────────────────────┘
```

---

## 3. NeckState 状态机（完整转移）

```text
                     ┌─────────────────────────────────────────────────────┐
                     │                NeckState::Free                      │
                     │  (位置保持/自由升降；默认状态，使能后、Release后都在这里) │
                     └─────────────────────────────────────────────────────┘
                     │              │                       ▲
       up条件满足      │              │ 下行(S2=DOWN)          │ Release卸完0.5s回平
       (见下)         │              ▼                       │
                     ┌─────────────────────────────────────┐│
                     │          NeckState::Approach        ││
                     │ 低速接近顶位，找接触                 ││
                     └─────────────────────────────────────┘│
                          │             │          ▲         │
        接触确认0.25s      │             │ 取消(UP/下位)     │ 偏离水平/超时
                          ▼             ▼          │         │
                     ┌──────────────────────────────┐         │
                     │       NeckState::Hold        │─────────┘
                     │ 顶位预紧保持，mode=B 手动可用 │
                     └──────────────────────────────┘
                          │
        mode A && 头回平稳定(level_ok, |rate|≤5, 0.2s)
                          ▼
                     ┌──────────────────────────────┐
                     │      NeckState::Release      │
                     │ 卸预紧 0.5s，期间仍需回平     │
                     └──────────────────────────────┘
                          │                    ▲
       0.5s时间到 &&      │                    │ 期间 !level_ok 或 时间到后不稳定
       still_level        ▼                    │
                      回 Free ─────────────────┘  （回 Hold，preload=0.5，level_paused=1）
```

**进入各状态的具体条件**：

```text
Free → Approach（在 Free 分支末尾）：
   near_top = moving_up && speed>0 && level_ok && !neck_reversing
              && neck_cmd_deg >= neck_slow_zone_deg-0.05
   并且：neck_actual >= neck_slow_zone_deg-2 && |neck_vel_deg| <= 18°/s
   且 near_top 持续不能超 4s（朝顶位但因未回平/换向等一直进不去 → 锁定）
   进入动作：vel=0, key_dir=0, neck_plan清零, target=neck_max_deg,
             contact_since=-1, 清 approach_wait, 记录日志

Approach → Hold：
   窗口内：contact_window_low ≤ neck_actual ≤ contact_window_high
   && level_ok
   && |neck_vel_deg| < 1.5°/s
   && 反馈力矩 > baseline + 0.5 N·m
   连续满足 0.25s（contact_since）
   进入动作：contact_angle=neck_actual；gravity_hold=clamp(baseline,0.8,3.95)；
             preload=0.5；trim=0；neck_integral=0；mode='B'；cmd=neck_actual

Approach → Free（取消）：
   S1==UP 或 S2==UP；或 S2==DOWN 时
   （cmd=max(neck_min, actual)，target=cmd，key_dir=0，vel=0）

Hold → Release：
   mode=='A' && returning && settled
   returning = (mode=='A' && NeckState==Hold)
   still_level = level_ok && |pitch_rate| ≤ 5°/s
   settled = returning && still_level 持续 pitch_settle_s=0.20s
   进入动作：release_start=now，release_from_preload=preload

Release → Hold：
   !level_ok  ||  (elapsed≥0.5s && !still_level)
   → 恢复 preload=0.5，trim=0，level_paused=true

Release → Free：
   elapsed ≥ release_time_s(0.5s) && still_level
   → preload=0, mode='A', cmd=target=actual, vel=0, key_dir=0,
     support_blend=1（0.15s 内把保持力矩渐变回重力模型）, neck_integral=0
```

---

## 4. Free 状态内部链路（升降规划 + 输出）

```text
neck_key_dir (+1/-1/0) + key_time(0.15s窗口)
        │
        ▼
moving_up = key_active && dir>0 ; descending = key_active && dir<0
desired_vel = key_active ? dir × (moving_up? neck_speed_300 : neck_down_speed_300) : 0

前置门控（成立才允许动）：
  ├─ level_ok：头已回平(±3°，raw+filter 都满足)、未 suspended、未碰相对角限位、非 stale
  ├─ !stale
  ├─ !encoder_at_min && !encoder_at_max（相对角 ±20° 边界）
  ├─ !neck_recovering 或允许向内
  └─ key_active && !level_ok → desired_vel=0（level_paused，暂停等回平）

换向处理：
  若 key 方向反转且实测/规划仍沿旧方向运动(<-4°/s)：
     cmd=actual, vel=0, ramp清空, neck_reversing=true
     → 直到旧方向实测速度仍在 <-4°/s 还原前，desired_vel=0

底部/恢复：
  bottom = neck_min_deg + bottom_margin(0.8) = -133.2°
  neck_actual <= neck_min && vel<0 → vel=0, ramp清空
  neck_recovering → desired_vel 夹在 [0, 12°/s]

规划（NeckRamp::advance）：
  room = moving_up ? (slow_zone - max(cmd, actual))
                   : (min(cmd, actual) - bottom)
  closing = moving_up ? neck_vel_deg : -neck_vel_deg
  closing_ref = moving_up ? closing : max(closing, -neck_vel_deg_s)
  available = brake_room(room, closing_ref, neck_vel_deg_s, accel)
              = max(0, room - 0.025*closing - 0.5*excess/accel)
  vel_plan = advance(desired_vel, available,
                     end_speed = moving_up? 18°/s : 5°/s,
                     zone      = moving_up? 14°  : neck_bottom_zone(20°),
                     accel=300/400, jerk=18000, dt)
   （内部：jerk限制加速度变化；按剩余行程算制动上限 sqrt(end²+2·270·d)；
          转速收敛到末速；request=0时只减速不加速）

指令角推进：
  neck_cmd_deg = travel(cmd, vel_plan*dt, bottom, slow_zone)
    travel = clamp(cmd+step, min(cmd,lo), max(cmd,hi))
  超前限制：|cmd - actual| 最多 4.5°（朝运动方向）
  若 bounded == cmd（被边界卡住）→ vel=0, ramp清空
  neck_target_deg = neck_cmd_deg

指令/规划输出：neck_plan_deg_s = approach? approach_plan : neck_vel_deg_s
```

---

## 5. Approach 状态内部链路

```text
进入 Approach（见上）后，每拍：
  ① level_paused 处理：!level_ok → 暂停推进（cmd不动，积分冻结）
  ② 重力基准估计（接触前，窗口前 2°）：
       采样条件：level_ok && -74.71° ≤ neck_actual < -72.71°
                 && 1.5°/s < neck_vel_deg ≤ 18°/s
                 && |ramp.accel| ≤ 50
                 && 0.8 < fb_torque ≤ neck_default_gravity(2.45)+0.5
       → EMA：baseline = 0.1*fb + 0.9*baseline；valid=true
       若起点已在窗口上方且无基准：用上次有效值，否则默认 2.45 N·m
  ③ 接触检测：
       窗口内 && level_ok && |neck_vel_deg| < 1.5°/s
       && fb_torque > baseline + 0.5 N·m
       → contact_since 开始计时；连续 0.25s → 切 Hold（见状态机）
       丢失条件 → contact_since=-1
  ④ 未接触时的推进（替代 Free 规划器）：
       不运行本拍 ramp；approach_plan = 
          cap = 10.5 + (18-10.5)·approach_weight(leading, neck_max-1°, neck_max)
          approach_plan = min(cap, neck_speed, prior + accel·dt)
       leading = max(cmd, actual)
       approach_ff = approach_weight(leading, slow_zone(-72.71), neck_max(-68.71))
              （平滑曲线 1→0，到标称顶位为0，用于渐退速度和摩擦前馈）
       was_approaching 时：cmd += approach_plan*dt (朝 neck_max+20° 探触)
  ⑤ 越界保护：
       neck_actual > contact_window_high(-65.71) 且未确认接触 → 锁定
       approach 持续 > neck_approach_timeout_s(4s) 未接触 → 锁定
  ⑥ 探触限力：
       probing = approaching && (actual >= neck_max || (actual >= contact_window_low && approach_plan==0))
       → 力矩上限 = min(neck_max_torque, baseline + 0.5 + 0.25)
              = baseline + 0.75 N·m
```

---

## 6. Hold / Release 内部链路

```text
Hold:
  ├─ 漂移保护：|neck_actual - contact_angle| > 4° → 锁定
  ├─ neck_cmd_deg = contact_angle_deg
  ├─ neck_hold_trim_nm（有界 P，无积分）：
  │     err = contact_angle - actual
  │     |err| ≤ 0.4°        → trim = 0
  │     err > 0.4°          → trim = min(0.5*(err-0.4), +0.8)
  │     err < -0.4°         → trim = max(0.5*(err+0.4), -0.8)
  ├─ 若 settled → 去 Release
  └─ 力矩：model = gravity_hold_nm + preload_nm(0.5) + neck_hold_trim_nm
           mit_command(目标速度=0, 实测速度, kd=1.5, model, limit=5, integral=0, di=0)

Release:
  ├─ 漂移保护：|neck_actual - contact_angle| > 4° → 锁定
  ├─ elapsed = now - release_start
  ├─ preload_nm = release_from_preload × clamp(1 - elapsed/0.5, 0, 1)
  ├─ trim = 0
  ├─ 若 !level_ok 或 (elapsed≥0.5 && !still_level) → 回 Hold，preload=0.5
  └─ 若 elapsed≥0.5 && still_level → 回 Free
        mode='A'; cmd=target=actual; vel=0; key_dir=0; support_blend=1;
        neck_integral=0
```

---

## 7. 力矩合成与电机输出链路（两套公式）

```text
A. Free / Approach：
   err_rad       = (neck_cmd_deg - neck_actual) × π/180
   motion_rate   = approaching ? approach_plan×π/180 : (dynamic ? neck_plan×π/180 : 0)
   ff_weight     = approaching ? approach_ff : 1
   vel_cmd       = neck_vel_ff(0.85) × motion_rate × ff_weight

   G             = neck_gravity_scale × (-1.60 sin(q) - 1.13 cos(q))    q夹在[-2.34,-1.18]rad
   inertia       = clamp(neck_accel_ff(0.025) × a_n, ±0.65)             a_n限±700°/s²，仅Free动态
   friction      = neck_friction_ff(0.25) × tanh(motion_rate/0.16) × ff_weight
   model         = G + support_blend×(gravity_hold_nm-G) + inertia + friction
   P             = tracking_torque(neck_pos_kp(50)×err_rad, motion_rate, measured_vel)
   damp          = free_neck ? neck_damp(0)×(vel_cmd-measured_vel) : 0
   bottom_trim   = BottomTrim.update(actual-(neck_min+0.8),
                                     descending? neck_plan : 0, neck_vel, dt)
                   （仅下行末 2° 附近、低速时生效，±0.3 N·m，最后0.3°渐退）
   base_torque   = model + P + damp + bottom_trim
   limit         = probing ? min(neck_max_torque, baseline+0.75) : neck_max_torque(5)
   di            = freeze_i ? 0 : neck_ki(80) × err_rad × dt
                   freeze_i = (low && err<0) || (approaching && approach_plan==0)
   mit_command(vel_cmd, measured_vel, kd=1.5, base_torque, limit,
               neck_integral, di, forbid_negative=(actual<=neck_min))
   dynamic = Free && !recovering && !frozen && !reversing && !level_paused && !stale
             （否则 motion_rate=0、inertia=0，位置P仍工作）

B. Hold / Release：
   model = gravity_hold_nm + preload_nm + neck_hold_trim_nm
   mit_command(0, measured_vel, kd=1.5, model, limit=5, integral=0, di=0)
   neck_integral = 0

mit_command(内部)：
   limit = clamp(limit, 0, 5)
   [forbid_negative] target = max(0, target)
   target = clamp(target, ±limit/kd)
   damping = kd × (target - measured)
   lo = max(-limit, -limit - damping)
   hi = min( limit,  limit - damping)
   [forbid: lo=max(lo,0) / hi=min(hi,0)]
   若 lo > hi 或 limit==0 → integral=0; 返回 {0, 0, -kd·measured}（只保留被动阻尼）
   integral = clamp(integral, ±limit)，按 di 在 [lo,hi] 内更新
   ff = clamp(base_torque + integral, lo, hi)
   返回 {target_speed, ff, ff + damping(=估算总力矩)}

最终下发：
   neck_motor.set_pos_vel(0.f, neck_mit_vel_rad_s, neck_tff_log)
   → DM4340 MIT：τ = tff + kd(1.5) × (MIT目标速度 - 实测速度)
```

---

## 8. 保护检查链路（每拍最先跑）

```text
① bubin_tick()
   ├─ robot_set->bubin_fault → lock
   ├─ armed 时 IMU gyro/quat 必须有效，否则 lock
   └─ 遥控掉线/状态不满足 → requested=Locked → lock
② bubin_demo_tick() 逐台电机 check_motor()：
   ├─ offline → lock
   ├─ raw.status != 1（且非使能窗口）→ lock
   ├─ |feedback.torque| > 阈值（neck 10 / head 9.5 / yaw 9.5）→ lock
   ├─ |velocity| > vel_limit_deg_s(360)（yaw 特殊 420/550）→ lock
   ├─ tmos/trot > temp_limit_c(80) → lock
③ 颈部专用：
   ├─ neck_actual <= neck_low_trip_deg(-137°) 且 !neck_recovering → lock
   ├─ neck_actual >= neck_min → neck_recovering=false
   └─ 非有限 angle/vel/dt≤0 → lock
④ 相对角：
   encoder_relative = 209.7 + neck_actual - head_now
   encoder_at_min = relative <= -20° ; encoder_at_max = relative >= +20°
   → 进 level_ok 门控；Free 停 vel；Head 限幅用 19.5°
⑤ NeckGuard 超时：
   ├─ approach 状态持续 4s（neck_approach_timeout_s）→ lock
   └─ tracking && |cmd-actual|≥4° && |vel|<2°/s 持续 0.8s → lock
   tracking = Free || (Approach && actual < contact_window_low)
⑥ 数据陈旧：
   stale = dt>10ms || age>15ms
   → 暂停规划/接近/接触确认；Free/Approach 的 cmd 对齐 actual、清积分；
     Head 对应暂停/只保留阻尼
⑦ 其他：颈部接近前 near_top 持续 4s 进不去 Approach → lock
```

---

## 9. 与小 Pitch 的接口（大 Pitch 视角）

```text
小 Pitch 侧产生：
  pitch_now（IMU 四元数世界pitch）、pitch_guard（互补滤波pitch）、pitch_rate_deg_s
  head 实测编码器 → 算 encoder_relative
  level_ok = !stale && !pitch_suspended && !encoder_at_min/max
             && |pitch_now| ≤ 3° && |pitch_guard| ≤ 3°
  still_level = level_ok && |pitch_rate| ≤ 5°/s
  settled = (mode=='A' && Hold) && still_level 持续 0.2s
            │
            ▼ 传给大 Pitch 作为门控：
  Free 上下行：level_ok 不满足 → desired_vel=0（暂停等回平）
  Approach：level_ok 不满足 → 暂停推进 + 不确认接触
  Hold→Release：必须 settled
  Release：level_ok/still_level 不满足 → 退回 Hold

反方向耦合（大 Pitch → 小 Pitch）：
  颈部实测速度 neck_vel_deg → 头部 desired 里
  desired = neck_head_ff(1.0)×neck_vel_deg + pitch_sign×world_rate
  （脖子动，头同步反向补偿，保持世界 pitch 不变）
```

---

整体结构就是：**开关/归位 → NeckState 四状态 → Free/Approach 用规划器 + 前馈模型 → Hold/Release 用预紧 + 模型 → 统一 mit_command 限幅下发**，每个环节都被 `level_ok`（头回平）、相对角限位和独立保护看住；出错一律 `bubin_lock()` 全失能。
