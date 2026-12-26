# 2026-12-22 颈部 ID2 机械限位与无挡块试验记录

## 最终回退结果

已恢复重新标定前的机械限位版本。Windows 两份 yaw-simple 工程均恢复了各自原有的配置和两份 Pitch 测试。NUC 的 `gkd-control-simpal` 已从 `.pitch-backups/neck-limits-24r_qxca` 恢复配置、两份测试和原版 `release/infantry_tunnel`，逐文件校验通过。程序 SHA-256 为 `0cb629b88a1c73344f96fcec7023558a5e9115b45eb19e24494dfe83a5b76d68`。未启动实车。

ID2 标称顶位 −68.71°，接触窗口 −72.71° 至 −65.71°，下行软限位 −134°，下行规划终点 −133.2°，下方越界保护线 −137°。ID7 零点仍为 −17.781°。本次回退前的 NUC 备份为 `.pitch-backups/before-angle-restore-seyhb6sl`。

**注意** 实测下端 −136.355° 在旧保护线 −137° 之前。若实物位置仍与该测量一致，不能依靠旧保护线防止撞底。上端也须核对实体挡块是否位于恢复后的接触窗口内。

## 此前的无挡块试验记录（历史配置）

以下内容记录第一次回退及试验差异，采用当时重新标定后的角度。试验版没有安装到 NUC，也没有实车运行。

**机械限位版依赖实体上挡块。** 如挡块已拆除，请先恢复挡块并核对位置，再使能。原逻辑在接近阶段会继续推进指令以检测接触，缺少挡块时可能越过标定顶位，随后保护停机。断电或失能前请支撑头颈。

## 两个版本的差异

| 项目 | 回退保留的机械限位版 | 本次撤回的无挡块试验 |
|---|---|---|
| 上行目标 | 标称顶位 −76.751°，接近时允许向上继续探触 | 指令封顶 −76.751°，末段减速 |
| 进入 B 模式 | 在 −80.751° 至 −73.751° 窗口内，头部回平、颈速绝对值低于 1.5°/s、力矩高于基准 0.5 N·m，持续 0.25 s | 头部回平、指令到顶、位置误差不超过 0.6°、颈速绝对值不超过 1.5°/s，持续 0.25 s |
| 保持与下降 | 重力基准加 0.5 N·m 预紧和位置修正，回平后卸预紧 0.5 s | 重力补偿和位置闭环保持，回平后允许下降，无预紧 |
| 上越界 | 接近阶段超过 −73.751° 且未确认接触时锁定 | 使能前及运行中检查 −73.751° 上越界线 |

保留标定文件 `neck_limits_20261222_222339_867832640.json` 的读数。ID2 下端编码 26529，对应 −136.355°。上端编码 29256，对应 −76.751°。下行软限位 −135.355°，规划终点 −134.555°，下越界保护 −136.105°。本次回退不更改 ID7 零点、Pitch 参数或底盘跟随配置。

## 文件清单

以下路径分别相对 Windows 的 `GKD_Control/GKD_Control` 和 `GKD_Control/GKD_Control_yaw_simple`。两份工程各有 7 个文件，回退时各自使用试验前的副本。两份工程此前已有差异。

| 文件 | 无挡块试验中的修改 |
|---|---|
| `include/configs/config_infantry_tunnel.hpp` | 将探触和预紧常量换成到位误差、速度、持续时间及上越界线 |
| `include/gimbal/gimbal_temp.hpp` | 移除卸预紧状态、接触基准和相关计时变量 |
| `include/gimbal/infantry_tunnel_pitch.hpp` | 增加顶位稳定计时，更新超时原因 |
| `src/gimbal/gimbal_temp.cc` | 修改归位、接近、保持、下降、越界检查和遥测，预紧字段置零 |
| `tests/infantry_tunnel_pitch_test.cc` | 覆盖无接触到位、误触发、稳定计时中断和越界 |
| `tests/infantry_tunnel_pitch_dynamics.cc` | 去掉仿真硬挡块，检查不同起点和负载下的到位与保持 |
| `tests/yaw_cascade_can_test.cc` | 仿真初始颈角使用标定顶位，去掉对接触角变量的依赖 |

## 验证范围

无挡块试验的 5 种负载与 4 个起点组合均进入 B 模式。从下方抬升时，模拟峰值最大超出目标约 0.79°。颈部专项检查通过，完整 Pitch 测试未全部通过，包含旧测试的 14° 断言与当前头部范围不一致、部分手动俯仰跟踪失败等问题。结果仅适用于模拟条件。

NUC 工程为 `/home/fish/Desktop/agkd/gkd-control-simpal`。检查时 7 个文件与 Windows 主工程的机械限位版一致（统一换行后比较），release 程序 SHA-256 为 `d1e693fcb02ce8d056d342765ae7bc55e9de2d5ca6e0b8ee2a311cdbed3408c5`，无运行中的 infantry_tunnel 进程。

## 附录 · 试验改动原文

以下差异从机械限位版指向无挡块试验版。每份仅包含本次改动，比较时统一换行符。

<details>
<summary>GKD_Control · 7 个文件</summary>

```diff
--- a/include/configs/config_infantry_tunnel.hpp
+++ b/include/configs/config_infantry_tunnel.hpp
@@ -64,7 +64,7 @@
         inline constexpr float imu_pitch_min_deg = -20.0f;
         inline constexpr float imu_pitch_max_deg = 20.0f;
         inline constexpr float pitch_level_tol_deg = 3.0f;
-        inline constexpr float pitch_settle_s = 0.20f;  // 持续回平后才卸预紧
+        inline constexpr float pitch_settle_s = 0.20f;  // 持续回平后才允许下降
         inline constexpr float pitch_margin_deg = 0.0f; // 手动目标 ±20°，不扣固定余量
         inline constexpr float neck_approach_timeout_s = 4.0f;
         inline constexpr float neck_stall_timeout_s = 0.8f;
@@ -113,24 +113,17 @@
         inline constexpr float neck_low_trip_deg = neck_lower_stop_deg + 0.25f; // 正常行程内越界保护，启动恢复除外
         static_assert(neck_lower_stop_deg < neck_low_trip_deg && neck_low_trip_deg < neck_min_deg &&
                       neck_min_deg < neck_slow_zone_deg);
-        inline constexpr float contact_window_low_deg = neck_max_deg - 4.0f;
-        inline constexpr float contact_window_high_deg = neck_max_deg + 3.0f;
-        inline constexpr float neck_approach_target_deg = neck_max_deg + 20.0f;
+        // ID2 无上端挡块。规划止于标定位置，独立保留原上越界保护线。
+        inline constexpr float neck_high_trip_deg = neck_max_deg + 3.0f;
+        inline constexpr float neck_top_tol_deg = 0.6f;
+        inline constexpr float neck_top_vel_deg_s = 1.5f;
+        inline constexpr float neck_top_settle_s = 0.25f;
         inline constexpr float neck_recovery_deg_s = 12.0f;  // 下限外恢复
         inline constexpr float neck_approach_entry_deg_s = 18.0f; // 实测入段门槛
         // 自由上行末速与接近段上限一致。实测入段门槛独立检查。
         inline constexpr float neck_approach_deg_s = 18.0f;
-        inline constexpr float neck_probe_zone_deg = 1.0f;  // 标称顶位前的末次减速距离
-        inline constexpr float neck_probe_deg_s = 10.5f;    // 探触时的位置指令推进速度
-        static_assert(neck_probe_deg_s > 0.f && neck_probe_deg_s <= neck_approach_deg_s &&
-                      neck_approach_deg_s <= neck_approach_entry_deg_s &&
-                      neck_probe_zone_deg > 0.f && neck_probe_zone_deg <= neck_max_deg - neck_slow_zone_deg);
-        inline constexpr float contact_cap_margin_nm = 0.25f; // 顶位探触与确认限力，留出反馈余量
-        inline constexpr float contact_vel_deg_s = 1.5f;
-        inline constexpr float contact_torque_margin_nm = 0.5f;
-        inline constexpr float contact_confirm_s = 0.25f;
-        inline constexpr float preload_torque_nm = 0.5f;
-        inline constexpr float release_time_s = 0.5f;
+        static_assert(neck_approach_deg_s > 0.f && neck_approach_deg_s <= neck_approach_entry_deg_s);
+        static_assert(neck_top_tol_deg > 0.f && neck_max_deg + neck_top_tol_deg < neck_high_trip_deg);
         inline constexpr float hold_drift_limit_deg = 4.0f;
         inline constexpr float neck_max_torque_nm = 5.0f;
         inline constexpr float head_max_torque_nm = 5.0f;
--- a/include/gimbal/gimbal_temp.hpp
+++ b/include/gimbal/gimbal_temp.hpp
@@ -48,7 +48,7 @@
         Shoot::Shoot shoot;
 
         enum class InfantryTunnelState { Locked, Drive, Hold };
-        enum class NeckState { Free, Approach, Hold, Release };
+        enum class NeckState { Free, Approach, Hold };
         enum class HomingStep { Idle, Raise, YawZero };
 
         InfantryTunnelState infantry_tunnel_state = InfantryTunnelState::Locked;
@@ -106,7 +106,6 @@
         float neck_mit_vel_rad_s = 0.f, head_mit_vel_rad_s = 0.f;
         float neck_tau_est_nm = 0.f, head_tau_est_nm = 0.f;
         float neck_model_nm = 0.f, head_model_nm = 0.f;
-        float support_blend = 0.f;
         int last_neck_dir = 0;
         bool neck_reversing = false;
         InfantryTunnelPitch::Dwell approach_wait;
@@ -114,17 +113,8 @@
         int neck_key_dir = 0;
         double neck_key_time_s = -1e9;
         float neck_integral = 0.f;
-        float neck_baseline_torque = 0.f;
-        bool neck_baseline_valid = false;
-        float neck_last_gravity_nm = 0.f;   // 最近一次在接近区（未接触）测得的有效重力基准
-        bool neck_last_gravity_valid = false;
-        float neck_hold_trim_nm = 0.f;      // Hold 有界位置修正力矩（不累积）
-        double contact_since_s = -1.0;
-        float contact_angle_deg = 0.f;
+        float neck_hold_trim_nm = 0.f;
         float gravity_hold_nm = 0.f;
-        float preload_nm = 0.f;
-        double release_start_s = 0.0;
-        float release_from_preload = 0.f;
 
         float pitch_request_deg_s = 0.f;
         bool pitch_slow = false;
--- a/include/gimbal/infantry_tunnel_pitch.hpp
+++ b/include/gimbal/infantry_tunnel_pitch.hpp
@@ -161,12 +161,12 @@
 };
 
 struct NeckGuard {
-    Dwell stall, approach, level;
+    Dwell stall, approach, level, top;
 
     const char *fault(double now, bool approaching, bool tracking, float error,
                       float speed, float approach_timeout, float stall_timeout) {
         if (approach.elapsed(approaching, now, approach_timeout))
-            return "颈部接近限位超时，未确认接触";
+            return "颈部软件顶位到位超时，角度或速度未稳定";
         if (stall.elapsed(tracking && std::abs(error) >= 4.0f && std::abs(speed) < 2.0f,
                           now, stall_timeout))
             return "颈部跟踪误差过大且持续低速，疑似堵转";
--- a/src/gimbal/gimbal_temp.cc
+++ b/src/gimbal/gimbal_temp.cc
@@ -932,17 +932,14 @@
         neck_plan_deg_s = head_plan_deg_s = 0.f;
         neck_mit_vel_rad_s = head_mit_vel_rad_s = 0.f;
         neck_tau_est_nm = head_tau_est_nm = 0.f;
-        neck_model_nm = head_model_nm = support_blend = 0.f;
+        neck_model_nm = head_model_nm = 0.f;
         last_neck_dir = 0;
         neck_reversing = false;
         approach_wait = {};
         neck_key_dir = 0;
         neck_vel_deg_s = 0.0f;
         neck_integral = 0.0f;
-        neck_baseline_valid = false;
-        contact_since_s = -1.0;
         gravity_hold_nm = 0.0f;
-        preload_nm = 0.0f;
         neck_hold_trim_nm = 0.0f;
         level_paused = false;
         neck_frozen = false;
@@ -1013,6 +1010,10 @@
         }
         const float neck_now = infantry_tunnel_neck_deg();
         const float yaw_rel_now = infantry_tunnel_yaw_rel_deg();
+        if (!std::isfinite(neck_now) || neck_now >= neck_high_trip_deg) {
+            infantry_tunnel_log("使能失败：颈角 %+.3f° 无效或达到上方保护线 %+.3f°", neck_now, neck_high_trip_deg);
+            return false;
+        }
         if (neck_now < neck_min_deg || neck_now > neck_max_deg) {
             infantry_tunnel_log("警告：颈部当前 %+.2f° 不在软限位 [%+.2f, %+.2f] 内，先保持当前位置",
                       neck_now, neck_min_deg, neck_max_deg);
@@ -1028,10 +1029,7 @@
         static_lp_valid = false;
         mode = 'A';
         neck_state = NeckState::Free;
-        neck_baseline_valid = false;
-        contact_since_s = -1.0;
         gravity_hold_nm = 0.0f;
-        preload_nm = 0.0f;
         neck_hold_trim_nm = 0.0f;
         level_paused = false;
         neck_integral = 0.0f;
@@ -1048,7 +1046,7 @@
         neck_plan_deg_s = head_plan_deg_s = 0.f;
         neck_mit_vel_rad_s = head_mit_vel_rad_s = 0.f;
         neck_tau_est_nm = head_tau_est_nm = 0.f;
-        neck_model_nm = head_model_nm = support_blend = 0.f;
+        neck_model_nm = head_model_nm = 0.f;
         last_neck_dir = 0;
         neck_reversing = false;
         approach_wait = {};
@@ -1068,7 +1066,7 @@
         head_motor.enable();
         yaw_motor.enable();
         enable_deadline_s = now_s + enable_timeout_s;
-        infantry_tunnel_log("整机就绪：已使能，开始自动归位（先抬颈部到顶位预紧，再转 yaw 到零点；"
+        infantry_tunnel_log("整机就绪：已使能，开始自动归位（先抬颈部到软件顶位，再转 yaw 到零点；"
                   "当前 yaw 相对角 %+.3f°，世界 yaw %+.3f°）",
                   yaw_rel_now, yaw_world_deg);
         return true;
@@ -1094,7 +1092,7 @@
                 homing_step = HomingStep::YawZero;
                 yaw_home_start_s = now_s;
                 yaw_settled_s = -1;
-                infantry_tunnel_log("归位①完成：颈部到顶并预紧保持，开始旋转 yaw 到零点");
+                infantry_tunnel_log("归位①完成：颈部软件顶位已稳定，开始旋转 yaw 到零点");
             } else {
                 neck_key_dir = 0;
             }
@@ -1148,19 +1146,13 @@
             infantry_tunnel_homing_step(dt);
             return;
         }
-        // 卸预紧期间撤销下降时仍在顶位，直接恢复保持，禁止再进入下降段。
-        if (neck_state == NeckState::Release && (s1 == S1_UP || s2 != S2_DOWN)) {
-            neck_state = NeckState::Hold;
-            preload_nm = preload_torque_nm;
-            mode = 'B';
-        }
         // S1 高=射击时脖子冻结；S2 高=暂不处理也冻结当前姿势
         if (s1 == S1_UP || s2 == S2_UP) {
-            // 回平期间取消下降，仍保持顶位预紧。
+            // 回平期间取消下降，仍保持软件顶位。
             if (neck_state == NeckState::Hold) mode = 'B';
             if (neck_state == NeckState::Approach) {
                 neck_state = NeckState::Free;
-                contact_since_s = -1.0;
+                neck_guard.top = {};
                 neck_cmd_deg = std::max(neck_min_deg, infantry_tunnel_neck_deg());
                 neck_target_deg = neck_cmd_deg;
                 neck_key_dir = 0;
@@ -1189,8 +1181,7 @@
                     if (neck_state == NeckState::Free) {
                         neck_key_dir = 1;
                         neck_key_time_s = now_s;
-                    } else if (neck_state == NeckState::Approach ||
-                               neck_state == NeckState::Release) {
+                    } else if (neck_state == NeckState::Approach) {
                         neck_key_dir = 0;
                     }
                 } else {
@@ -1200,9 +1191,9 @@
                 if (mode == 'B' || neck_state == NeckState::Hold ||
                     neck_state == NeckState::Approach) {
                     if (neck_state == NeckState::Hold) {
-                        // A + Hold 表示先回平，保留原预紧和漂移保护，允许撤销下降请求。
+                        // A + Hold 表示先回平，保持顶位和漂移保护，允许撤销下降请求。
                         if (mode == 'B') {
-                            infantry_tunnel_log("准备下降：保持预紧，等待头部回平");
+                            infantry_tunnel_log("准备下降：保持软件顶位，等待头部回平");
                             pitch_target = {};
                             pitch_target_delta_pending = 0.f;
                             mode = 'A';
@@ -1212,7 +1203,7 @@
                         neck_vel_deg_s = 0.0f;
                     } else if (neck_state == NeckState::Approach) {
                         neck_state = NeckState::Free;
-                        contact_since_s = -1.0;
+                        neck_guard.top = {};
                         neck_cmd_deg = std::max(neck_min_deg, infantry_tunnel_neck_deg());
                         neck_target_deg = neck_cmd_deg;
                         neck_key_dir = 0;
@@ -1228,8 +1219,6 @@
                         neck_key_dir = 0;
                         neck_vel_deg_s = 0.0f;
                     }
-                } else if (neck_state == NeckState::Release) {
-                    neck_key_dir = 0;
                 }
             }
         }
@@ -1386,6 +1375,10 @@
         const float neck_actual = neck_fb.data.position * kInfantryTunnelRad2Deg;
         const float neck_vel_deg = neck_fb.data.velocity * kInfantryTunnelRad2Deg;
         const float head_now = head_fb.data.position * kInfantryTunnelRad2Deg;
+        if (neck_actual >= neck_high_trip_deg) {
+            infantry_tunnel_lock("颈部实际角度达到上方保护线");
+            return;
+        }
         if (neck_actual >= neck_min_deg) neck_recovering = false;
         if (!neck_recovering && neck_actual <= neck_low_trip_deg) {
             infantry_tunnel_lock("颈部实际角度越过下方保护线");
@@ -1529,8 +1522,6 @@
                 infantry_tunnel_lock("颈部进入低速接近前未能稳定");
                 return;
             }
-            if (!moving_up || !level_ok || neck_reversing || neck_actual < contact_window_low_deg - 2.f)
-                neck_baseline_valid = false;
             if (near_top && neck_actual >= neck_slow_zone_deg - 2.f &&
                 std::abs(neck_vel_deg) <= neck_approach_entry_deg_s) {
                 approach_wait = {};
@@ -1539,25 +1530,12 @@
                 neck_vel_deg_s = 0.0f;
                 neck_key_dir = 0;
                 neck_target_deg = neck_max_deg;
-                contact_since_s = -1.0;
+                neck_guard.top = {};
                 infantry_tunnel_log("进入低速接近：目标顶位 %+.2f°，限速 %.1f°/s，力矩上限 %.1f N·m",
                           neck_max_deg, neck_approach_deg_s, tune.neck_max_torque_nm);
             }
         }
 
-        // 接近起点与接触窗口下沿重合。提前利用窗外最后 2° 的低速上行样本，
-        // 排除高速制动、停顿和窗内受力；若无合适样本，沿用上次基准或配置值。
-        const float fb_tau = neck_fb.data.torque;
-        const bool sampling_up = neck_state == NeckState::Approach ||
-            (neck_state == NeckState::Free && last_neck_dir > 0 && !neck_reversing);
-        if (sampling_up && level_ok && neck_actual >= contact_window_low_deg - 2.f &&
-            neck_actual < contact_window_low_deg && neck_vel_deg > contact_vel_deg_s &&
-            neck_vel_deg <= neck_approach_entry_deg_s && std::abs(neck_ramp.accel) <= 50.f &&
-            fb_tau > 0.8f && fb_tau <= tune.neck_default_gravity_nm + contact_torque_margin_nm) {
-            if (!neck_baseline_valid) neck_baseline_torque = fb_tau;
-            else neck_baseline_torque += 0.1f * (fb_tau - neck_baseline_torque);
-            neck_baseline_valid = true;
-        }
         if (neck_state == NeckState::Approach) {
             neck_ramp = {};
             if (!level_ok) {
@@ -1570,137 +1548,59 @@
                 infantry_tunnel_log("IMU pitch 回到水平范围，继续接近");
                 level_paused = false;
             }
-            if (neck_actual >= contact_window_low_deg && !neck_baseline_valid) {
-                // 起点已经在接触窗口内/上方（例如锁机后重新武装、从顶位附近再次接近）：
-                // 不能拿当前可能处于接触/预紧状态的力矩当重力基准，否则 Hold 力矩不足会下滑。
-                if (neck_last_gravity_valid && neck_last_gravity_nm > 0.8f) {
-                    neck_baseline_torque = neck_last_gravity_nm;
-                } else {
-                    neck_baseline_torque = tune.neck_default_gravity_nm;
-                }
-                neck_baseline_valid = true;
-                gravity_hold_nm = neck_baseline_torque;
-                infantry_tunnel_log("接近起点已在接触窗口附近：使用重力基准 %+.2f N·m",
-                          neck_baseline_torque);
-            }
-            const float base = neck_baseline_torque;
-            const bool in_window = neck_actual >= contact_window_low_deg &&
-                                   neck_actual <= contact_window_high_deg;
-            const bool touching = in_window && level_ok &&
-                                  std::abs(neck_vel_deg) < contact_vel_deg_s &&
-                                  fb_tau > base + contact_torque_margin_nm;
-            if (touching) {
-                if (contact_since_s < 0.0) {
-                    contact_since_s = now_s;
-                }
-                if (now_s - contact_since_s >= contact_confirm_s) {
-                    neck_state = NeckState::Hold;
-                    contact_angle_deg = neck_actual;
-                    gravity_hold_nm = std::clamp(
-                        base, 0.8f, std::max(0.8f, tune.neck_default_gravity_nm + 1.5f));
-                    if (base >= 0.8f) {
-                        neck_last_gravity_nm = base;
-                        neck_last_gravity_valid = true;
-                    }
-                    preload_nm = preload_torque_nm;
-                    neck_hold_trim_nm = 0.0f;
-                    neck_integral = 0.0f;
-                    mode = 'B';
-                    contact_since_s = -1.0;
-                    neck_cmd_deg = neck_actual;
-                    level_paused = false;
-                    infantry_tunnel_log("检测到限位接触 @ %+.2f°（基准力矩 %+.2f N·m）："
-                              "切到力矩预紧保持（重力 %+.2f + 预紧 %.2f N·m），进入模式B",
-                              neck_actual, base, base, preload_nm);
-                }
-            } else {
-                contact_since_s = -1.0;
-                if (level_ok && tune.neck_accel_deg_s2 > 0.f) {
-                    const float leading = std::max(neck_actual, neck_cmd_deg);
-                    approach_ff = InfantryTunnelPitch::approach_weight(leading, neck_slow_zone_deg, neck_max_deg);
-                    // 只推迟位置规划的末次减速，速度与摩擦前馈仍从接近起点逐渐撤掉。
-                    const float cap = neck_probe_deg_s + (neck_approach_deg_s - neck_probe_deg_s) *
-                        InfantryTunnelPitch::approach_weight(leading, neck_max_deg - neck_probe_zone_deg, neck_max_deg);
-                    const float motion_dt = std::min(dt, .010f);
-                    // 运动中切换时保留上一拍速度，不在 Free 已推进位置的同一拍再提速。
-                    const float prior = std::max(0.f, neck_plan_deg_s);
-                    const float dv = was_approaching || prior == 0.f
-                        ? tune.neck_accel_deg_s2 * motion_dt : 0.f;
-                    approach_plan = std::min({cap, tune.neck_speed_deg_s, prior + dv});
-                    if (was_approaching) {
-                        neck_cmd_deg = infantry_tunnel_approach(neck_cmd_deg, neck_approach_target_deg,
-                                                     approach_plan * motion_dt);
-                    }
-                }
-            }
-            if (neck_state == NeckState::Approach && neck_actual > contact_window_high_deg) {
-                infantry_tunnel_lock("接近限位未检测到接触，停机");
+            // 无挡块：末段减速到软件顶位。位置指令和实测位置都不得用于向外探触。
+            if (level_ok && tune.neck_accel_deg_s2 > 0.f && tune.neck_speed_deg_s > 0.f) {
+                const float motion_dt = std::min(dt, .010f);
+                const float before = std::min(neck_cmd_deg, neck_max_deg);
+                const float room = neck_max_deg - before;
+                const float dv = tune.neck_accel_deg_s2 * motion_dt;
+                const float prior = std::max(0.f, neck_plan_deg_s);
+                const float cap = std::sqrt(2.f * std::min(tune.neck_accel_deg_s2, 270.f) * room);
+                const float rate = std::min({neck_approach_deg_s, tune.neck_speed_deg_s, cap,
+                    prior + (was_approaching || prior == 0.f ? dv : 0.f)});
+                if (was_approaching) neck_cmd_deg = std::min(neck_max_deg, before + rate * motion_dt);
+                const float leading = std::max(neck_cmd_deg, neck_actual);
+                approach_ff = InfantryTunnelPitch::approach_weight(leading, neck_slow_zone_deg, neck_max_deg);
+                approach_plan = leading >= neck_max_deg ? 0.f : rate;
+            }
+            const bool at_top = level_ok && std::abs(neck_cmd_deg - neck_max_deg) < .001f &&
+                std::abs(neck_actual - neck_max_deg) <= neck_top_tol_deg &&
+                std::abs(neck_vel_deg) <= neck_top_vel_deg_s;
+            if (neck_guard.top.elapsed(at_top, now_s, neck_top_settle_s)) {
+                neck_state = NeckState::Hold;
+                neck_cmd_deg = neck_target_deg = neck_max_deg;
+                neck_vel_deg_s = 0.f;
+                mode = 'B';
+                level_paused = false;
+                infantry_tunnel_log("颈部软件顶位稳定 @ %+.3f°，进入模式B（位置保持）", neck_actual);
+            }
+        } else if (neck_state == NeckState::Hold) {
+            if (std::abs(neck_max_deg - neck_actual) > hold_drift_limit_deg) {
+                infantry_tunnel_lock("颈部偏离软件顶位过大，停机");
                 return;
             }
-        } else if (neck_state == NeckState::Hold) {
-            if (std::abs(neck_actual - contact_angle_deg) > hold_drift_limit_deg) {
-                infantry_tunnel_lock("预紧保持异常：颈部相对接触角度偏移超限，停机");
-                return;
-            }
-            neck_cmd_deg = contact_angle_deg;
-            // 有界比例修正：只按相对接触角度的偏移补一点力矩（不积分，不随时间累积），
-            // 补偿重力基准的小偏差/头部动作带来的负载变化；最大 ±trim_max，总力矩仍受 5 N·m 限幅。
-            const float hold_err_deg = contact_angle_deg - neck_actual;
-            const float dead = 0.4f;
-            const float kp_hold = tune.neck_hold_kp_nm_per_deg;
-            const float trim_max = std::max(0.0f, tune.neck_hold_trim_max_nm);
-            if (hold_err_deg > dead) {
-                neck_hold_trim_nm = std::min(kp_hold * (hold_err_deg - dead), trim_max);
-            } else if (hold_err_deg < -dead) {
-                neck_hold_trim_nm = std::max(kp_hold * (hold_err_deg + dead), -trim_max);
-            } else {
-                neck_hold_trim_nm = 0.0f;
-            }
+            neck_target_deg = neck_cmd_deg = neck_max_deg;
             if (settled) {
-                neck_state = NeckState::Release;
-                release_start_s = now_s;
-                release_from_preload = preload_nm;
-                infantry_tunnel_log("头部已稳定回平，开始卸预紧");
-            }
-        } else if (neck_state == NeckState::Release) {
-            if (std::abs(neck_actual - contact_angle_deg) > hold_drift_limit_deg) {
-                infantry_tunnel_lock("卸预紧时颈部偏移超限");
-                return;
-            }
-            const float elapsed = static_cast<float>(now_s - release_start_s);
-            const float ratio = std::clamp(1.0f - elapsed / release_time_s, 0.0f, 1.0f);
-            preload_nm = release_from_preload * ratio;
-            neck_hold_trim_nm = 0.0f;
-            if (!level_ok || (elapsed >= release_time_s && !still_level)) {
-                neck_state = NeckState::Hold;
-                preload_nm = preload_torque_nm;
-                level_paused = true;
-                infantry_tunnel_log("卸预紧时偏离水平，重新等待回平");
-            } else if (elapsed >= release_time_s) {
-                preload_nm = 0.0f;
                 neck_state = NeckState::Free;
                 mode = 'A';
-                neck_cmd_deg = neck_actual;
-                neck_target_deg = neck_actual;
-                neck_vel_deg_s = 0.0f;
                 neck_key_dir = 0;
-                // 从实测保持力矩渐变到模型，积分只负责残差，避免重力项重复叠加。
-                support_blend = 1.f;
-                neck_integral = 0.f;
-                infantry_tunnel_log("预紧已卸除，回模式A（位置保持）");
-            }
-        }
-
-        // 反馈过期时撤掉超前位置和积分，到边界时只撤向外分量。保留重力与预紧。
-        if (neck_state == NeckState::Free || neck_state == NeckState::Approach) {
-            const float outward = encoder_at_max ? 1.f : encoder_at_min ? -1.f : 0.f;
-            if (stale || outward * (neck_cmd_deg - neck_actual) > 0.f)
-                neck_target_deg = neck_cmd_deg = neck_actual;
-            if (stale || outward * neck_integral > 0.f) neck_integral = 0.f;
-        }
+                neck_vel_deg_s = 0.f;
+                neck_ramp = {};
+                neck_cmd_deg = neck_target_deg = std::min(neck_actual, neck_max_deg);
+                infantry_tunnel_log("头部已稳定回平，允许下降");
+            }
+        }
+
+        // 位置异常或暂停时不继续积累指令，所有模式共用同一上限。
         const bool approaching = neck_state == NeckState::Approach;
-        const bool tracking = neck_state == NeckState::Free ||
-                              (approaching && neck_actual < contact_window_low_deg);
+        const bool holding = neck_state == NeckState::Hold;
+        const float outward = encoder_at_max ? 1.f : encoder_at_min ? -1.f : 0.f;
+        if (stale || outward * (neck_cmd_deg - neck_actual) > 0.f)
+            neck_target_deg = neck_cmd_deg = neck_actual;
+        neck_cmd_deg = std::min(neck_cmd_deg, neck_max_deg);
+        neck_target_deg = std::min(neck_target_deg, neck_max_deg);
+        if (stale || outward * neck_integral > 0.f) neck_integral = 0.f;
+        const bool tracking = !holding;
         if (const auto *reason = neck_guard.fault(now_s, approaching, tracking,
                 neck_cmd_deg - neck_actual, neck_vel_deg, neck_approach_timeout_s,
                 neck_stall_timeout_s)) {
@@ -1716,25 +1616,22 @@
         const float neck_rate = dynamic ? neck_plan_deg_s * kInfantryTunnelDeg2Rad : 0.f;
         const float neck_acc = dynamic && neck_rate != 0.f
             ? std::clamp(neck_ramp.accel, -700.f, 700.f) * kInfantryTunnelDeg2Rad : 0.f;
+        // 升降、末段与保持共用重力补偿和位置环，切换时不附加顶压力矩。
         InfantryTunnelPitch::MitCommand neck_out;
-        if (neck_state == NeckState::Hold || neck_state == NeckState::Release) {
-            const float trim = neck_state == NeckState::Hold ? neck_hold_trim_nm : 0.f;
-            neck_model_nm = gravity_hold_nm + preload_nm + trim;
-            neck_integral = 0.f;
-            neck_out = InfantryTunnelPitch::mit_command(0, neck_fb.data.velocity, neck_motor.kd_,
-                neck_model_nm, tune.neck_max_torque_nm, neck_integral, 0.f);
-        } else {
+        {
             const float err = (neck_cmd_deg - neck_actual) * kInfantryTunnelDeg2Rad;
             const float motion_rate = approaching ? approach_plan * kInfantryTunnelDeg2Rad : neck_rate;
             const float ff_weight = approaching ? approach_ff : 1.f;
             const float vel = tune.neck_vel_ff * motion_rate * ff_weight;
             const float gravity = tune.neck_gravity_scale * InfantryTunnelPitch::neck_gravity(neck_fb.data.position);
             const float inertia = std::clamp(tune.neck_accel_ff * neck_acc, -.65f, .65f);
-            neck_model_nm = gravity + support_blend * (gravity_hold_nm - gravity)
-                          + inertia + tune.neck_friction_ff * std::tanh(motion_rate / .16f) * ff_weight;
-            support_blend = std::max(0.f, support_blend - dt / .15f);
-            const float p = InfantryTunnelPitch::tracking_torque(tune.neck_pos_kp * err, motion_rate,
-                                                         neck_fb.data.velocity);
+            gravity_hold_nm = holding ? gravity : 0.f;
+            neck_model_nm = gravity + inertia + tune.neck_friction_ff * std::tanh(motion_rate / .16f) * ff_weight;
+            const float trim_max = std::max(0.f, tune.neck_hold_trim_max_nm);
+            neck_hold_trim_nm = holding ? std::clamp(tune.neck_hold_kp_nm_per_deg *
+                (neck_cmd_deg - neck_actual), -trim_max, trim_max) : 0.f;
+            const float p = holding ? neck_hold_trim_nm :
+                InfantryTunnelPitch::tracking_torque(tune.neck_pos_kp * err, motion_rate, neck_fb.data.velocity);
             const float damp = free_neck ? tune.neck_damp_nm_s_per_rad * (vel - neck_fb.data.velocity) : 0.f;
             const bool descending = dynamic && neck_key_dir < 0 && now_s - neck_key_time_s <= key_hold_s &&
                                     tune.neck_down_speed_deg_s > 0.f && !encoder_at_min && !encoder_at_max;
@@ -1743,15 +1640,9 @@
                 descending ? neck_plan_deg_s : 0.f, neck_vel_deg, dt);
             const bool low = neck_actual <= neck_min_deg;
             if (low) neck_integral = std::max(0.f, neck_integral);
-            // 标称顶位以外，即使接触信号短暂丢失也不恢复满力矩。只限力，不补到判据。
-            const bool probing = approaching && (neck_actual >= neck_max_deg ||
-                (neck_actual >= contact_window_low_deg && approach_plan == 0.f));
-            const float limit = probing ? std::min(tune.neck_max_torque_nm,
-                neck_baseline_torque + contact_torque_margin_nm + contact_cap_margin_nm)
-                : tune.neck_max_torque_nm;
-            const bool freeze_i = (low && err < 0.f) || (approaching && approach_plan == 0.f);
+            const bool freeze_i = stale || (low && err < 0.f) || (approaching && !level_ok);
             neck_out = InfantryTunnelPitch::mit_command(vel, neck_fb.data.velocity, neck_motor.kd_,
-                neck_model_nm + p + damp + bottom_trim, limit, neck_integral,
+                neck_model_nm + p + damp + bottom_trim, tune.neck_max_torque_nm, neck_integral,
                 freeze_i ? 0.f : tune.neck_ki * err * dt, low);
         }
 
@@ -1953,7 +1844,7 @@
             robot_set->infantry_tunnel_imu_roll_deg = iok ? roll_deg : 0.0f;
             robot_set->infantry_tunnel_imu_yaw_deg = iok ? imu_yaw_deg : 0.0f;
             robot_set->infantry_tunnel_gravity_hold_nm = gravity_hold_nm;
-            robot_set->infantry_tunnel_preload_nm = preload_nm;
+            robot_set->infantry_tunnel_preload_nm = 0.f;
             robot_set->infantry_tunnel_neck_hold_trim_nm = neck_hold_trim_nm;
             robot_set->infantry_tunnel_neck_frozen = neck_frozen;
             robot_set->infantry_tunnel_level_paused = level_paused;
@@ -2293,7 +2184,7 @@
                   << "," << infantry_tunnel_yaw_rel_deg()
                   << "," << yaw_target_deg << "," << yaw_cmd_deg << "," << yfb.data.torque
                   << "," << (pv ? pitch_deg : 0.0f)
-                  << "," << gravity_hold_nm << "," << preload_nm << "," << neck_hold_trim_nm
+                  << "," << gravity_hold_nm << "," << 0.f << "," << neck_hold_trim_nm
                   << "," << (friction_ready_snap ? 1 : 0)
                   << "," << yaw_world_deg << "," << yaw_world_target_deg
                   << "," << yaw_world_control << "," << yfb.data.velocity * kInfantryTunnelRad2Deg
--- a/tests/infantry_tunnel_pitch_test.cc
+++ b/tests/infantry_tunnel_pitch_test.cc
@@ -59,9 +59,9 @@
         assert(std::abs(g.head_plan_deg_s - head_speed) < .001f);
     }
 
-    void contact() {
+    void reach_top() {
         neck = Config::InfantryTunnel::neck_max_deg;
-        torque = 3.5f;
+        torque = 0.f;  // Position hold must not depend on contact torque.
         for (int i = 0; i < 60; ++i) step(S2_MIDDLE, 0);
         assert(g.armed && g.mode == 'B' && g.neck_state == Neck::Hold);
     }
@@ -178,7 +178,7 @@
     }
     {
         Rig r(neck_max_deg);
-        r.contact();
+        r.reach_top();
         const auto& target = r.g.pitch_target;
         r.step(S2_MIDDLE,0,660);
         const float before = target.deg;
@@ -208,7 +208,7 @@
 
     for (float dir : {-1.f, 1.f}) {
         Rig r(neck_max_deg);
-        r.contact();
+        r.reach_top();
         const float center = r.head;
         const auto& g = r.g;
         assert(g.head_motor.kd_ == head_motor_kd);
@@ -243,7 +243,7 @@
     }
     {
         Rig r(neck_max_deg);
-        r.contact();
+        r.reach_top();
         auto& g = r.g;
         r.step(S2_MIDDLE, -2);
         assert(std::abs(g.head_mit_vel_rad_s/rad + 2.f*head_imu_kp) < .01f);
@@ -261,7 +261,7 @@
         r.step(S2_MIDDLE, 0);
         assert(!g.pitch_target.suspended);
         for (int i = 0; i < 130; ++i) r.step(S2_DOWN, 8);
-        assert(g.neck_state == Neck::Hold && g.mode == 'A' && g.preload_nm > 0);
+        assert(g.neck_state == Neck::Hold && g.mode == 'A' && g.neck_cmd_deg == neck_max_deg);
         for (int i = 0; i < 30; ++i) r.step(S2_DOWN, 0);
         r.step(S2_DOWN, 0, 0, 12);
         for (int i = 0; i < 30; ++i) r.step(S2_DOWN, 0);
@@ -269,13 +269,6 @@
         r.step(S2_MIDDLE, 0);
         assert(g.mode == 'B' && g.neck_state == Neck::Hold);
         for (int i = 0; i < 55; ++i) r.step(S2_DOWN, 0);
-        assert(g.neck_state == Neck::Release);
-        r.step(S2_DOWN, 4);
-        assert(g.neck_state == Neck::Hold);
-        for (int i = 0; i < 55; ++i) r.step(S2_DOWN, 0);
-        r.step(S2_MIDDLE, 0);
-        assert(g.neck_state == Neck::Hold && g.mode == 'B');
-        for (int i = 0; i < 150; ++i) r.step(S2_DOWN, 0);
         assert(g.armed && g.neck_state == Neck::Free && g.neck_cmd_deg < r.neck);
         for (int i = 0; i < 350; ++i) {
             r.head += g.neck_cmd_deg - r.neck;
@@ -287,18 +280,18 @@
     }
     {
         Rig r(neck_max_deg);
-        r.contact();
+        r.reach_top();
         // Individually both angles fall within the level tolerance, but they disagree.
         for (int i = 0; i < 80; ++i) r.step(S2_DOWN, -2, 0, 0, 4);
         assert(r.g.neck_state == Neck::Hold && r.g.pitch_target.suspended);
-        for (int i = 0; i < 45; ++i) r.step(S2_DOWN, 0);
-        assert(r.g.neck_state == Neck::Release);
+        for (int i = 0; i < 30; ++i) r.step(S2_DOWN, 0);
+        assert(r.g.neck_state == Neck::Hold);
         for (int i = 0; i < 110; ++i) r.step(S2_DOWN, 0, 0, 12);
         assert(r.g.neck_state == Neck::Hold);
     }
     {
         Rig r(neck_max_deg);
-        r.contact();
+        r.reach_top();
         const float initial_head = r.head;
         // Ideal encoder response to a base tilt, then a constant stick request.
         for (int i = 0; i < 750; ++i) {
@@ -438,10 +431,9 @@
         r.neck_speed = 11.f;
         r.torque = 2.36f;
         r.step(S2_MIDDLE,0);
-        assert(g.neck_baseline_valid && g.neck_baseline_torque == r.torque);
         assert(g.neck_cmd_deg > neck_slow_zone_deg && g.neck_plan_deg_s <= neck_approach_deg_s);
         r.step(S2_UP,0);
-        assert(g.neck_state == Neck::Free && !g.neck_baseline_valid && !g.neck_mit_vel_rad_s);
+        assert(g.neck_state == Neck::Free && !g.neck_mit_vel_rad_s);
     }
     {
         // 正常衔接保持速度前馈，接近顶位时渐退。姿态暂停不积分，恢复时从低速起步。
@@ -474,9 +466,9 @@
             prev = g.neck_mit_vel_rad_s;
             if(r.neck >= neck_max_deg) break;
         }
-        assert(r.neck >= neck_max_deg && !g.neck_mit_vel_rad_s && g.neck_plan_deg_s == neck_probe_deg_s);
+        assert(r.neck >= neck_max_deg && !g.neck_mit_vel_rad_s && g.neck_plan_deg_s == 0.f);
         r.step(S2_DOWN,0);
-        assert(g.neck_state == Neck::Free && g.contact_since_s < 0.);
+        assert(g.neck_state == Neck::Free && g.neck_guard.top.start < 0.);
     }
     {
         // 17:43 日志中接近起点颈速约 13°/s，头部 MIT 速度原先会从 11.6 突降到零。
@@ -498,79 +490,36 @@
         assert(g.level_paused && g.head_mit_vel_rad_s<=0.f && !g.neck_mit_vel_rad_s);
     }
     {
-        // 实测或指令任一先到最后 1° 都要减速，标称顶位处不再给 MIT 速度。
-        for (bool ahead : {false, true}) {
-            for (float room : {1.5f, 1.f, .5f, 0.f}) {
-                const float leading = neck_max_deg - room;
-                Rig r(leading - (ahead ? .25f : 0.f));
-                auto& g = r.g;
-                g.neck_state = Neck::Approach;
-                g.neck_plan_deg_s = 18.f;
-                g.neck_cmd_deg = leading - (ahead ? 0.f : .25f);
-                r.neck_speed = 12.f;
-                r.step(S2_MIDDLE,0);
-                const float expected = room >= 1.f ? 18.f : (room == .5f ? 14.25f : 10.5f);
-                assert(g.neck_state == Neck::Approach && std::abs(g.neck_plan_deg_s-expected)<.001f);
-                if (room == 0.f) assert(!g.neck_mit_vel_rad_s);
-                else assert(g.neck_mit_vel_rad_s > 0.f && g.neck_mit_vel_rad_s < expected*rad);
-                g.robot_set->infantry_tunnel_tune.neck_speed_deg_s = 7.f;
-                r.step(S2_MIDDLE,0);
-                assert(g.neck_plan_deg_s == 7.f);
-            }
-        }
-    }
-    {
-        // 日志中 −67.88° 仅停约 40 ms，又以 4.6°/s 继续上行。
-        Rig r(neck_max_deg + .83f);
-        auto& g = r.g;
-        r.torque = 3.1f;
-        for(int i=0;i<9;++i) r.step(S2_MIDDLE,0);
-        assert(g.neck_state == Neck::Approach && g.contact_since_s >= 0.);
-        assert(!g.neck_mit_vel_rad_s && !g.neck_plan_deg_s);
-        const float pos = g.neck_cmd_deg;
-        r.neck_speed = 4.6f;
-        r.step(S2_MIDDLE,0);
-        assert(g.contact_since_s < 0. && g.neck_cmd_deg > pos);
+        // A torque spike away from the setpoint must not produce a false arrival.
+        Rig r(neck_max_deg - 1.2f);
+        auto& g = r.g;
+        r.torque = 4.8f;
+        for (int i=0; i<120; ++i) {
+            r.step(S2_MIDDLE, 0);
+            assert(g.armed && g.neck_state == Neck::Approach);
+            assert(g.neck_cmd_deg <= neck_max_deg && g.neck_target_deg <= neck_max_deg);
+        }
+        assert(g.neck_cmd_deg == neck_max_deg && !g.neck_plan_deg_s && !g.neck_mit_vel_rad_s);
+        r.torque = 0.f;
+        r.neck = neck_max_deg;
+        for(int i=0;i<45;++i) r.step(S2_MIDDLE,0);
+        r.neck_speed = 2.f;
+        r.step(S2_MIDDLE,0);
+        assert(g.neck_guard.top.start < 0.);
         r.neck_speed = 0.f;
-        r.neck = neck_max_deg + 1.62f;
-        g.neck_cmd_deg = r.neck + 3.f;
-        g.neck_integral = 1.5f;
-        const float frozen = g.neck_cmd_deg;
-        const float cap = neck_default_gravity_nm + contact_torque_margin_nm + contact_cap_margin_nm;
-        for(int interruption=0;interruption<3;++interruption) {
-            r.torque = 4.9f;
-            for(int i=0;i<50;++i) {
-                r.step(S2_MIDDLE,0);
-                assert(g.neck_state == Neck::Approach && g.contact_since_s >= 0.);
-                assert(g.neck_cmd_deg == frozen && g.neck_integral == 1.5f);
-                assert(!g.neck_mit_vel_rad_s && !g.neck_plan_deg_s && g.neck_tff_log <= cap);
-            }
-            if(interruption == 0) r.step(S2_MIDDLE,4.f);
-            if(interruption == 1) {
-                r.torque = neck_default_gravity_nm + contact_torque_margin_nm;
-                r.step(S2_MIDDLE,0);
-            }
-            if(interruption == 2) break;
-            assert(g.contact_since_s < 0. && g.neck_tff_log <= cap);
-            g.neck_cmd_deg = frozen;
-        }
-        const double since = g.contact_since_s;
-        for(int i=0; i<2; ++i) r.step(S2_MIDDLE,0);
-        assert(g.now_s - since >= contact_confirm_s && g.neck_state == Neck::Hold && g.mode == 'B');
-        assert(!g.neck_integral && !g.neck_mit_vel_rad_s);
-    }
-    {
-        // A delayed tick cannot complete a contact based on missing samples or raise the torque limit.
-        Rig r(neck_max_deg);
-        r.torque = 3.4f;
-        r.g.neck_integral = 2.f;
-        r.g.robot_set->infantry_tunnel_tune.neck_max_torque_nm = 2.7f;
-        for(int i=0; i<48; ++i) r.step(S2_MIDDLE,0);
-        assert(r.g.contact_since_s >= 0. && r.g.neck_tff_log <= 2.7f);
-        r.g.now_s += .030;
-        r.g.infantry_tunnel_demo_tick(.030f);
-        assert(r.g.neck_state == Neck::Approach && r.g.contact_since_s < 0.);
-        assert(!r.g.neck_plan_deg_s && !r.g.neck_mit_vel_rad_s && r.g.neck_tff_log <= 2.7f);
+        for(int i=0;i<45;++i) r.step(S2_MIDDLE,0);
+        r.step(S2_MIDDLE,0,0,0,0,S1_MIDDLE,.02f);
+        assert(g.neck_state == Neck::Approach && g.neck_guard.top.start < 0.);
+        for(int i=0;i<55;++i) r.step(S2_MIDDLE,0);
+        assert(g.neck_state == Neck::Hold && g.mode=='B');
+        g.infantry_tunnel_publish_telemetry();
+        assert(!g.robot_set->infantry_tunnel_preload_nm);
+        r.neck = neck_max_deg + .8f;
+        r.step(S2_MIDDLE,0);
+        assert(g.neck_hold_trim_nm < 0.f && g.neck_cmd_deg == neck_max_deg);
+        r.neck = neck_high_trip_deg + .01f;
+        r.step(S2_MIDDLE,0);
+        assert(!g.armed && g.rearm.blocked);
     }
     {
         Rig r(neck_max_deg - 1.3f);
@@ -582,7 +531,7 @@
     }
     {
         Rig r(neck_max_deg);
-        r.contact();
+        r.reach_top();
         auto& g = r.g;
         assert(!g.neck_mit_vel_rad_s);
         const float base = g.gravity_hold_nm;
@@ -624,7 +573,7 @@
     }
     for (float dir : {-1.f,1.f}) {
         Rig r(neck_max_deg);
-        r.contact();
+        r.reach_top();
         const auto& g = r.g;
         const auto& target = g.pitch_target;
         r.step(S2_MIDDLE,0.f,dir*660.f);
@@ -657,7 +606,7 @@
     }
     for (float dir : {-1.f,1.f}) {
         Rig r(neck_max_deg);
-        r.contact();
+        r.reach_top();
         auto& g = r.g;
         auto& target = g.pitch_target;
         auto& tune = g.robot_set->infantry_tunnel_tune;
@@ -725,7 +674,7 @@
     }
     for (int scenario=0; scenario<6; ++scenario) {
         Rig r(neck_max_deg);
-        r.contact();
+        r.reach_top();
         auto& g = r.g;
         for (int j=0;j<50;++j) r.step(S2_MIDDLE,-2.f);
         assert(g.pitch_target.integral_deg_s>0.f);
@@ -743,7 +692,7 @@
         // Give only one guard a short stopping distance. It must limit both
         // target advance and the resulting motor request in the same tick.
         Rig r(neck_max_deg);
-        r.contact();
+        r.reach_top();
         constexpr float room=1.5f;
         const float angle = use_encoder ? 0.f : dir*(imu_pitch_max_deg-room);
         if (use_encoder) r.head-=dir*(encoder_rel_limit_deg-encoder_rel_margin_deg-room);
@@ -760,7 +709,7 @@
     for (float dir : {-1.f,1.f}) for (bool firing : {true,false}) {
         // Check both the switch and the post-fire filtering interval.
         Rig r(neck_max_deg);
-        r.contact();
+        r.reach_top();
         r.g.fire_quiet_s=firing ? 0.f : .5f;
         float peak=0.f;
         for (int i=0;i<25;++i) {
@@ -811,7 +760,7 @@
     }
     {
         Rig r(neck_max_deg);
-        r.contact();
+        r.reach_top();
         auto& g = r.g;
         auto& tune = g.robot_set->infantry_tunnel_tune;
         tune.head_jog_speed_deg_s = 40.f;
@@ -832,7 +781,7 @@
     for (float sign : {-1.f,1.f}) {
         // 已有一拍向外纠偏；编码器到界后必须立即撤掉主动向外指令。
         Rig r(neck_max_deg);
-        r.contact();
+        r.reach_top();
         auto& g = r.g;
         const float center = r.neck + encoder_rel_zero_deg;
         r.step(S2_MIDDLE,-sign * 2.f);
@@ -850,7 +799,7 @@
     }
     for (float sign : {-1.f,1.f}) {
         Rig r(neck_max_deg);
-        r.contact();
+        r.reach_top();
         auto& g = r.g;
         const float center = encoder_rel_zero_deg + r.neck;
         // 回中状态下 IMU 持续偏低或偏高，编码器限位须单独起效。
@@ -863,7 +812,7 @@
         assert(sign * (center - r.head) > encoder_rel_limit_deg - 1.f);
         assert(std::abs(g.head_mit_vel_rad_s) < .001f);
     }
-    // Yaw homing follows neck contact. Exercise the actual gate without enabling any motor.
+    // Yaw homing follows neck position settling. Exercise the actual gate without enabling any motor.
     for (float sign : {-1.f, 1.f}) {
         Rig r(neck_max_deg);
         auto& g = r.g;
--- a/tests/infantry_tunnel_pitch_dynamics.cc
+++ b/tests/infantry_tunnel_pitch_dynamics.cc
@@ -48,8 +48,7 @@
     Load L;
     double n=low, h=head_at_top+low-top;  // degrees
     double nv=0,hv=0,nt=0,ht=0,raw=0;     // rad/s, N m and degrees
-    double impact_v=-1, drop=0;           // first upper-stop speed (deg/s), then largest retreat (deg)
-    double stop=top;                      // shift only the physical stop, keep encoder offsets
+    double peak_n=low;  // No mechanical stop in this model.
     double drag_nm=0, drag_center=0;
     double head_bias_nm=0;
     double tick_lo=0, tick_hi=0; // include excursions between feedback samples
@@ -109,14 +108,7 @@
             hv += ds*(L.nJ*th-L.coupling*tn)/det;
             n+=nv*ds/rad;
             h+=hv*ds/rad;
-            if(n>=stop && nv>0) {
-                // Inelastic upper stop. Do not clamp bottom: measure overshoot.
-                if(impact_v<0) impact_v=nv/rad;
-                n=stop;
-                hv += L.coupling*nv/L.hJ;
-                nv=0;
-            }
-            if(impact_v>=0) drop=std::max(drop,stop-n);
+            peak_n=std::max(peak_n,n);
             tick_lo=std::min(tick_lo,pitch());
             tick_hi=std::max(tick_hi,pitch());
             raw += (pitch()-raw)*(ds/(ds+L.raw_tau));
@@ -128,8 +120,7 @@
     bool run(const char *name,int sw,double timeout,Done done) {
         phase=name;
         const double start=g.now_s, n0=n;
-        impact_v=-1;
-        drop=0;
+        peak_n=n;
         double approach_s=0,approach_sat_s=0,confirm_peak=-1;
         double up_min=1e3,up_rebound=0,head_min=1e3,head_drop=0,down_min=1e3,rebound=0;
         double min_n=n,max_v=0,min_v=0,max_p=0,max_gap=0,approach_v=-1,at_low=0,sat=0;
@@ -156,7 +147,7 @@
                 approach_s+=dt;
                 const double tff=std::abs(g.neck_tff_log);
                 if(tff>=4.99) approach_sat_s+=dt;
-                if(g.contact_since_s>=0) confirm_peak=std::max(confirm_peak,tff);
+                if(g.neck_guard.top.start>=0) confirm_peak=std::max(confirm_peak,tff);
             }
             if(g.level_paused && !prev && g.neck_state!=State::Hold) ++pauses;
             if(n<=low && prev_n>low) at_low=std::max(at_low,-nv/rad);
@@ -172,8 +163,8 @@
             L.name,name,!g.armed?"LOCK":reached?"done":"TIMEOUT",g.now_s-start,n0,n,min_n,min_v,max_v,
             approach_v,at_low,max_p,max_gap,pauses,sat);
         if(sw==S2_MIDDLE)
-            std::printf(" impact_deg_s=%.2f approach_s=%.3f approach_sat_s=%.3f confirm_peak_nm=%.3f drop_deg=%.4f",
-                impact_v,approach_s,approach_sat_s,confirm_peak,drop);
+            std::printf(" upper_peak=%.3f approach_s=%.3f approach_sat_s=%.3f confirm_peak_nm=%.3f",
+                peak_n,approach_s,approach_sat_s,confirm_peak);
         if(sw==S2_MIDDLE)
             std::printf(" neck_min=%.2f head_min=%.2f head_ref_drop=%.2f up_rebound=%.2f",
                         up_min,head_min,head_drop,up_rebound);
@@ -183,36 +174,33 @@
         const double peak_limit = legacy ? 100. : 160.;
         if (min_n < low - .001 || pauses != 0 || max_v > peak_limit || min_v < -peak_limit ||
             max_p > 3. || approach_v > 18.) return false;
-        if (sw==S2_MIDDLE && (impact_v<=0. || impact_v>13. || approach_s>.88 ||
-            approach_sat_s>0. || confirm_peak<=0. || confirm_peak>3.5 || drop>.05)) return false;
+        if (sw==S2_MIDDLE && (peak_n >= Config::InfantryTunnel::neck_high_trip_deg ||
+            std::abs(n-top)>Config::InfantryTunnel::neck_top_tol_deg || approach_s>Config::InfantryTunnel::neck_approach_timeout_s ||
+            approach_sat_s>0. || confirm_peak<=0. || confirm_peak>Config::InfantryTunnel::neck_max_torque_nm)) return false;
         if(sw==S2_MIDDLE && (up_min<4. || head_min<4. || head_drop>2. || up_min==1e3)) return false;
         if(!legacy && sw==S2_MIDDLE && (up_min<10. || head_min<10. ||
             up_rebound > (n0<-130. ? 6. : 9.))) return false;
         if(sw==S2_DOWN && n<low+1. && (down_min<3. || rebound>1. || down_min==1e3)) return false;
         return reached && g.armed;
     }
-    bool raise_to_stop(double angle) {
-        using namespace Config::InfantryTunnel;
-        stop=angle;
-        double at80=-1, contact=-1;
-        bool sampled=false;
-        for(int j=0; j<600 && g.armed && g.neck_state!=State::Hold; ++j) {
-            const double pos=n, speed=nv/rad;
-            const auto state=g.neck_state;
-            if(pos>=top-11.29 && at80<0) at80=g.now_s;
+    bool software_top(double initial) {
+        n=initial;
+        h=head_at_top+n-top;
+        g.neck_cmd_deg=g.neck_target_deg=n;
+        nt=nload(); ht=hload();
+        double reached=-1;
+        for(int i=0;i<1600 && g.armed;++i) {
             tick(S2_MIDDLE);
-            // Only a baseline acquired before the contact window counts, never the fallback.
-            if(pos<contact_window_low_deg && g.neck_baseline_valid) sampled=true;
-            if(state==State::Free && g.neck_state==State::Approach &&
-               std::abs(speed)>neck_approach_entry_deg_s) return false;
-            if(g.level_paused || std::abs(pitch())>3.) return false;
-            if(impact_v>=0 && contact<0) contact=g.now_s;
-        }
-        std::printf("%s stop=%.2f fromRef=%.3f toB=%.3f impact=%.2f sampled=%d\n",
-                    L.name,stop,contact-at80,g.now_s-at80,impact_v,int(sampled));
-        return g.armed && g.neck_state==State::Hold && g.mode=='B' && sampled &&
-               at80>0 && contact>at80 && impact_v>0 && impact_v<=13. && drop<=.05 &&
-               g.now_s-contact>=contact_confirm_s && contact-at80<=.680 && g.now_s-at80<=1.;
+            if(g.neck_cmd_deg>top+.001 || peak_n>=Config::InfantryTunnel::neck_high_trip_deg) return false;
+            if (g.neck_state==State::Hold) {
+                if (reached<0) reached=g.now_s;
+                if (g.now_s-reached>=2.) break;
+            }
+        }
+        std::printf("%s no-stop start=%.2f peak=%.3f end=%.3f B=%.3f armed=%d\n",
+                    L.name,initial,peak_n,n,reached,int(g.armed));
+        return g.armed && g.neck_state==State::Hold && g.mode=='B' && reached>0 &&
+               g.now_s-reached>=2. && std::abs(n-top)<=Config::InfantryTunnel::neck_top_tol_deg;
     }
     bool lower_with_drag(double center, double torque) {
         for(int j=0; j<1200 && g.armed && g.neck_state!=State::Hold; ++j) tick(S2_MIDDLE);
@@ -233,10 +221,10 @@
     void start_hold() {
         n=top;
         h=head_at_top;
-        g.neck_cmd_deg=g.contact_angle_deg=n;
+        g.neck_cmd_deg=g.neck_target_deg=n;
         g.gravity_hold_nm=nt=nload();
         ht=hload();
-        g.preload_nm=Config::InfantryTunnel::preload_torque_nm;
+        g.neck_integral=nt-Gimbal::InfantryTunnelPitch::neck_gravity(n*rad);
         g.mode='B';
         g.neck_state=State::Hold;
     }
@@ -341,7 +329,7 @@
         return g.armed && dir*g.pitch_target.deg>13.99f && peak<=imu_pitch_max_deg;
     }
     bool encoder_limit(float stuck_pitch_deg) {
-        // At upper preload with a centered stick, both IMU angles report a fixed value.
+        // At software hold with a centered stick, both IMU angles report a fixed value.
         start_hold();
         double peak=0;
         for (int j=0; j<1400 && g.armed; ++j) {
@@ -386,7 +374,7 @@
         std::printf("%s reversal travel %.2f deg\n",L.name,before-min_after);
         // 旧档和新档换向开始时实速分别约为 85 和 120°/s。
         if(before - min_after > (legacy ? 5. : 5.5))return false;
-        // Under upper preload, check both signs of a manual pitch request.
+        // Under software hold, check both signs of a manual pitch request.
         double peak=0;
         phase="jog";
         for(float input:{660.f,0.f,-660.f,0.f})
@@ -436,10 +424,9 @@
                 if (lagged) std::printf("lagged ");
                 if(!manual.manual_motion(dir,motion))ok=false;
             }
-        // Measured upper stop and the same range of simulated contact offsets.
-        for(double angle:{top,top+.71,top+.91,top+1.41}) {
+        for(double initial:{low,top-3.,top,top+1.}) {
             Rig rise(l,nullptr);
-            if(!rise.raise_to_stop(angle))ok=false;
+            if(!rise.software_top(initial))ok=false;
         }
         for(double at:{low+1.44,low+1.2}) for(double drag:{.10,.20,.30}) {
             Rig friction(l,nullptr);
--- a/tests/yaw_cascade_can_test.cc
+++ b/tests/yaw_cascade_can_test.cc
@@ -67,7 +67,7 @@
     g.pitch_filt_valid = g.yaw_world_valid = true;
     g.mode = 'B';
     g.neck_state = G::NeckState::Hold;
-    g.contact_angle_deg = g.neck_cmd_deg = -67.3f;
+    g.neck_cmd_deg = neck_max_deg;
     g.yaw_world_deg = 179;
     assert(g.csv_log.open("build/cascade_checks/feedback_test.csv"));
     g.yaw_motor.enable();
@@ -81,8 +81,8 @@
             motor.unpack(f);
             motor.data_ = {deg * rad, 0, 0};
         };
-        feedback(g.neck_motor, g.contact_angle_deg);
-        feedback(g.head_motor, g.contact_angle_deg + encoder_rel_zero_deg);
+        feedback(g.neck_motor, neck_max_deg);
+        feedback(g.head_motor, neck_max_deg + encoder_rel_zero_deg);
         feedback(g.yaw_motor, encoder);
         auto &rc = rs.infantry_tunnel_rc;
         rc.s1 = S1_MIDDLE;
```

</details>

<details>
<summary>GKD_Control_yaw_simple · 7 个文件</summary>

```diff
--- a/include/configs/config_infantry_tunnel.hpp
+++ b/include/configs/config_infantry_tunnel.hpp
@@ -64,7 +64,7 @@
         inline constexpr float imu_pitch_min_deg = -15.0f;
         inline constexpr float imu_pitch_max_deg = 15.0f;
         inline constexpr float pitch_level_tol_deg = 3.0f;
-        inline constexpr float pitch_settle_s = 0.20f;  // 持续回平后才卸预紧
+        inline constexpr float pitch_settle_s = 0.20f;  // 持续回平后才允许下降
         inline constexpr float pitch_margin_deg = 1.0f; // 手动目标留出动态制动余量
         inline constexpr float neck_approach_timeout_s = 4.0f;
         inline constexpr float neck_stall_timeout_s = 0.8f;
@@ -111,24 +111,17 @@
         inline constexpr float neck_low_trip_deg = neck_lower_stop_deg + 0.25f; // 正常行程内越界保护，启动恢复除外
         static_assert(neck_lower_stop_deg < neck_low_trip_deg && neck_low_trip_deg < neck_min_deg &&
                       neck_min_deg < neck_slow_zone_deg);
-        inline constexpr float contact_window_low_deg = neck_max_deg - 4.0f;
-        inline constexpr float contact_window_high_deg = neck_max_deg + 3.0f;
-        inline constexpr float neck_approach_target_deg = neck_max_deg + 20.0f;
+        // ID2 无上端挡块。规划止于标定位置，独立保留原上越界保护线。
+        inline constexpr float neck_high_trip_deg = neck_max_deg + 3.0f;
+        inline constexpr float neck_top_tol_deg = 0.6f;
+        inline constexpr float neck_top_vel_deg_s = 1.5f;
+        inline constexpr float neck_top_settle_s = 0.25f;
         inline constexpr float neck_recovery_deg_s = 12.0f;  // 下限外恢复
         inline constexpr float neck_approach_entry_deg_s = 18.0f; // 实测入段门槛
         // 自由上行末速与接近段上限一致。实测入段门槛独立检查。
         inline constexpr float neck_approach_deg_s = 18.0f;
-        inline constexpr float neck_probe_zone_deg = 1.0f;  // 标称顶位前的末次减速距离
-        inline constexpr float neck_probe_deg_s = 10.5f;    // 探触时的位置指令推进速度
-        static_assert(neck_probe_deg_s > 0.f && neck_probe_deg_s <= neck_approach_deg_s &&
-                      neck_approach_deg_s <= neck_approach_entry_deg_s &&
-                      neck_probe_zone_deg > 0.f && neck_probe_zone_deg <= neck_max_deg - neck_slow_zone_deg);
-        inline constexpr float contact_cap_margin_nm = 0.25f; // 顶位探触与确认限力，留出反馈余量
-        inline constexpr float contact_vel_deg_s = 1.5f;
-        inline constexpr float contact_torque_margin_nm = 0.5f;
-        inline constexpr float contact_confirm_s = 0.25f;
-        inline constexpr float preload_torque_nm = 0.5f;
-        inline constexpr float release_time_s = 0.5f;
+        static_assert(neck_approach_deg_s > 0.f && neck_approach_deg_s <= neck_approach_entry_deg_s);
+        static_assert(neck_top_tol_deg > 0.f && neck_max_deg + neck_top_tol_deg < neck_high_trip_deg);
         inline constexpr float hold_drift_limit_deg = 4.0f;
         inline constexpr float neck_max_torque_nm = 5.0f;
         inline constexpr float head_max_torque_nm = 5.0f;
--- a/include/gimbal/gimbal_temp.hpp
+++ b/include/gimbal/gimbal_temp.hpp
@@ -48,7 +48,7 @@
         Shoot::Shoot shoot;
 
         enum class InfantryTunnelState { Locked, Drive, Hold };
-        enum class NeckState { Free, Approach, Hold, Release };
+        enum class NeckState { Free, Approach, Hold };
         enum class HomingStep { Idle, Raise, YawZero };
 
         InfantryTunnelState infantry_tunnel_state = InfantryTunnelState::Locked;
@@ -106,7 +106,6 @@
         float neck_mit_vel_rad_s = 0.f, head_mit_vel_rad_s = 0.f;
         float neck_tau_est_nm = 0.f, head_tau_est_nm = 0.f;
         float neck_model_nm = 0.f, head_model_nm = 0.f;
-        float support_blend = 0.f;
         int last_neck_dir = 0;
         bool neck_reversing = false;
         InfantryTunnelPitch::Dwell approach_wait;
@@ -114,17 +113,8 @@
         int neck_key_dir = 0;
         double neck_key_time_s = -1e9;
         float neck_integral = 0.f;
-        float neck_baseline_torque = 0.f;
-        bool neck_baseline_valid = false;
-        float neck_last_gravity_nm = 0.f;   // 最近一次在接近区（未接触）测得的有效重力基准
-        bool neck_last_gravity_valid = false;
-        float neck_hold_trim_nm = 0.f;      // Hold 有界位置修正力矩（不累积）
-        double contact_since_s = -1.0;
-        float contact_angle_deg = 0.f;
+        float neck_hold_trim_nm = 0.f;
         float gravity_hold_nm = 0.f;
-        float preload_nm = 0.f;
-        double release_start_s = 0.0;
-        float release_from_preload = 0.f;
 
         float pitch_request_deg_s = 0.f;
         bool pitch_slow = false;
--- a/include/gimbal/infantry_tunnel_pitch.hpp
+++ b/include/gimbal/infantry_tunnel_pitch.hpp
@@ -161,12 +161,12 @@
 };
 
 struct NeckGuard {
-    Dwell stall, approach, level;
+    Dwell stall, approach, level, top;
 
     const char *fault(double now, bool approaching, bool tracking, float error,
                       float speed, float approach_timeout, float stall_timeout) {
         if (approach.elapsed(approaching, now, approach_timeout))
-            return "颈部接近限位超时，未确认接触";
+            return "颈部软件顶位到位超时，角度或速度未稳定";
         if (stall.elapsed(tracking && std::abs(error) >= 4.0f && std::abs(speed) < 2.0f,
                           now, stall_timeout))
             return "颈部跟踪误差过大且持续低速，疑似堵转";
--- a/src/gimbal/gimbal_temp.cc
+++ b/src/gimbal/gimbal_temp.cc
@@ -932,17 +932,14 @@
         neck_plan_deg_s = head_plan_deg_s = 0.f;
         neck_mit_vel_rad_s = head_mit_vel_rad_s = 0.f;
         neck_tau_est_nm = head_tau_est_nm = 0.f;
-        neck_model_nm = head_model_nm = support_blend = 0.f;
+        neck_model_nm = head_model_nm = 0.f;
         last_neck_dir = 0;
         neck_reversing = false;
         approach_wait = {};
         neck_key_dir = 0;
         neck_vel_deg_s = 0.0f;
         neck_integral = 0.0f;
-        neck_baseline_valid = false;
-        contact_since_s = -1.0;
         gravity_hold_nm = 0.0f;
-        preload_nm = 0.0f;
         neck_hold_trim_nm = 0.0f;
         level_paused = false;
         neck_frozen = false;
@@ -1013,6 +1010,10 @@
         }
         const float neck_now = infantry_tunnel_neck_deg();
         const float yaw_rel_now = infantry_tunnel_yaw_rel_deg();
+        if (!std::isfinite(neck_now) || neck_now >= neck_high_trip_deg) {
+            infantry_tunnel_log("使能失败：颈角 %+.3f° 无效或达到上方保护线 %+.3f°", neck_now, neck_high_trip_deg);
+            return false;
+        }
         if (neck_now < neck_min_deg || neck_now > neck_max_deg) {
             infantry_tunnel_log("警告：颈部当前 %+.2f° 不在软限位 [%+.2f, %+.2f] 内，先保持当前位置",
                       neck_now, neck_min_deg, neck_max_deg);
@@ -1028,10 +1029,7 @@
         static_lp_valid = false;
         mode = 'A';
         neck_state = NeckState::Free;
-        neck_baseline_valid = false;
-        contact_since_s = -1.0;
         gravity_hold_nm = 0.0f;
-        preload_nm = 0.0f;
         neck_hold_trim_nm = 0.0f;
         level_paused = false;
         neck_integral = 0.0f;
@@ -1048,7 +1046,7 @@
         neck_plan_deg_s = head_plan_deg_s = 0.f;
         neck_mit_vel_rad_s = head_mit_vel_rad_s = 0.f;
         neck_tau_est_nm = head_tau_est_nm = 0.f;
-        neck_model_nm = head_model_nm = support_blend = 0.f;
+        neck_model_nm = head_model_nm = 0.f;
         last_neck_dir = 0;
         neck_reversing = false;
         approach_wait = {};
@@ -1068,7 +1066,7 @@
         head_motor.enable();
         yaw_motor.enable();
         enable_deadline_s = now_s + enable_timeout_s;
-        infantry_tunnel_log("整机就绪：已使能，开始自动归位（先抬颈部到顶位预紧，再转 yaw 到零点；"
+        infantry_tunnel_log("整机就绪：已使能，开始自动归位（先抬颈部到软件顶位，再转 yaw 到零点；"
                   "当前 yaw 相对角 %+.3f°，世界 yaw %+.3f°）",
                   yaw_rel_now, yaw_world_deg);
         return true;
@@ -1094,7 +1092,7 @@
                 homing_step = HomingStep::YawZero;
                 yaw_home_start_s = now_s;
                 yaw_settled_s = -1;
-                infantry_tunnel_log("归位①完成：颈部到顶并预紧保持，开始旋转 yaw 到零点");
+                infantry_tunnel_log("归位①完成：颈部软件顶位已稳定，开始旋转 yaw 到零点");
             } else {
                 neck_key_dir = 0;
             }
@@ -1148,19 +1146,13 @@
             infantry_tunnel_homing_step(dt);
             return;
         }
-        // 卸预紧期间撤销下降时仍在顶位，直接恢复保持，禁止再进入下降段。
-        if (neck_state == NeckState::Release && (s1 == S1_UP || s2 != S2_DOWN)) {
-            neck_state = NeckState::Hold;
-            preload_nm = preload_torque_nm;
-            mode = 'B';
-        }
         // S1 高=射击时脖子冻结；S2 高=暂不处理也冻结当前姿势
         if (s1 == S1_UP || s2 == S2_UP) {
-            // 回平期间取消下降，仍保持顶位预紧。
+            // 回平期间取消下降，仍保持软件顶位。
             if (neck_state == NeckState::Hold) mode = 'B';
             if (neck_state == NeckState::Approach) {
                 neck_state = NeckState::Free;
-                contact_since_s = -1.0;
+                neck_guard.top = {};
                 neck_cmd_deg = std::max(neck_min_deg, infantry_tunnel_neck_deg());
                 neck_target_deg = neck_cmd_deg;
                 neck_key_dir = 0;
@@ -1189,8 +1181,7 @@
                     if (neck_state == NeckState::Free) {
                         neck_key_dir = 1;
                         neck_key_time_s = now_s;
-                    } else if (neck_state == NeckState::Approach ||
-                               neck_state == NeckState::Release) {
+                    } else if (neck_state == NeckState::Approach) {
                         neck_key_dir = 0;
                     }
                 } else {
@@ -1200,9 +1191,9 @@
                 if (mode == 'B' || neck_state == NeckState::Hold ||
                     neck_state == NeckState::Approach) {
                     if (neck_state == NeckState::Hold) {
-                        // A + Hold 表示先回平，保留原预紧和漂移保护，允许撤销下降请求。
+                        // A + Hold 表示先回平，保持顶位和漂移保护，允许撤销下降请求。
                         if (mode == 'B') {
-                            infantry_tunnel_log("准备下降：保持预紧，等待头部回平");
+                            infantry_tunnel_log("准备下降：保持软件顶位，等待头部回平");
                             pitch_target = {};
                             pitch_target_delta_pending = 0.f;
                             mode = 'A';
@@ -1212,7 +1203,7 @@
                         neck_vel_deg_s = 0.0f;
                     } else if (neck_state == NeckState::Approach) {
                         neck_state = NeckState::Free;
-                        contact_since_s = -1.0;
+                        neck_guard.top = {};
                         neck_cmd_deg = std::max(neck_min_deg, infantry_tunnel_neck_deg());
                         neck_target_deg = neck_cmd_deg;
                         neck_key_dir = 0;
@@ -1228,8 +1219,6 @@
                         neck_key_dir = 0;
                         neck_vel_deg_s = 0.0f;
                     }
-                } else if (neck_state == NeckState::Release) {
-                    neck_key_dir = 0;
                 }
             }
         }
@@ -1386,6 +1375,10 @@
         const float neck_actual = neck_fb.data.position * kInfantryTunnelRad2Deg;
         const float neck_vel_deg = neck_fb.data.velocity * kInfantryTunnelRad2Deg;
         const float head_now = head_fb.data.position * kInfantryTunnelRad2Deg;
+        if (neck_actual >= neck_high_trip_deg) {
+            infantry_tunnel_lock("颈部实际角度达到上方保护线");
+            return;
+        }
         if (neck_actual >= neck_min_deg) neck_recovering = false;
         if (!neck_recovering && neck_actual <= neck_low_trip_deg) {
             infantry_tunnel_lock("颈部实际角度越过下方保护线");
@@ -1529,8 +1522,6 @@
                 infantry_tunnel_lock("颈部进入低速接近前未能稳定");
                 return;
             }
-            if (!moving_up || !level_ok || neck_reversing || neck_actual < contact_window_low_deg - 2.f)
-                neck_baseline_valid = false;
             if (near_top && neck_actual >= neck_slow_zone_deg - 2.f &&
                 std::abs(neck_vel_deg) <= neck_approach_entry_deg_s) {
                 approach_wait = {};
@@ -1539,25 +1530,12 @@
                 neck_vel_deg_s = 0.0f;
                 neck_key_dir = 0;
                 neck_target_deg = neck_max_deg;
-                contact_since_s = -1.0;
+                neck_guard.top = {};
                 infantry_tunnel_log("进入低速接近：目标顶位 %+.2f°，限速 %.1f°/s，力矩上限 %.1f N·m",
                           neck_max_deg, neck_approach_deg_s, tune.neck_max_torque_nm);
             }
         }
 
-        // 接近起点与接触窗口下沿重合。提前利用窗外最后 2° 的低速上行样本，
-        // 排除高速制动、停顿和窗内受力；若无合适样本，沿用上次基准或配置值。
-        const float fb_tau = neck_fb.data.torque;
-        const bool sampling_up = neck_state == NeckState::Approach ||
-            (neck_state == NeckState::Free && last_neck_dir > 0 && !neck_reversing);
-        if (sampling_up && level_ok && neck_actual >= contact_window_low_deg - 2.f &&
-            neck_actual < contact_window_low_deg && neck_vel_deg > contact_vel_deg_s &&
-            neck_vel_deg <= neck_approach_entry_deg_s && std::abs(neck_ramp.accel) <= 50.f &&
-            fb_tau > 0.8f && fb_tau <= tune.neck_default_gravity_nm + contact_torque_margin_nm) {
-            if (!neck_baseline_valid) neck_baseline_torque = fb_tau;
-            else neck_baseline_torque += 0.1f * (fb_tau - neck_baseline_torque);
-            neck_baseline_valid = true;
-        }
         if (neck_state == NeckState::Approach) {
             neck_ramp = {};
             if (!level_ok) {
@@ -1570,137 +1548,59 @@
                 infantry_tunnel_log("IMU pitch 回到水平范围，继续接近");
                 level_paused = false;
             }
-            if (neck_actual >= contact_window_low_deg && !neck_baseline_valid) {
-                // 起点已经在接触窗口内/上方（例如锁机后重新武装、从顶位附近再次接近）：
-                // 不能拿当前可能处于接触/预紧状态的力矩当重力基准，否则 Hold 力矩不足会下滑。
-                if (neck_last_gravity_valid && neck_last_gravity_nm > 0.8f) {
-                    neck_baseline_torque = neck_last_gravity_nm;
-                } else {
-                    neck_baseline_torque = tune.neck_default_gravity_nm;
-                }
-                neck_baseline_valid = true;
-                gravity_hold_nm = neck_baseline_torque;
-                infantry_tunnel_log("接近起点已在接触窗口附近：使用重力基准 %+.2f N·m",
-                          neck_baseline_torque);
-            }
-            const float base = neck_baseline_torque;
-            const bool in_window = neck_actual >= contact_window_low_deg &&
-                                   neck_actual <= contact_window_high_deg;
-            const bool touching = in_window && level_ok &&
-                                  std::abs(neck_vel_deg) < contact_vel_deg_s &&
-                                  fb_tau > base + contact_torque_margin_nm;
-            if (touching) {
-                if (contact_since_s < 0.0) {
-                    contact_since_s = now_s;
-                }
-                if (now_s - contact_since_s >= contact_confirm_s) {
-                    neck_state = NeckState::Hold;
-                    contact_angle_deg = neck_actual;
-                    gravity_hold_nm = std::clamp(
-                        base, 0.8f, std::max(0.8f, tune.neck_default_gravity_nm + 1.5f));
-                    if (base >= 0.8f) {
-                        neck_last_gravity_nm = base;
-                        neck_last_gravity_valid = true;
-                    }
-                    preload_nm = preload_torque_nm;
-                    neck_hold_trim_nm = 0.0f;
-                    neck_integral = 0.0f;
-                    mode = 'B';
-                    contact_since_s = -1.0;
-                    neck_cmd_deg = neck_actual;
-                    level_paused = false;
-                    infantry_tunnel_log("检测到限位接触 @ %+.2f°（基准力矩 %+.2f N·m）："
-                              "切到力矩预紧保持（重力 %+.2f + 预紧 %.2f N·m），进入模式B",
-                              neck_actual, base, base, preload_nm);
-                }
-            } else {
-                contact_since_s = -1.0;
-                if (level_ok && tune.neck_accel_deg_s2 > 0.f) {
-                    const float leading = std::max(neck_actual, neck_cmd_deg);
-                    approach_ff = InfantryTunnelPitch::approach_weight(leading, neck_slow_zone_deg, neck_max_deg);
-                    // 只推迟位置规划的末次减速，速度与摩擦前馈仍从接近起点逐渐撤掉。
-                    const float cap = neck_probe_deg_s + (neck_approach_deg_s - neck_probe_deg_s) *
-                        InfantryTunnelPitch::approach_weight(leading, neck_max_deg - neck_probe_zone_deg, neck_max_deg);
-                    const float motion_dt = std::min(dt, .010f);
-                    // 运动中切换时保留上一拍速度，不在 Free 已推进位置的同一拍再提速。
-                    const float prior = std::max(0.f, neck_plan_deg_s);
-                    const float dv = was_approaching || prior == 0.f
-                        ? tune.neck_accel_deg_s2 * motion_dt : 0.f;
-                    approach_plan = std::min({cap, tune.neck_speed_deg_s, prior + dv});
-                    if (was_approaching) {
-                        neck_cmd_deg = infantry_tunnel_approach(neck_cmd_deg, neck_approach_target_deg,
-                                                     approach_plan * motion_dt);
-                    }
-                }
-            }
-            if (neck_state == NeckState::Approach && neck_actual > contact_window_high_deg) {
-                infantry_tunnel_lock("接近限位未检测到接触，停机");
+            // 无挡块：末段减速到软件顶位。位置指令和实测位置都不得用于向外探触。
+            if (level_ok && tune.neck_accel_deg_s2 > 0.f && tune.neck_speed_deg_s > 0.f) {
+                const float motion_dt = std::min(dt, .010f);
+                const float before = std::min(neck_cmd_deg, neck_max_deg);
+                const float room = neck_max_deg - before;
+                const float dv = tune.neck_accel_deg_s2 * motion_dt;
+                const float prior = std::max(0.f, neck_plan_deg_s);
+                const float cap = std::sqrt(2.f * std::min(tune.neck_accel_deg_s2, 270.f) * room);
+                const float rate = std::min({neck_approach_deg_s, tune.neck_speed_deg_s, cap,
+                    prior + (was_approaching || prior == 0.f ? dv : 0.f)});
+                if (was_approaching) neck_cmd_deg = std::min(neck_max_deg, before + rate * motion_dt);
+                const float leading = std::max(neck_cmd_deg, neck_actual);
+                approach_ff = InfantryTunnelPitch::approach_weight(leading, neck_slow_zone_deg, neck_max_deg);
+                approach_plan = leading >= neck_max_deg ? 0.f : rate;
+            }
+            const bool at_top = level_ok && std::abs(neck_cmd_deg - neck_max_deg) < .001f &&
+                std::abs(neck_actual - neck_max_deg) <= neck_top_tol_deg &&
+                std::abs(neck_vel_deg) <= neck_top_vel_deg_s;
+            if (neck_guard.top.elapsed(at_top, now_s, neck_top_settle_s)) {
+                neck_state = NeckState::Hold;
+                neck_cmd_deg = neck_target_deg = neck_max_deg;
+                neck_vel_deg_s = 0.f;
+                mode = 'B';
+                level_paused = false;
+                infantry_tunnel_log("颈部软件顶位稳定 @ %+.3f°，进入模式B（位置保持）", neck_actual);
+            }
+        } else if (neck_state == NeckState::Hold) {
+            if (std::abs(neck_max_deg - neck_actual) > hold_drift_limit_deg) {
+                infantry_tunnel_lock("颈部偏离软件顶位过大，停机");
                 return;
             }
-        } else if (neck_state == NeckState::Hold) {
-            if (std::abs(neck_actual - contact_angle_deg) > hold_drift_limit_deg) {
-                infantry_tunnel_lock("预紧保持异常：颈部相对接触角度偏移超限，停机");
-                return;
-            }
-            neck_cmd_deg = contact_angle_deg;
-            // 有界比例修正：只按相对接触角度的偏移补一点力矩（不积分，不随时间累积），
-            // 补偿重力基准的小偏差/头部动作带来的负载变化；最大 ±trim_max，总力矩仍受 5 N·m 限幅。
-            const float hold_err_deg = contact_angle_deg - neck_actual;
-            const float dead = 0.4f;
-            const float kp_hold = tune.neck_hold_kp_nm_per_deg;
-            const float trim_max = std::max(0.0f, tune.neck_hold_trim_max_nm);
-            if (hold_err_deg > dead) {
-                neck_hold_trim_nm = std::min(kp_hold * (hold_err_deg - dead), trim_max);
-            } else if (hold_err_deg < -dead) {
-                neck_hold_trim_nm = std::max(kp_hold * (hold_err_deg + dead), -trim_max);
-            } else {
-                neck_hold_trim_nm = 0.0f;
-            }
+            neck_target_deg = neck_cmd_deg = neck_max_deg;
             if (settled) {
-                neck_state = NeckState::Release;
-                release_start_s = now_s;
-                release_from_preload = preload_nm;
-                infantry_tunnel_log("头部已稳定回平，开始卸预紧");
-            }
-        } else if (neck_state == NeckState::Release) {
-            if (std::abs(neck_actual - contact_angle_deg) > hold_drift_limit_deg) {
-                infantry_tunnel_lock("卸预紧时颈部偏移超限");
-                return;
-            }
-            const float elapsed = static_cast<float>(now_s - release_start_s);
-            const float ratio = std::clamp(1.0f - elapsed / release_time_s, 0.0f, 1.0f);
-            preload_nm = release_from_preload * ratio;
-            neck_hold_trim_nm = 0.0f;
-            if (!level_ok || (elapsed >= release_time_s && !still_level)) {
-                neck_state = NeckState::Hold;
-                preload_nm = preload_torque_nm;
-                level_paused = true;
-                infantry_tunnel_log("卸预紧时偏离水平，重新等待回平");
-            } else if (elapsed >= release_time_s) {
-                preload_nm = 0.0f;
                 neck_state = NeckState::Free;
                 mode = 'A';
-                neck_cmd_deg = neck_actual;
-                neck_target_deg = neck_actual;
-                neck_vel_deg_s = 0.0f;
                 neck_key_dir = 0;
-                // 从实测保持力矩渐变到模型，积分只负责残差，避免重力项重复叠加。
-                support_blend = 1.f;
-                neck_integral = 0.f;
-                infantry_tunnel_log("预紧已卸除，回模式A（位置保持）");
-            }
-        }
-
-        // 反馈过期时撤掉超前位置和积分，到边界时只撤向外分量。保留重力与预紧。
-        if (neck_state == NeckState::Free || neck_state == NeckState::Approach) {
-            const float outward = encoder_at_max ? 1.f : encoder_at_min ? -1.f : 0.f;
-            if (stale || outward * (neck_cmd_deg - neck_actual) > 0.f)
-                neck_target_deg = neck_cmd_deg = neck_actual;
-            if (stale || outward * neck_integral > 0.f) neck_integral = 0.f;
-        }
+                neck_vel_deg_s = 0.f;
+                neck_ramp = {};
+                neck_cmd_deg = neck_target_deg = std::min(neck_actual, neck_max_deg);
+                infantry_tunnel_log("头部已稳定回平，允许下降");
+            }
+        }
+
+        // 位置异常或暂停时不继续积累指令，所有模式共用同一上限。
         const bool approaching = neck_state == NeckState::Approach;
-        const bool tracking = neck_state == NeckState::Free ||
-                              (approaching && neck_actual < contact_window_low_deg);
+        const bool holding = neck_state == NeckState::Hold;
+        const float outward = encoder_at_max ? 1.f : encoder_at_min ? -1.f : 0.f;
+        if (stale || outward * (neck_cmd_deg - neck_actual) > 0.f)
+            neck_target_deg = neck_cmd_deg = neck_actual;
+        neck_cmd_deg = std::min(neck_cmd_deg, neck_max_deg);
+        neck_target_deg = std::min(neck_target_deg, neck_max_deg);
+        if (stale || outward * neck_integral > 0.f) neck_integral = 0.f;
+        const bool tracking = !holding;
         if (const auto *reason = neck_guard.fault(now_s, approaching, tracking,
                 neck_cmd_deg - neck_actual, neck_vel_deg, neck_approach_timeout_s,
                 neck_stall_timeout_s)) {
@@ -1716,25 +1616,22 @@
         const float neck_rate = dynamic ? neck_plan_deg_s * kInfantryTunnelDeg2Rad : 0.f;
         const float neck_acc = dynamic && neck_rate != 0.f
             ? std::clamp(neck_ramp.accel, -700.f, 700.f) * kInfantryTunnelDeg2Rad : 0.f;
+        // 升降、末段与保持共用重力补偿和位置环，切换时不附加顶压力矩。
         InfantryTunnelPitch::MitCommand neck_out;
-        if (neck_state == NeckState::Hold || neck_state == NeckState::Release) {
-            const float trim = neck_state == NeckState::Hold ? neck_hold_trim_nm : 0.f;
-            neck_model_nm = gravity_hold_nm + preload_nm + trim;
-            neck_integral = 0.f;
-            neck_out = InfantryTunnelPitch::mit_command(0, neck_fb.data.velocity, neck_motor.kd_,
-                neck_model_nm, tune.neck_max_torque_nm, neck_integral, 0.f);
-        } else {
+        {
             const float err = (neck_cmd_deg - neck_actual) * kInfantryTunnelDeg2Rad;
             const float motion_rate = approaching ? approach_plan * kInfantryTunnelDeg2Rad : neck_rate;
             const float ff_weight = approaching ? approach_ff : 1.f;
             const float vel = tune.neck_vel_ff * motion_rate * ff_weight;
             const float gravity = tune.neck_gravity_scale * InfantryTunnelPitch::neck_gravity(neck_fb.data.position);
             const float inertia = std::clamp(tune.neck_accel_ff * neck_acc, -.65f, .65f);
-            neck_model_nm = gravity + support_blend * (gravity_hold_nm - gravity)
-                          + inertia + tune.neck_friction_ff * std::tanh(motion_rate / .16f) * ff_weight;
-            support_blend = std::max(0.f, support_blend - dt / .15f);
-            const float p = InfantryTunnelPitch::tracking_torque(tune.neck_pos_kp * err, motion_rate,
-                                                         neck_fb.data.velocity);
+            gravity_hold_nm = holding ? gravity : 0.f;
+            neck_model_nm = gravity + inertia + tune.neck_friction_ff * std::tanh(motion_rate / .16f) * ff_weight;
+            const float trim_max = std::max(0.f, tune.neck_hold_trim_max_nm);
+            neck_hold_trim_nm = holding ? std::clamp(tune.neck_hold_kp_nm_per_deg *
+                (neck_cmd_deg - neck_actual), -trim_max, trim_max) : 0.f;
+            const float p = holding ? neck_hold_trim_nm :
+                InfantryTunnelPitch::tracking_torque(tune.neck_pos_kp * err, motion_rate, neck_fb.data.velocity);
             const float damp = free_neck ? tune.neck_damp_nm_s_per_rad * (vel - neck_fb.data.velocity) : 0.f;
             const bool descending = dynamic && neck_key_dir < 0 && now_s - neck_key_time_s <= key_hold_s &&
                                     tune.neck_down_speed_deg_s > 0.f && !encoder_at_min && !encoder_at_max;
@@ -1743,15 +1640,9 @@
                 descending ? neck_plan_deg_s : 0.f, neck_vel_deg, dt);
             const bool low = neck_actual <= neck_min_deg;
             if (low) neck_integral = std::max(0.f, neck_integral);
-            // 标称顶位以外，即使接触信号短暂丢失也不恢复满力矩。只限力，不补到判据。
-            const bool probing = approaching && (neck_actual >= neck_max_deg ||
-                (neck_actual >= contact_window_low_deg && approach_plan == 0.f));
-            const float limit = probing ? std::min(tune.neck_max_torque_nm,
-                neck_baseline_torque + contact_torque_margin_nm + contact_cap_margin_nm)
-                : tune.neck_max_torque_nm;
-            const bool freeze_i = (low && err < 0.f) || (approaching && approach_plan == 0.f);
+            const bool freeze_i = stale || (low && err < 0.f) || (approaching && !level_ok);
             neck_out = InfantryTunnelPitch::mit_command(vel, neck_fb.data.velocity, neck_motor.kd_,
-                neck_model_nm + p + damp + bottom_trim, limit, neck_integral,
+                neck_model_nm + p + damp + bottom_trim, tune.neck_max_torque_nm, neck_integral,
                 freeze_i ? 0.f : tune.neck_ki * err * dt, low);
         }
 
@@ -1933,7 +1824,7 @@
             robot_set->infantry_tunnel_imu_roll_deg = iok ? roll_deg : 0.0f;
             robot_set->infantry_tunnel_imu_yaw_deg = iok ? imu_yaw_deg : 0.0f;
             robot_set->infantry_tunnel_gravity_hold_nm = gravity_hold_nm;
-            robot_set->infantry_tunnel_preload_nm = preload_nm;
+            robot_set->infantry_tunnel_preload_nm = 0.f;
             robot_set->infantry_tunnel_neck_hold_trim_nm = neck_hold_trim_nm;
             robot_set->infantry_tunnel_neck_frozen = neck_frozen;
             robot_set->infantry_tunnel_level_paused = level_paused;
@@ -2273,7 +2164,7 @@
                   << "," << infantry_tunnel_yaw_rel_deg()
                   << "," << yaw_target_deg << "," << yaw_cmd_deg << "," << yfb.data.torque
                   << "," << (pv ? pitch_deg : 0.0f)
-                  << "," << gravity_hold_nm << "," << preload_nm << "," << neck_hold_trim_nm
+                  << "," << gravity_hold_nm << "," << 0.f << "," << neck_hold_trim_nm
                   << "," << (friction_ready_snap ? 1 : 0)
                   << "," << yaw_world_deg << "," << yaw_world_target_deg
                   << "," << yaw_world_control << "," << yfb.data.velocity * kInfantryTunnelRad2Deg
--- a/tests/infantry_tunnel_pitch_test.cc
+++ b/tests/infantry_tunnel_pitch_test.cc
@@ -59,9 +59,9 @@
         assert(std::abs(g.head_plan_deg_s - head_speed) < .001f);
     }
 
-    void contact() {
+    void reach_top() {
         neck = Config::InfantryTunnel::neck_max_deg;
-        torque = 3.5f;
+        torque = 0.f;  // Position hold must not depend on contact torque.
         for (int i = 0; i < 60; ++i) step(S2_MIDDLE, 0);
         assert(g.armed && g.mode == 'B' && g.neck_state == Neck::Hold);
     }
@@ -177,7 +177,7 @@
     }
     {
         Rig r(neck_max_deg);
-        r.contact();
+        r.reach_top();
         const auto& target = r.g.pitch_target;
         r.step(S2_MIDDLE,0,660);
         const float before = target.deg;
@@ -207,7 +207,7 @@
 
     for (float dir : {-1.f, 1.f}) {
         Rig r(neck_max_deg);
-        r.contact();
+        r.reach_top();
         const float center = r.head;
         const auto& g = r.g;
         assert(g.head_motor.kd_ == head_motor_kd);
@@ -242,7 +242,7 @@
     }
     {
         Rig r(neck_max_deg);
-        r.contact();
+        r.reach_top();
         auto& g = r.g;
         r.step(S2_MIDDLE, -2);
         assert(std::abs(g.head_mit_vel_rad_s/rad + 2.f*head_imu_kp) < .01f);
@@ -260,7 +260,7 @@
         r.step(S2_MIDDLE, 0);
         assert(!g.pitch_target.suspended);
         for (int i = 0; i < 130; ++i) r.step(S2_DOWN, 8);
-        assert(g.neck_state == Neck::Hold && g.mode == 'A' && g.preload_nm > 0);
+        assert(g.neck_state == Neck::Hold && g.mode == 'A' && g.neck_cmd_deg == neck_max_deg);
         for (int i = 0; i < 30; ++i) r.step(S2_DOWN, 0);
         r.step(S2_DOWN, 0, 0, 12);
         for (int i = 0; i < 30; ++i) r.step(S2_DOWN, 0);
@@ -268,13 +268,6 @@
         r.step(S2_MIDDLE, 0);
         assert(g.mode == 'B' && g.neck_state == Neck::Hold);
         for (int i = 0; i < 55; ++i) r.step(S2_DOWN, 0);
-        assert(g.neck_state == Neck::Release);
-        r.step(S2_DOWN, 4);
-        assert(g.neck_state == Neck::Hold);
-        for (int i = 0; i < 55; ++i) r.step(S2_DOWN, 0);
-        r.step(S2_MIDDLE, 0);
-        assert(g.neck_state == Neck::Hold && g.mode == 'B');
-        for (int i = 0; i < 150; ++i) r.step(S2_DOWN, 0);
         assert(g.armed && g.neck_state == Neck::Free && g.neck_cmd_deg < r.neck);
         for (int i = 0; i < 350; ++i) {
             r.head += g.neck_cmd_deg - r.neck;
@@ -286,18 +279,18 @@
     }
     {
         Rig r(neck_max_deg);
-        r.contact();
+        r.reach_top();
         // Individually both angles fall within the level tolerance, but they disagree.
         for (int i = 0; i < 80; ++i) r.step(S2_DOWN, -2, 0, 0, 4);
         assert(r.g.neck_state == Neck::Hold && r.g.pitch_target.suspended);
-        for (int i = 0; i < 45; ++i) r.step(S2_DOWN, 0);
-        assert(r.g.neck_state == Neck::Release);
+        for (int i = 0; i < 30; ++i) r.step(S2_DOWN, 0);
+        assert(r.g.neck_state == Neck::Hold);
         for (int i = 0; i < 110; ++i) r.step(S2_DOWN, 0, 0, 12);
         assert(r.g.neck_state == Neck::Hold);
     }
     {
         Rig r(neck_max_deg);
-        r.contact();
+        r.reach_top();
         const float initial_head = r.head;
         // Ideal encoder response to a base tilt, then a constant stick request.
         for (int i = 0; i < 750; ++i) {
@@ -437,10 +430,9 @@
         r.neck_speed = 11.f;
         r.torque = 2.36f;
         r.step(S2_MIDDLE,0);
-        assert(g.neck_baseline_valid && g.neck_baseline_torque == r.torque);
         assert(g.neck_cmd_deg > neck_slow_zone_deg && g.neck_plan_deg_s <= neck_approach_deg_s);
         r.step(S2_UP,0);
-        assert(g.neck_state == Neck::Free && !g.neck_baseline_valid && !g.neck_mit_vel_rad_s);
+        assert(g.neck_state == Neck::Free && !g.neck_mit_vel_rad_s);
     }
     {
         // 正常衔接保持速度前馈，接近顶位时渐退。姿态暂停不积分，恢复时从低速起步。
@@ -473,9 +465,9 @@
             prev = g.neck_mit_vel_rad_s;
             if(r.neck >= neck_max_deg) break;
         }
-        assert(r.neck >= neck_max_deg && !g.neck_mit_vel_rad_s && g.neck_plan_deg_s == neck_probe_deg_s);
+        assert(r.neck >= neck_max_deg && !g.neck_mit_vel_rad_s && g.neck_plan_deg_s == 0.f);
         r.step(S2_DOWN,0);
-        assert(g.neck_state == Neck::Free && g.contact_since_s < 0.);
+        assert(g.neck_state == Neck::Free && g.neck_guard.top.start < 0.);
     }
     {
         // 17:43 日志中接近起点颈速约 13°/s，头部 MIT 速度原先会从 11.6 突降到零。
@@ -497,79 +489,36 @@
         assert(g.level_paused && g.head_mit_vel_rad_s<=0.f && !g.neck_mit_vel_rad_s);
     }
     {
-        // 实测或指令任一先到最后 1° 都要减速，标称顶位处不再给 MIT 速度。
-        for (bool ahead : {false, true}) {
-            for (float room : {1.5f, 1.f, .5f, 0.f}) {
-                const float leading = neck_max_deg - room;
-                Rig r(leading - (ahead ? .25f : 0.f));
-                auto& g = r.g;
-                g.neck_state = Neck::Approach;
-                g.neck_plan_deg_s = 18.f;
-                g.neck_cmd_deg = leading - (ahead ? 0.f : .25f);
-                r.neck_speed = 12.f;
-                r.step(S2_MIDDLE,0);
-                const float expected = room >= 1.f ? 18.f : (room == .5f ? 14.25f : 10.5f);
-                assert(g.neck_state == Neck::Approach && std::abs(g.neck_plan_deg_s-expected)<.001f);
-                if (room == 0.f) assert(!g.neck_mit_vel_rad_s);
-                else assert(g.neck_mit_vel_rad_s > 0.f && g.neck_mit_vel_rad_s < expected*rad);
-                g.robot_set->infantry_tunnel_tune.neck_speed_deg_s = 7.f;
-                r.step(S2_MIDDLE,0);
-                assert(g.neck_plan_deg_s == 7.f);
-            }
-        }
-    }
-    {
-        // 日志中 −67.88° 仅停约 40 ms，又以 4.6°/s 继续上行。
-        Rig r(neck_max_deg + .83f);
-        auto& g = r.g;
-        r.torque = 3.1f;
-        for(int i=0;i<9;++i) r.step(S2_MIDDLE,0);
-        assert(g.neck_state == Neck::Approach && g.contact_since_s >= 0.);
-        assert(!g.neck_mit_vel_rad_s && !g.neck_plan_deg_s);
-        const float pos = g.neck_cmd_deg;
-        r.neck_speed = 4.6f;
-        r.step(S2_MIDDLE,0);
-        assert(g.contact_since_s < 0. && g.neck_cmd_deg > pos);
+        // A torque spike away from the setpoint must not produce a false arrival.
+        Rig r(neck_max_deg - 1.2f);
+        auto& g = r.g;
+        r.torque = 4.8f;
+        for (int i=0; i<120; ++i) {
+            r.step(S2_MIDDLE, 0);
+            assert(g.armed && g.neck_state == Neck::Approach);
+            assert(g.neck_cmd_deg <= neck_max_deg && g.neck_target_deg <= neck_max_deg);
+        }
+        assert(g.neck_cmd_deg == neck_max_deg && !g.neck_plan_deg_s && !g.neck_mit_vel_rad_s);
+        r.torque = 0.f;
+        r.neck = neck_max_deg;
+        for(int i=0;i<45;++i) r.step(S2_MIDDLE,0);
+        r.neck_speed = 2.f;
+        r.step(S2_MIDDLE,0);
+        assert(g.neck_guard.top.start < 0.);
         r.neck_speed = 0.f;
-        r.neck = neck_max_deg + 1.62f;
-        g.neck_cmd_deg = r.neck + 3.f;
-        g.neck_integral = 1.5f;
-        const float frozen = g.neck_cmd_deg;
-        const float cap = neck_default_gravity_nm + contact_torque_margin_nm + contact_cap_margin_nm;
-        for(int interruption=0;interruption<3;++interruption) {
-            r.torque = 4.9f;
-            for(int i=0;i<50;++i) {
-                r.step(S2_MIDDLE,0);
-                assert(g.neck_state == Neck::Approach && g.contact_since_s >= 0.);
-                assert(g.neck_cmd_deg == frozen && g.neck_integral == 1.5f);
-                assert(!g.neck_mit_vel_rad_s && !g.neck_plan_deg_s && g.neck_tff_log <= cap);
-            }
-            if(interruption == 0) r.step(S2_MIDDLE,4.f);
-            if(interruption == 1) {
-                r.torque = neck_default_gravity_nm + contact_torque_margin_nm;
-                r.step(S2_MIDDLE,0);
-            }
-            if(interruption == 2) break;
-            assert(g.contact_since_s < 0. && g.neck_tff_log <= cap);
-            g.neck_cmd_deg = frozen;
-        }
-        const double since = g.contact_since_s;
-        for(int i=0; i<2; ++i) r.step(S2_MIDDLE,0);
-        assert(g.now_s - since >= contact_confirm_s && g.neck_state == Neck::Hold && g.mode == 'B');
-        assert(!g.neck_integral && !g.neck_mit_vel_rad_s);
-    }
-    {
-        // A delayed tick cannot complete a contact based on missing samples or raise the torque limit.
-        Rig r(neck_max_deg);
-        r.torque = 3.4f;
-        r.g.neck_integral = 2.f;
-        r.g.robot_set->infantry_tunnel_tune.neck_max_torque_nm = 2.7f;
-        for(int i=0; i<48; ++i) r.step(S2_MIDDLE,0);
-        assert(r.g.contact_since_s >= 0. && r.g.neck_tff_log <= 2.7f);
-        r.g.now_s += .030;
-        r.g.infantry_tunnel_demo_tick(.030f);
-        assert(r.g.neck_state == Neck::Approach && r.g.contact_since_s < 0.);
-        assert(!r.g.neck_plan_deg_s && !r.g.neck_mit_vel_rad_s && r.g.neck_tff_log <= 2.7f);
+        for(int i=0;i<45;++i) r.step(S2_MIDDLE,0);
+        r.step(S2_MIDDLE,0,0,0,0,S1_MIDDLE,.02f);
+        assert(g.neck_state == Neck::Approach && g.neck_guard.top.start < 0.);
+        for(int i=0;i<55;++i) r.step(S2_MIDDLE,0);
+        assert(g.neck_state == Neck::Hold && g.mode=='B');
+        g.infantry_tunnel_publish_telemetry();
+        assert(!g.robot_set->infantry_tunnel_preload_nm);
+        r.neck = neck_max_deg + .8f;
+        r.step(S2_MIDDLE,0);
+        assert(g.neck_hold_trim_nm < 0.f && g.neck_cmd_deg == neck_max_deg);
+        r.neck = neck_high_trip_deg + .01f;
+        r.step(S2_MIDDLE,0);
+        assert(!g.armed && g.rearm.blocked);
     }
     {
         Rig r(neck_max_deg - 1.3f);
@@ -581,7 +530,7 @@
     }
     {
         Rig r(neck_max_deg);
-        r.contact();
+        r.reach_top();
         auto& g = r.g;
         assert(!g.neck_mit_vel_rad_s);
         const float base = g.gravity_hold_nm;
@@ -623,7 +572,7 @@
     }
     for (float dir : {-1.f,1.f}) {
         Rig r(neck_max_deg);
-        r.contact();
+        r.reach_top();
         const auto& g = r.g;
         const auto& target = g.pitch_target;
         r.step(S2_MIDDLE,0.f,dir*660.f);
@@ -658,7 +607,7 @@
         // Give only one guard a short stopping distance. It must limit both
         // target advance and the resulting motor request in the same tick.
         Rig r(neck_max_deg);
-        r.contact();
+        r.reach_top();
         constexpr float room=1.5f;
         const float angle = use_encoder ? 0.f : dir*(imu_pitch_max_deg-room);
         if (use_encoder) r.head-=dir*(encoder_rel_limit_deg-encoder_rel_margin_deg-room);
@@ -675,7 +624,7 @@
     for (float dir : {-1.f,1.f}) for (bool firing : {true,false}) {
         // Check both the switch and the post-fire filtering interval.
         Rig r(neck_max_deg);
-        r.contact();
+        r.reach_top();
         r.g.fire_quiet_s=firing ? 0.f : .5f;
         float peak=0.f;
         for (int i=0;i<25;++i) {
@@ -726,7 +675,7 @@
     }
     {
         Rig r(neck_max_deg);
-        r.contact();
+        r.reach_top();
         auto& g = r.g;
         auto& tune = g.robot_set->infantry_tunnel_tune;
         tune.head_jog_speed_deg_s = 40.f;
@@ -747,7 +696,7 @@
     for (float sign : {-1.f,1.f}) {
         // 已有一拍向外纠偏；编码器到界后必须立即撤掉主动向外指令。
         Rig r(neck_max_deg);
-        r.contact();
+        r.reach_top();
         auto& g = r.g;
         const float center = r.neck + encoder_rel_zero_deg;
         r.step(S2_MIDDLE,-sign * 2.f);
@@ -765,7 +714,7 @@
     }
     for (float sign : {-1.f,1.f}) {
         Rig r(neck_max_deg);
-        r.contact();
+        r.reach_top();
         auto& g = r.g;
         const float center = encoder_rel_zero_deg + r.neck;
         // 回中状态下 IMU 持续偏低或偏高，编码器限位须单独起效。
@@ -778,7 +727,7 @@
         assert(sign * (center - r.head) > encoder_rel_limit_deg - 1.f);
         assert(std::abs(g.head_mit_vel_rad_s) < .001f);
     }
-    // Yaw homing follows neck contact. Exercise the actual gate without enabling any motor.
+    // Yaw homing follows neck position settling. Exercise the actual gate without enabling any motor.
     for (float sign : {-1.f, 1.f}) {
         Rig r(neck_max_deg);
         auto& g = r.g;
--- a/tests/infantry_tunnel_pitch_dynamics.cc
+++ b/tests/infantry_tunnel_pitch_dynamics.cc
@@ -48,8 +48,7 @@
     Load L;
     double n=low, h=head_at_top+low-top;  // degrees
     double nv=0,hv=0,nt=0,ht=0,raw=0;     // rad/s, N m and degrees
-    double impact_v=-1, drop=0;           // first upper-stop speed (deg/s), then largest retreat (deg)
-    double stop=top;                      // shift only the physical stop, keep encoder offsets
+    double peak_n=low;  // No mechanical stop in this model.
     double drag_nm=0, drag_center=0;
     double tick_lo=0, tick_hi=0; // include excursions between feedback samples
     bool legacy=false;
@@ -108,14 +107,7 @@
             hv += ds*(L.nJ*th-L.coupling*tn)/det;
             n+=nv*ds/rad;
             h+=hv*ds/rad;
-            if(n>=stop && nv>0) {
-                // Inelastic upper stop. Do not clamp bottom: measure overshoot.
-                if(impact_v<0) impact_v=nv/rad;
-                n=stop;
-                hv += L.coupling*nv/L.hJ;
-                nv=0;
-            }
-            if(impact_v>=0) drop=std::max(drop,stop-n);
+            peak_n=std::max(peak_n,n);
             tick_lo=std::min(tick_lo,pitch());
             tick_hi=std::max(tick_hi,pitch());
             raw += (pitch()-raw)*(ds/(ds+L.raw_tau));
@@ -127,8 +119,7 @@
     bool run(const char *name,int sw,double timeout,Done done) {
         phase=name;
         const double start=g.now_s, n0=n;
-        impact_v=-1;
-        drop=0;
+        peak_n=n;
         double approach_s=0,approach_sat_s=0,confirm_peak=-1;
         double up_min=1e3,up_rebound=0,head_min=1e3,head_drop=0,down_min=1e3,rebound=0;
         double min_n=n,max_v=0,min_v=0,max_p=0,max_gap=0,approach_v=-1,at_low=0,sat=0;
@@ -155,7 +146,7 @@
                 approach_s+=dt;
                 const double tff=std::abs(g.neck_tff_log);
                 if(tff>=4.99) approach_sat_s+=dt;
-                if(g.contact_since_s>=0) confirm_peak=std::max(confirm_peak,tff);
+                if(g.neck_guard.top.start>=0) confirm_peak=std::max(confirm_peak,tff);
             }
             if(g.level_paused && !prev && g.neck_state!=State::Hold) ++pauses;
             if(n<=low && prev_n>low) at_low=std::max(at_low,-nv/rad);
@@ -171,8 +162,8 @@
             L.name,name,!g.armed?"LOCK":reached?"done":"TIMEOUT",g.now_s-start,n0,n,min_n,min_v,max_v,
             approach_v,at_low,max_p,max_gap,pauses,sat);
         if(sw==S2_MIDDLE)
-            std::printf(" impact_deg_s=%.2f approach_s=%.3f approach_sat_s=%.3f confirm_peak_nm=%.3f drop_deg=%.4f",
-                impact_v,approach_s,approach_sat_s,confirm_peak,drop);
+            std::printf(" upper_peak=%.3f approach_s=%.3f approach_sat_s=%.3f confirm_peak_nm=%.3f",
+                peak_n,approach_s,approach_sat_s,confirm_peak);
         if(sw==S2_MIDDLE)
             std::printf(" neck_min=%.2f head_min=%.2f head_ref_drop=%.2f up_rebound=%.2f",
                         up_min,head_min,head_drop,up_rebound);
@@ -182,36 +173,33 @@
         const double peak_limit = legacy ? 100. : 160.;
         if (min_n < low - .001 || pauses != 0 || max_v > peak_limit || min_v < -peak_limit ||
             max_p > 3. || approach_v > 18.) return false;
-        if (sw==S2_MIDDLE && (impact_v<=0. || impact_v>13. || approach_s>.88 ||
-            approach_sat_s>0. || confirm_peak<=0. || confirm_peak>3.5 || drop>.05)) return false;
+        if (sw==S2_MIDDLE && (peak_n >= Config::InfantryTunnel::neck_high_trip_deg ||
+            std::abs(n-top)>Config::InfantryTunnel::neck_top_tol_deg || approach_s>Config::InfantryTunnel::neck_approach_timeout_s ||
+            approach_sat_s>0. || confirm_peak<=0. || confirm_peak>Config::InfantryTunnel::neck_max_torque_nm)) return false;
         if(sw==S2_MIDDLE && (up_min<4. || head_min<4. || head_drop>2. || up_min==1e3)) return false;
         if(!legacy && sw==S2_MIDDLE && (up_min<10. || head_min<10. ||
             up_rebound > (n0<-130. ? 6. : 9.))) return false;
         if(sw==S2_DOWN && n<low+1. && (down_min<3. || rebound>1. || down_min==1e3)) return false;
         return reached && g.armed;
     }
-    bool raise_to_stop(double angle) {
-        using namespace Config::InfantryTunnel;
-        stop=angle;
-        double at80=-1, contact=-1;
-        bool sampled=false;
-        for(int j=0; j<600 && g.armed && g.neck_state!=State::Hold; ++j) {
-            const double pos=n, speed=nv/rad;
-            const auto state=g.neck_state;
-            if(pos>=top-11.29 && at80<0) at80=g.now_s;
+    bool software_top(double initial) {
+        n=initial;
+        h=head_at_top+n-top;
+        g.neck_cmd_deg=g.neck_target_deg=n;
+        nt=nload(); ht=hload();
+        double reached=-1;
+        for(int i=0;i<1600 && g.armed;++i) {
             tick(S2_MIDDLE);
-            // Only a baseline acquired before the contact window counts, never the fallback.
-            if(pos<contact_window_low_deg && g.neck_baseline_valid) sampled=true;
-            if(state==State::Free && g.neck_state==State::Approach &&
-               std::abs(speed)>neck_approach_entry_deg_s) return false;
-            if(g.level_paused || std::abs(pitch())>3.) return false;
-            if(impact_v>=0 && contact<0) contact=g.now_s;
-        }
-        std::printf("%s stop=%.2f fromRef=%.3f toB=%.3f impact=%.2f sampled=%d\n",
-                    L.name,stop,contact-at80,g.now_s-at80,impact_v,int(sampled));
-        return g.armed && g.neck_state==State::Hold && g.mode=='B' && sampled &&
-               at80>0 && contact>at80 && impact_v>0 && impact_v<=13. && drop<=.05 &&
-               g.now_s-contact>=contact_confirm_s && contact-at80<=.680 && g.now_s-at80<=1.;
+            if(g.neck_cmd_deg>top+.001 || peak_n>=Config::InfantryTunnel::neck_high_trip_deg) return false;
+            if (g.neck_state==State::Hold) {
+                if (reached<0) reached=g.now_s;
+                if (g.now_s-reached>=2.) break;
+            }
+        }
+        std::printf("%s no-stop start=%.2f peak=%.3f end=%.3f B=%.3f armed=%d\n",
+                    L.name,initial,peak_n,n,reached,int(g.armed));
+        return g.armed && g.neck_state==State::Hold && g.mode=='B' && reached>0 &&
+               g.now_s-reached>=2. && std::abs(n-top)<=Config::InfantryTunnel::neck_top_tol_deg;
     }
     bool lower_with_drag(double center, double torque) {
         for(int j=0; j<1200 && g.armed && g.neck_state!=State::Hold; ++j) tick(S2_MIDDLE);
@@ -232,10 +220,10 @@
     void start_hold() {
         n=top;
         h=head_at_top;
-        g.neck_cmd_deg=g.contact_angle_deg=n;
+        g.neck_cmd_deg=g.neck_target_deg=n;
         g.gravity_hold_nm=nt=nload();
         ht=hload();
-        g.preload_nm=Config::InfantryTunnel::preload_torque_nm;
+        g.neck_integral=nt-Gimbal::InfantryTunnelPitch::neck_gravity(n*rad);
         g.mode='B';
         g.neck_state=State::Hold;
     }
@@ -321,7 +309,7 @@
         return ok;
     }
     bool encoder_limit(float stuck_pitch_deg) {
-        // At upper preload with a centered stick, both IMU angles report a fixed value.
+        // At software hold with a centered stick, both IMU angles report a fixed value.
         start_hold();
         double peak=0;
         for (int j=0; j<1400 && g.armed; ++j) {
@@ -366,7 +354,7 @@
         std::printf("%s reversal travel %.2f deg\n",L.name,before-min_after);
         // 旧档和新档换向开始时实速分别约为 85 和 120°/s。
         if(before - min_after > (legacy ? 5. : 5.5))return false;
-        // Under upper preload, check both signs of a manual pitch request.
+        // Under software hold, check both signs of a manual pitch request.
         double peak=0;
         phase="jog";
         for(float input:{660.f,0.f,-660.f,0.f})
@@ -405,10 +393,9 @@
                 if (lagged) std::printf("lagged ");
                 if(!manual.manual_motion(dir,motion))ok=false;
             }
-        // Measured upper stop and the same range of simulated contact offsets.
-        for(double angle:{top,top+.71,top+.91,top+1.41}) {
+        for(double initial:{low,top-3.,top,top+1.}) {
             Rig rise(l,nullptr);
-            if(!rise.raise_to_stop(angle))ok=false;
+            if(!rise.software_top(initial))ok=false;
         }
         for(double at:{low+1.44,low+1.2}) for(double drag:{.10,.20,.30}) {
             Rig friction(l,nullptr);
--- a/tests/yaw_cascade_can_test.cc
+++ b/tests/yaw_cascade_can_test.cc
@@ -67,7 +67,7 @@
     g.pitch_filt_valid = g.yaw_world_valid = true;
     g.mode = 'B';
     g.neck_state = G::NeckState::Hold;
-    g.contact_angle_deg = g.neck_cmd_deg = -67.3f;
+    g.neck_cmd_deg = neck_max_deg;
     g.yaw_world_deg = 179;
     assert(g.csv_log.open("build/cascade_checks/feedback_test.csv"));
     g.yaw_motor.enable();
@@ -81,8 +81,8 @@
             motor.unpack(f);
             motor.data_ = {deg * rad, 0, 0};
         };
-        feedback(g.neck_motor, g.contact_angle_deg);
-        feedback(g.head_motor, g.contact_angle_deg + encoder_rel_zero_deg);
+        feedback(g.neck_motor, neck_max_deg);
+        feedback(g.head_motor, neck_max_deg + encoder_rel_zero_deg);
         feedback(g.yaw_motor, encoder);
         auto &rc = rs.infantry_tunnel_rc;
         rc.s1 = S1_MIDDLE;
```

</details>
