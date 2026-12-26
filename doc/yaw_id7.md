# 过洞步兵 ID7 云台 yaw 调试

适用工程为当前目录的 `infantry_tunnel`。硬件映射沿用 [config_infantry_tunnel.hpp](../include/configs/config_infantry_tunnel.hpp) 中的达妙 DM4310，can0，接收 ID 7，反馈 Master ID 0x17，MIT 模式。零点沿用 -17.781°。本次没有写入电机寄存器。上电前核对实际 ID、反馈 ID、MIT 模式和 [dm_motor.hpp](../include/device/dm_motor.hpp) 的 4310 量程，尤其是 PMAX 18.849 rad、VMAX 30 rad/s、TMAX 10 N·m。

## 在 NUC 上构建

已部署的步兵工程目录为 `/home/fish/Desktop/agkd/GKD_Control_infantry_tunnel`。直接使用已部署程序时不需要解压、编译或覆盖目录。下面的离线测试适用于包含 tests 的完整源码，测试本身不会发送 CAN 指令。

```bash
xmake f --type=infantry_tunnel -m release
xmake build GKDControl
clang++ -std=c++2b -Iinclude tests/infantry_tunnel_yaw_test.cc -o build/yaw_test
./build/yaw_test
```

**运行前先固定车架、架空车轮、保持其他机构安全、确保现场可断电。** 只运行一个控制进程。遥控器 S1 中位、S2 上位启动。首次启动仍沿用原上电逻辑，S2 离开上位且摇杆居中达到 0.4 秒会触发整机使能和归位。使用下面的命令会运行整车，包括颈部和头部。

```bash
cd /home/fish/Desktop/agkd/GKD_Control_infantry_tunnel
./build/linux/x86_64/release/infantry_tunnel
```

Windows 双击 [chassis_scope_gui.bat](../scripts/chassis_scope_gui.bat)，填写 NUC 地址，TCP 9001，切换至 yaw，点「读取参数」。只在可信调试网络中使用。普通驾驶与单轮台架模式的区别见 [底盘说明](chassis_scope.md)。台架模式不会禁止云台运动。

![ID7 界面，离线演示数据](yaw_id7_gui.png)

## 普通驾驶参数

A 和 B 模式分别设置 1 ms 串级 PID，位置环默认均为 4.5 / 0.2 / 0.2。A 模式使用多圈编码器，速度环默认 1 / 0.6 / 0.008，限速 30°/s、限矩 10 N·m。B 模式使用 IMU，速度环默认 1.5 / 0.6 / 0.008，限速 420°/s、限矩 10 N·m。归零前保持限矩 1.2 N·m，Yaw 归零限矩 5 N·m。在线调参见[串级控制说明](yaw_cascade.md#在线参数)。

目标提交后直接执行，控制与诊断见[串级控制说明](yaw_cascade.md)。旧专用整定参数只适用于旧控制器。

### 诊断曲线

对照 `yaw_target_rate_deg_s`、`yaw_world_raw_deg_s`、`yaw_world_rate_deg_s` 检查目标、未滤波速度和速度环反馈。普通串级的 `yaw_rate_ff_nm` 恒为零，往复速度前馈见 `yc_osc_ff_deg_s`。`follow_ff_mps` 在普通驾驶中恒为零，仅旧整定使用前馈。控制器和轮速采样分属不同线程，CSV 采样点仅用于趋势判断。

19:27:07 的旧版记录中，从 20.424 到 23.662 秒，目标固定为 −100°/s，滤波速度峰值幅度 160.2°/s，前 2 秒速度误差 RMS 23.35°/s。新版速度滤波时间常数更短，比较时要同时看角度误差、回摆和四轮速度。新默认值需实车验证。

## 锁定和恢复

普通 Yaw 已取消两档相对速度和反馈力矩锁定。整机 IMU 超时为 200 ms。

ID7 归零以机械零点为 0°。实测相对角为编码器角度减去 `yaw_zero_deg`。目标相对角 `yaw_target_deg` 从使能时的实测相对角开始，在颈部到顶并预紧后以 30°/s 向 0° 移动。实测相对角绝对值小于 1°、目标相对角绝对值小于 0.2°、电机速度绝对值不超过 5°/s，三项连续满足 100 ms 才完成归位。实测角容差由 `config_infantry_tunnel.hpp` 中的 `yaw_home_tolerance_deg` 配置。

ID7 归零没有总时限。条件一直不满足时，控制器会停留在归零阶段，电机可能持续输出力矩。若机构卡住，先切断动力再检查机械阻力与零点。

**本次变更影响所有经过整机保护锁定的情况，包括遥控掉线和 GUI 急停。** 同一进程内，单靠摇杆回中不会反复使能。先排查锁定原因，确认可以重新运动，再进行以下操作。

1. 保持遥控在线，四个摇杆通道回中，S1 置中。
2. S2 置上位保持至少 0.5 秒，再回到中位保持至少 0.4 秒。满足原车自检条件后会重新使能和归位。
3. 若再次锁定，停止测试，查看 GUI 锁定提示和 NUC 终端的 `[锁定]` 行。不要调高超速阈值。断电或重启进程会清除软件锁定状态，不能替代物理急停。

## 第一轮复测

先确认归位能稳定完成。保持 B 模式静止 10 秒，再小幅左右拨杆并松杆，每次留 2 秒回稳。停止转向后再观察一次 B 到 A 切换。发现振幅快速增加、撞限位或异常发热时立即停机。保护锁定后先保留日志。

GUI 里先看「控制误差、指令力矩、力矩、电机速度」。B 模式再看「世界目标、世界 yaw、目标角速度、世界角速度」。导出 CSV 会带上在线增益、控制环状态、锁定次数、上次锁定原因和锁定时速度。锁定原因在复位后保留，以 `rearm_blocked` 判断当前是否仍被锁定。NUC 的 `build/infantry_tunnel_robot_*.csv` 也增加了 yaw 诊断字段，采样频率低于 GUI。

对比基准为 17:57:31 那份记录的前 13.67 秒保持误差 RMS 0.174°，三次较大拨杆后的超调分别为 7.10°、8.85°、7.55°。比较时尽量保持相同的姿态、负载和角度行程。优先确认切换与归位无反复锁定，再比较跟踪与超调。旧 CSV 回放只验证计算逻辑，无法预测新参数下的机械响应。
