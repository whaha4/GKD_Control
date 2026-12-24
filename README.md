# 新步兵控制程序 · new_infantry

本分支默认构建 Linux x86_64 的 `bubin` Release。参数统一在 [config_bubin.hpp](include/configs/config_bubin.hpp) 中配置，修改后重新编译。调试工具保留在 `yaw-simple` 分支。

**实车验证仍未完成。** 当前大 Pitch 配置为 120°/s 和 1400°/s²。五组离线往返模型的触顶速度都超过 13°/s 判据，最高 27.82°/s。详见[大 Pitch 测试结果](doc/bubin_neck_chain.md)。此版本没有 GUI 远程急停，也没有摩擦轮离线使能拦截和运行时离线锁机。实车试验前须先解决机械冲击风险，准备独立断电手段和可靠防坠支撑，清空运动范围。

## 编译

在内层工程根目录使用 Xmake 和支持 C++23 的 Clang。Linux 串口库直接使用仓库内的源码。首次构建或从其他分支切换后清除旧的构建配置并重新构建，避免运行上个分支遗留的同名文件。

```bash
xmake f -c -y -m release --type=bubin
xmake build -r -j 6
```

后续修改可直接运行 `xmake`。输出为 `build/linux/x86_64/release/bubin`。运行时只需启动脚本和该可执行文件，保持目录结构，并确保系统动态库可用。无需 Windows 上位机、Python 或联网安装调参依赖。

## 运行

先检查 can0、can1、遥控器串口 `/dev/IMU_HERO` 和配置中的 DM-IMU-L1 设备路径。确认固件与硬件一致。程序使用本机 UDP 11451 接收自瞄数据，向 127.0.0.1:11453 发送姿态。当前接收回调只更新自瞄字段，不直接接管运动或发射。

```bash
./run.sh
```

脚本直接执行已编译程序。程序保留单实例检查、启动和故障提示以及正常退出处理。遥控在线、摇杆连续回中 400 ms 且 S2 不在上位等条件满足后，系统可能自动使能并归位。S2 上位是保持状态，不能视作断电。Ctrl+C 或 SIGTERM 触发程序退出流程。现场故障时优先使用独立的物理急停。

没有 TCP 9001、在线调参、自动整定、单轮测试、周期打印或整机 CSV。旧的 runmode 选项已移除，旧台架环境变量不再生效。构建优化等级与车辆运行方式相互独立。

## 控制与验证

- [Yaw 及底盘跟随](doc/yaw_cascade.md)
- [双 Pitch](doc/bubin_pitch.md)
- [大 Pitch 四状态与测试局限](doc/bubin_neck_chain.md)

```bash
bash tests/run_yaw_cascade.sh
bash tests/run_bubin_pitch.sh dynamics
```

第一条执行离线功能测试，使用模拟反馈和模拟 CAN。自瞄回环测试需要本机 UDP 11451、11453 空闲。第二条执行独立动力学回归，当前仍会报告失败。两条命令均不运行整机。
