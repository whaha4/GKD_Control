# 过洞步兵（infantry_tunnel）工控机部署

fish-NUC 使用已有的 systemd-networkd 管理 CAN_CHASSIS 和 CAN_GIMBAL，达妙 IMU 直接通过 /dev/serial/by-id 访问。进入 `~/GKD_Control` 执行 `./run.sh`，默认启动 Debug，**未连接遥控器也会自动抬颈并回正，请先清空机构运动范围。** 终端用 `Gimbal: homing`、`init finished!`、`RC: ready` 分别表示开始归位、回正完成、遥控接管，颈部到顶和低位稳定时分别打印 `UP`、`DOWN`，设备异常和恢复用英文各提示一次，详细数据写入 CSV。临时调试功率分配用 `GKD_POWER_LOG=1 ./run.sh`。启动 Release 用 `./run.sh release`。NUC 不安装下方通用服务。

正常收车按一次 Ctrl+C，保持遥控和电源在线，等待脚本退出。高位先回正再下放，低位偏航超限、反馈异常或收车超时（5 秒）直接保护失能。脚本等待电控退出后补发零电流和失能帧。

使用 Linux、systemd、udev 和 iproute2。启动脚本依赖 flock 和 can-utils 的 cansend，负责独占运行、退出时清零和失能。不要绕过脚本直接启动二进制。台架变量 GKD_WHEEL_TEST、GKD_YAW_TEST 仅供 Debug 版本使用。不要把台架版本装进自启路径。

从旧版升级时，先停用旧服务并移除旧规则，再安装新文件。新旧程序共用原进程锁，历史 CSV 仍可回放。

## 现场配置

1. 确认 gkd 用户存在，串口组为 dialout，ip 位于 /usr/sbin/ip。用 ip -details link show 分别核实 CAN_CHASSIS、CAN_GIMBAL 的实际映射和速率；模板按 1 Mbit/s 配置。若接口由其他服务管理，保留唯一管理者，不要同时启用两套初始化。模板在接口已经 up 时会拒绝重复设置波特率，不强制打断总线。
2. 保留原车创建 /dev/IMU_HERO 的 udev 规则，确保文件名排在 99-gkd-infantry_tunnel.rules 前。新机器缺少原规则时，按遥控串口实际 ID_SERIAL_SHORT 或 ID_PATH 创建独立匹配规则，指定 SYMLINK+="IMU_HERO" 和 GROUP="dialout"、MODE="0660"。不能用 ttyACM 枚举顺序推断身份。
3. 用 udevadm info -q property -n /dev/ttyACM0 查询实际设备（替换为真实节点）。核对达妙的 ID_SERIAL_SHORT 和 ID_USB_INTERFACE_NUM。模板中的 DMIMU20250212、00 来自原车 by-id 路径；换板时只修改规则。两个别名必须指向不同设备。
4. 先停止原控制进程并隔离动力。安装前核对原有规则和服务，保留备份。首次上车清空弹路、支撑车体和颈部，备好独立急停。

## 构建与安装

在目标机器仓库根目录执行，按目标架构调整二进制路径：

```sh
xmake f -m release --type=infantry_tunnel
xmake
sudo install -m 0755 build/linux/x86_64/release/infantry_tunnel /usr/local/bin/infantry_tunnel
sudo install -m 0755 run.sh /usr/local/bin/gkd-infantry_tunnel-run
sudo install -m 0644 deploy/99-gkd-infantry_tunnel.rules /etc/udev/rules.d/
sudo install -m 0644 deploy/gkd-can@.service deploy/gkd-infantry_tunnel.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo udevadm control --reload-rules
sudo systemd-analyze verify /etc/systemd/system/gkd-can@CAN_CHASSIS.service /etc/systemd/system/gkd-infantry_tunnel.service
```

在动力隔离下重新插拔两个串口或重启以应用规则。用 readlink -f 分别核对两个别名，检查 systemctl status dev-IMU_HERO.device dev-IMU_INFANTRY_TUNNEL.device。若实际机器已有 systemd 管理 CAN 的服务，请把 gkd-infantry_tunnel.service 中两个 CAN 依赖替换为现有服务名，并跳过安装 CAN 模板。

## 首次验证与停用

先手动运行 sudo systemctl start gkd-infantry_tunnel，再检查 journalctl -u gkd-infantry_tunnel -b 和 ip -details link show。确认两路 CAN 对应正确、IMU 角速度和欧拉角均持续更新，验证断流、急停和失能。DM-IMU-L1 的 USB CRC 按实机帧校验（初值 0xffff、每个字节左移 8 位、低字节在先）。若实车帧不匹配，保留原始帧并核对固件，禁止关闭校验。

仅在人工验收后使用 sudo systemctl enable gkd-infantry_tunnel。设备被拔出时服务随依赖停止，恢复后需要人工重新启动。启动超时或实例锁失败时排查设备和旧进程，不自动重启。停用用 sudo systemctl disable --now gkd-infantry_tunnel；如使用本模板且无其他消费者，再用 sudo systemctl stop gkd-can@CAN_CHASSIS gkd-can@CAN_GIMBAL 关闭总线。
## SSH 断线与重连

在 NUC 的交互式 SSH 终端运行 `cd ~/GKD_Control && ./run.sh`，脚本会使用 GNU Screen 会话 `gkd-infantry-tunnel`。也可在本机直接执行 `ssh -t fish 'cd ~/GKD_Control && ./run.sh'`。首次启动默认 Debug，指定 `./run.sh release` 可启动 Release。会话已存在时会接回原进程，不切换构建模式。

SSH 断线或按 `Ctrl+A` 再按 `D` 只会离开终端，电控仍在运行。重连后用 `screen -d -r gkd-infantry-tunnel` 只接回会话；再次执行 `./run.sh` 在没有会话时会启动电控。正常收车请在会话内按 `Ctrl+C` 并等程序退出。遥控掉线保护仍独立生效。串口终端、本地前台和 systemd 启动方式不变。

