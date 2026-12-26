#!/usr/bin/env python3
"""双 Pitch 静态标定。默认仅监听 CAN_GIMBAL，--query 仅请求反馈，--imu 加读 DM-IMU-L1。"""
import argparse
import csv
import math
import select
import socket
import struct
import subprocess
import sys
import time
from collections import deque
from contextlib import ExitStack
from pathlib import Path
from statistics import median
from typing import NamedTuple, Optional


ROOT = Path(__file__).resolve().parents[1]
IMU_PORT = "/dev/serial/by-id/usb-DM-Tech_DM-IMU-L1_DMIMU20250212-if00"
FRAME = struct.Struct("=IB3x8s")
# Master ID → 电机 ID、PMAX、VMAX、TMAX，与 include/device/dm_motor.hpp 一致。
MOTORS = {0x12: (2, 12.5, 10., 28.), 0x15: (5, 18.849, 30., 10.)}
LABEL = {"1": "颈最低", "2": "颈最高", "3": "头最低", "4": "头最高", "5": "头水平", "m": "自选点"}
KEYS = "1 颈最低 | 2 颈最高 | 3 头最低 | 4 头最高 | 5 头水平（可重复）| m 自选 | u 撤销 | p 汇总 | q 退出"
OLD_ZERO = 209.7


class Motor(NamedTuple):
    raw: int
    deg: float
    speed: float
    torque: float
    status: int


def decode(frame):
    if len(frame) != FRAME.size:
        return None
    mid, size, data = FRAME.unpack(frame)
    if mid not in MOTORS or size != 8:
        return None
    ident, pmax, vmax, tmax = MOTORS[mid]
    if data[0] & 15 != ident or (data[1] == 0 and data[2] in (0x33, 0x55, 0xAA, 0xCC)):
        return None
    p = data[1] << 8 | data[2]
    v = data[3] << 4 | data[4] >> 4
    t = (data[4] & 15) << 8 | data[5]
    return mid, Motor(p, math.degrees((2*p/65535-1)*pmax),
                      math.degrees((2*v/4095-1)*vmax), (2*t/4095-1)*tmax, data[0] >> 4)


def query_frame(ident):
    # 达妙刷新反馈，非 MIT 控制帧。永远不发送使能、失能、写零或位置指令。
    return FRAME.pack(0x7FF, 8, bytes([ident, 0, 0xCC, 0, 0, 0, 0, 0]))


def pitches(buf):
    """消费 DM-IMU-L1 主动上报，只取 0x04 的 WXYZ，角度方向与 imu.cc 一致。"""
    while len(buf) >= 4:
        start = buf.find(b"\x55\xaa")
        if start < 0:
            del buf[:-1]
            return
        del buf[:start]
        if len(buf) < 4:
            return
        kind = buf[3]
        length = 23 if kind == 4 else 19
        if kind not in (1, 2, 3, 4):
            del buf[0]
            continue
        if len(buf) < length:
            return
        if buf[length-1] != 10:
            del buf[0]
            continue
        if kind == 4:
            w, x, y, z = struct.unpack_from("<4f", buf, 4)
            if .8 <= w*w+x*x+y*y+z*z <= 1.2:
                yield math.degrees(math.asin(max(-1., min(1., 2*(w*y-z*x)))))
        del buf[:length]


class Point(NamedTuple):
    time_s: float
    neck_deg: float
    head_deg: float
    head_minus_neck_deg: float
    imu_pitch_deg: Optional[float]
    neck_raw: int
    head_raw: int
    samples: int
    diff_span_deg: float


def capture(samples, now, use_imu):
    """只统计最近连续、成对且静止的反馈，不把刷新屏幕次数当作样本数。"""
    rows = [row for row in samples if now-row[0] <= .65]
    if (len(rows) < 8 or now-rows[-1][0] > .1 or rows[-1][0]-rows[0][0] < .45 or
            any(b[0]-a[0] > .12 for a, b in zip(rows, rows[1:]))):
        raise ValueError("两轴同步反馈不足，请静止约 1 秒后再按键")
    times, neck, head, imu = zip(*rows)
    if any(m.status != 0 for m in neck+head):
        raise ValueError("电机使能或故障，禁止手动标定")
    n, h = [m.deg for m in neck], [m.deg for m in head]
    diff = [b-a for a, b in zip(n, h)]
    if (max(abs(m.speed) for m in neck+head) > 3 or
            any(max(v)-min(v) > .3 for v in (n, h, diff))):
        raise ValueError("关节仍在动或角度跳变，请固定后再测")
    if use_imu and (None in imu or max(imu)-min(imu) > .4):
        raise ValueError("IMU 数据不新鲜或不稳定，检查串口和姿态")
    return Point(times[-1], median(n), median(h), median(diff), median(imu) if use_imu else None,
                 round(median(m.raw for m in neck)), round(median(m.raw for m in head)),
                 len(rows), max(diff)-min(diff))


def angle(value):
    return "—" if value is None else f"{value:+.3f}°"


def zero_of(marks):
    values = [p.head_minus_neck_deg for k, p in marks if k == "5"]
    return median(values) if values else None


def report(marks):
    zero = zero_of(marks)
    lines = ["===== 双 Pitch 标定汇总（实测点，不写配置） ====="]
    if not marks:
        return "\n".join(lines+["尚无有效打点。"])
    for k, p in marks:
        rel = None if zero is None else zero-p.head_minus_neck_deg
        lines.append(f"{LABEL[k]}  颈 {angle(p.neck_deg)}  头 {angle(p.head_deg)}  "
                     f"头−颈 {angle(p.head_minus_neck_deg)}  相对角 {angle(rel)}  IMU {angle(p.imu_pitch_deg)}")
    missing = [LABEL[k] for k in "12534" if not any(key == k for key, _ in marks)]
    if missing:
        lines.append("待测："+"、".join(missing))
    def center(key, field):
        v = [getattr(p, field) for k, p in marks if k == key]
        return median(v) if v else None
    low, high = center("1", "neck_deg"), center("2", "neck_deg")
    lines.append(f"颈部实测下端 {angle(low)} / 上端 {angle(high)}（对照 neck_min_deg、neck_max_deg）")
    if low is not None and high is not None:
        lines.append(f"颈部跨度 {high-low:.3f}°" if low < high else "警告：颈部端点顺序异常，请核对 1、2。")
    heads = [p.head_deg for _, p in marks]
    lines.append(f"打点时头轴编码角范围 {angle(min(heads))} 至 {angle(max(heads))}（随颈高变化）")
    if zero is None:
        return "\n".join(lines+["缺少 5 水平基准，不推算相对行程。"])
    levels = [p for k, p in marks if k == "5"]
    offsets = [p.head_minus_neck_deg for p in levels]
    span = max(offsets)-min(offsets)
    lines.append(f"水平零差（仅供测量） {zero:.3f}°（相对原 {OLD_ZERO}° 变化 {zero-OLD_ZERO:+.3f}°）"
                 f"  水平点 {len(levels)} 次，极差 {span:.3f}°")
    if len(levels) == 1:
        lines.append("仅一次水平测量，建议在不同颈高复测 5。")
    if span > .5:
        lines.append("警告：不同水平点零差相差超过 0.5°，先复核装配、水平基准和编码器量程。")
    if any(p.imu_pitch_deg is not None and abs(p.imu_pitch_deg) > 1 for p in levels):
        lines.append("警告：水平点 IMU 偏差超过 1°，请核对底盘水平、头部基准及 IMU 安装。")
    down, up = center("3","head_minus_neck_deg"), center("4","head_minus_neck_deg")
    if down is not None and up is not None:
        lo, hi = zero-down, zero-up
        lines.append(f"头相对颈下端 {angle(lo)} / 上端 {angle(hi)}")
        if lo < 0 < hi:
            lines.append(f"相对跨度 {hi-lo:.3f}°，两侧较短行程 {min(-lo,hi):.3f}°（未扣制动余量）")
            if min(-lo,hi) < 20:
                lines.append("注意：本次较短行程不足 20°，IMU ±20° 不能保证头颈机械行程安全。")
        else:
            lines.append("警告：水平点不在头部上下端之间或方向异常，请复核 3、4、5。")
    return "\n".join(lines)


def run(args, stack):
    if not hasattr(socket, "AF_CAN"):
        raise SystemExit("请在 NUC 的 Linux SocketCAN 环境执行。")
    if subprocess.run(["pgrep", "-x", "infantry_tunnel|bubin"], stdout=subprocess.DEVNULL).returncode != 1:
        raise SystemExit("infantry_tunnel 正在运行或未能确认进程状态，禁止手动标定。")
    flags = Path("/sys/class/net", args.iface, "flags")
    if not flags.exists() or not int(flags.read_text(), 0) & 1:
        raise SystemExit(f"{args.iface} 不存在或未 UP，请核对云台 CAN 接口与 1 Mbps 波特率。")
    sock = stack.enter_context(socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW))
    filters = b"".join(struct.pack("=II", mid, 0xE00007FF) for mid in MOTORS)
    sock.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER, filters)
    sock.bind((args.iface,))
    port = None
    if args.imu:
        import serial
        if subprocess.run(["fuser", "-s", args.imu]).returncode != 1:
            raise SystemExit("IMU 串口占用或无法确认，请去掉 --imu 仅测编码器。")
        port = stack.enter_context(serial.Serial(args.imu, 115200, timeout=0, exclusive=True))
    import tty
    import termios
    if not sys.stdin.isatty():
        raise SystemExit("请从交互终端运行。")
    old = termios.tcgetattr(sys.stdin)
    stack.callback(termios.tcsetattr, sys.stdin, termios.TCSADRAIN, old)
    tty.setcbreak(sys.stdin.fileno())
    path = ROOT / "build" / time.strftime("pitch_calib_%Y%m%d_%H%M%S.csv")
    path.parent.mkdir(exist_ok=True)
    log = stack.enter_context(path.open("x", newline="", encoding="utf-8"))
    writer = csv.writer(log)
    writer.writerow(["key","label", *Point._fields])
    print(f"{args.iface} 颈 ID2 / 0x12，头 ID5 / 0x15。"
          + ("只发 0x7FF 状态查询。" if args.query else "纯监听，不发送 CAN 帧。"))
    print("仅在整机控制已退出、两轴已失能且机构有支撑时手动摆位。勿顶压止挡。")
    print("5 要求底盘放平，头部用水平基准对齐。每个位置静止 1 秒后按键，无需回车。")
    print("方括号为反馈原码。相对角 = 水平零差 + 颈 − 头，抬头为正。")
    print(KEYS, "\n标定点 CSV", path)
    buf, imu, imu_time = bytearray(), None, -1.
    window, pending, latest, marks = deque(maxlen=2048), {}, {}, []
    start = time.monotonic()
    show = query = 0.
    try:
        while True:
            ready, _, _ = select.select([sock, sys.stdin]+([port] if port else []), [], [], .01)
            now = time.monotonic()-start
            if port in ready:
                buf.extend(port.read(port.in_waiting or 1))
                for imu in pitches(buf):
                    imu_time = now
            if sock in ready:
                frame = decode(sock.recv(FRAME.size))
                if frame:
                    mid, motor = frame
                    latest[mid] = pending[mid] = (now, motor)
                    if motor.status:
                        raise SystemExit(f"\nID{MOTORS[mid][0]} 状态 {motor.status}，非失能，停止标定。")
                    if len(pending) == 2:
                        (tn, n), (th, h) = pending[0x12], pending[0x15]
                        if abs(tn-th) <= .020:
                            window.append((now,n,h,imu if now-imu_time <= .05 else None))
                            pending.clear()
                        else:
                            del pending[0x12 if tn<th else 0x15]
            if args.query and now >= query:
                for ident, *_ in MOTORS.values():
                    sock.send(query_frame(ident))
                query = now+.05
            if now >= show:
                if window and now-window[-1][0] <= .1:
                    _, n, h, pitch = window[-1]
                    diff = h.deg-n.deg
                    zero = zero_of(marks)
                    rel = (OLD_ZERO if zero is None else zero)-diff
                    msg = (f"颈{angle(n.deg)}[{n.raw}] 头{angle(h.deg)}[{h.raw}] "
                           f"差{angle(diff)} {'旧' if zero is None else ''}相对{angle(rel)}"
                           f" IMU{angle(pitch)}")
                else:
                    missing = [str(MOTORS[mid][0]) for mid in MOTORS if mid not in latest or now-latest[mid][0]>.1]
                    msg = "等待反馈 ID "+",".join(missing) if missing else "等待两轴同步帧"
                    if now>2:
                        msg += "，检查供电、CAN 和反馈 ID" if args.query else "，无主动上报可用 --query"
                print("\r\033[2K"+msg, end="", flush=True)
                show = now+.2
            if sys.stdin not in ready:
                continue
            key = sys.stdin.read(1).lower()
            print("\r\033[2K",end="")
            if key in ("q","", "\x04"):
                break
            if key == "u" and marks:
                print("已撤销", LABEL[marks.pop()[0]])
                writer.writerow(["u","撤销上一点"])
            elif key == "p":
                print(report(marks))
            elif key in LABEL:
                try:
                    point = capture(window, now, bool(port))
                except ValueError as exc:
                    print("未记录：", exc)
                    continue
                marks.append((key,point))
                writer.writerow([key,LABEL[key],*point])
                print(f"已记 {LABEL[key]}，{point.samples} 对采样，角差波动 {point.diff_span_deg:.3f}°")
                print(report(marks))
                window.clear()
            else:
                print(KEYS)
            log.flush()
    except KeyboardInterrupt:
        pass
    finally:
        summary = report(marks)
        print("\n"+summary, "\nCSV", path)
        path.with_suffix(".txt").write_text(summary+"\n", encoding="utf-8")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__, epilog=KEYS)
    parser.add_argument("--iface", default="CAN_GIMBAL")
    parser.add_argument("--query", action="store_true", help="无主动反馈时，20 Hz 发送 DM 状态查询 0xCC")
    parser.add_argument("--imu", nargs="?", const=IMU_PORT, metavar="PORT", help="附加 IMU 对照，默认 /dev/serial/by-id/usb-DM-Tech_DM-IMU-L1_DMIMU20250212-if00")
    try:
        with ExitStack() as stack:
            run(parser.parse_args(), stack)
    except (OSError, ImportError) as exc:
        sys.exit(f"标定中止：{exc}")
