#!/usr/bin/env python3
"""NUC 手动标定颈部 DM4340。仅查询 ID2，记录机械端点，不驱动电机。"""
import fcntl
import json
import math
import os
import select
import socket
import statistics
import struct
import sys
import termios
import time
import tty
from collections import deque
from pathlib import Path

FRAME = struct.Struct("=IB3x8s")
PMAX = 12.5
READ_PMAX = bytes.fromhex("02 00 33 15 00 00 00 00")
READ_STATE = bytes.fromhex("02 00 CC 00 00 00 00 00")


def query(bus, request):
    bus.send(FRAME.pack(0x7ff, 8, request))
    deadline = time.monotonic() + 0.04
    while True:
        left = deadline - time.monotonic()
        if left <= 0 or not select.select([bus], [], [], left)[0]:
            return None
        cid, length, data = FRAME.unpack(bus.recv(FRAME.size))
        if cid != 0x12 or length != 8:
            continue
        if request == READ_PMAX:
            if data[:4] == READ_PMAX[:4]:
                return struct.unpack_from("<f", data, 4)[0]
        elif data[0] & 15 == 2:
            status = data[0] >> 4
            if status:
                raise SystemExit(f"\nID2 状态码 {status}，未确认失能，停止采集。")
            return int.from_bytes(data[1:3], "big")


def connect(bus):
    bus.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER,
                   struct.pack("=II", 0x12, 0xc00007ff))
    bus.bind(("can1",))
    for _ in range(5):
        pmax = query(bus, READ_PMAX)
        if pmax is not None:
            if not math.isclose(pmax, PMAX, abs_tol=0.001):
                raise SystemExit(f"ID2 PMAX={pmax}，与工程的 12.5 rad 不符，停止标定。")
            return
    raise SystemExit("未读到 ID2 的 PMAX，请检查供电、can1 和反馈 ID 0x12。")


def degrees(raw):
    return math.degrees((raw * 2 / 65535 - 1) * PMAX)


def sample(window):
    if len(window) < 11 or window[-1][0] - window[0][0] < 0.49:
        return None
    raw = [r for _, r in window]
    if min(raw) == 0 or max(raw) == 65535 or degrees(max(raw)) - degrees(min(raw)) > 0.15:
        return None
    mid = statistics.median(raw)
    return {"raw": mid, "deg": round(degrees(mid), 3)}


def save(points):
    low, high = points["d"]["deg"], points["u"]["deg"]
    if high <= low:
        print("上限应大于下限，请检查方向或按 R 重采。未保存。")
        return
    result = dict(can="can1", motor_id=2, pmax_rad=PMAX, lower=points["d"],
                  upper=points["u"], travel_deg=round(high-low, 3))
    folder = Path(__file__).resolve().parents[1] / "build"
    folder.mkdir(exist_ok=True)
    path = folder / f"neck_limits_{time.strftime('%Y%m%d_%H%M%S')}_{time.time_ns()%1000000000:09d}.json"
    with path.open("x", encoding="utf-8") as out:
        json.dump(result, out, indent=2)
    print(f"实测下限 {low:+.3f}°   上限 {high:+.3f}°   行程 {high-low:.3f}°")
    print(f"已保存 {path}\n仅记录机械端点，未改控制参数。下限保护和制动余量需另行核对。")


def monitor(bus):
    print("请支撑头颈，手动轻触端点，勿硬压。稳定约 0.5 秒后按键，无需回车。")
    print("U 上限   D 下限   R 重采   Q 退出    两端采齐自动保存")
    window, points = deque(maxlen=11), {}
    previous = 0
    while True:
        start = time.monotonic()
        raw = query(bus, READ_STATE)
        now = time.monotonic()
        if raw is None or now - previous > 0.12:
            window.clear()
        previous = now
        if raw is not None:
            window.append((now, raw))
        point = sample(window)
        line = "未收到 ID2 反馈，禁止记录"
        if raw is not None:
            line = f"ID2 已失能  编码 {raw:5d}  颈角 {degrees(raw):+8.3f}°  " + ("可记录" if point else "待稳定")
        print(f"\r{line}\033[K", end="", flush=True)
        if select.select([sys.stdin], [], [], 0)[0]:
            key = os.read(sys.stdin.fileno(), 1).lower()
            if key in (b"q", b"", b"\x04"):
                return
            if key == b"r":
                points.clear()
                window.clear()
                print("\n已清空本轮采样。")
            elif key in (b"u", b"d"):
                if point is None:
                    print("\n反馈中断、接近量程边界或未稳定，请保持静止再按。")
                else:
                    points[key.decode()] = point
                    print(f"\n已记{'上' if key == b'u' else '下'}限 {point['deg']:+.3f}°")
                    if len(points) == 2:
                        save(points)
                    window.clear()
        time.sleep(max(0, start + 0.05 - time.monotonic()))


def main():
    if not sys.stdin.isatty():
        raise SystemExit("请在交互终端中运行。")
    lock_fd = os.open("/tmp/bubin_robot.lock", os.O_RDONLY | os.O_CREAT | os.O_NOFOLLOW, 0o666)
    with os.fdopen(lock_fd, "rb") as lock, socket.socket(
            socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW) as bus:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise SystemExit("infantry_tunnel 或另一标定进程正在运行，请先退出。")
        connect(bus)
        old = termios.tcgetattr(sys.stdin)
        try:
            tty.setcbreak(sys.stdin)
            monitor(bus)
        finally:
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old)
            print()


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
    except OSError as exc:
        raise SystemExit(f"\n标定失败 {exc}")
