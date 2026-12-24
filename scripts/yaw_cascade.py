#!/usr/bin/env python3
"""NUC local client for the supervised ID7 cascaded yaw control."""
import argparse
import math
import socket
import time


def run(sock, kind, angle):
    sent = ack = False
    deadline = time.monotonic() + 3
    previous = None
    channels = []
    with sock.makefile("r", encoding="utf-8") as lines:
        for line in lines:
            if deadline is not None and time.monotonic() >= deadline:
                raise RuntimeError("等待超时，检查 S2 和控制程序")
            if line.startswith("ERR ") or (sent and line.startswith("LOCK ")):
                raise RuntimeError(line.strip())
            if line.startswith("LOCK "):
                # The server replays the previous lock event on reconnect.
                print("最近锁定记录", line.strip(), flush=True)
            if line.startswith("CH "):
                channels = line[3:].strip().split(",")
            if sent and line.strip() == "OK YGO":
                ack = True
                if "yc_continuous" in channels:
                    print("目标已接收，直接执行。Ctrl+C 可取消。", flush=True)
                else:
                    print("目标已暂存。S2 保持上位至少 0.1 秒，确认旋转范围安全后 10 秒内回中位。", flush=True)
            if not line.startswith("D "):
                continue
            _, stamp, *vals = line.split()
            if len(channels) != len(vals):
                raise RuntimeError("车端通道数量不匹配")
            d = dict(zip(channels, map(float, vals)))
            if not d.get("yc_enabled"):
                raise RuntimeError("请使用普通驾驶版串级控制，不要启用整定或单轮测试")
            phase = int(d["yc_phase"])
            if phase != previous:
                print(f"状态 {phase}   世界角 {d['yaw_world_deg']:+.2f}°   "
                      f"目标 {d['yc_goal_deg']:+.2f}°   可提交 {int(d['yc_ready'])}", flush=True)
                previous = phase
            if kind == "status":
                return
            if not sent:
                if not d["yc_active"] or not d["yc_ready"]:
                    raise RuntimeError("请完成归位并回中摇杆，S1 中位，S2 " +
                                       ("中位，提交即执行" if d.get("yc_continuous") else "上位静止后提交"))
                sock.sendall(f"YGO {kind.upper()} {angle:.7g} {stamp}\n".encode("ascii"))
                sent = True
                deadline = None if d.get("yc_continuous") else time.monotonic() + 110
            elif ack:
                if phase == 3:
                    print("已到位")
                    return
                if phase not in (1, 2):
                    raise RuntimeError("目标已取消、被接管或保护锁定")
    raise RuntimeError("NUC 连接中断，请检查实车")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("kind", choices=("status", "abs", "rel"))
    parser.add_argument("angle", nargs="?", type=float)
    args = parser.parse_args()
    if args.kind != "status" and (args.angle is None or not math.isfinite(args.angle)
                                  or abs(args.angle) > 180):
        parser.error("请输入有效角度，世界角和相对转角均为 ±180°")
    try:
        with socket.create_connection(("127.0.0.1", 9001), timeout=2) as sock:
            try:
                run(sock, args.kind, args.angle)
            except KeyboardInterrupt:
                sock.sendall(b"YHOLD\n")
                raise SystemExit("已请求保持，底盘仍可能跟随。普通驾驶时 S2 上位会启动摩擦轮，必要时使用独立急停。")
    except (OSError, ValueError, RuntimeError, KeyError) as exc:
        raise SystemExit(str(exc)) from exc


if __name__ == "__main__":
    main()
