#!/usr/bin/env python3
"""NUC local client for the supervised ID7 MIT position trial."""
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
            if time.monotonic() >= deadline:
                raise RuntimeError("等待超时，检查 S2 和控制程序")
            if line.startswith("ERR ") or (sent and line.startswith("LOCK ")):
                raise RuntimeError(line.strip())
            if line.startswith("LOCK "):
                # The server replays the previous lock event on reconnect.
                print("最近锁定记录", line.strip(), flush=True)
            if line.startswith("CH "):
                channels = line[3:].strip().split(",")
            if sent and line.strip() == "OK YPOS":
                ack = True
                print("目标已暂存。S2 保持上位至少 0.1 秒，确认旋转范围安全后 10 秒内回中位。", flush=True)
            if not line.startswith("D "):
                continue
            _, stamp, *vals = line.split()
            if len(channels) != len(vals):
                raise RuntimeError("车端通道数量不匹配")
            d = dict(zip(channels, map(float, vals)))
            if not d.get("ym_enabled"):
                raise RuntimeError("请先使用 GKD_YAW_TEST=mit 启动专用程序")
            phase = int(d["ym_phase"])
            if phase != previous:
                print(f"状态 {phase}   世界角 {d['yaw_world_deg']:+.2f}°   "
                      f"目标 {d['ym_goal_deg']:+.2f}°   可提交 {int(d['ym_ready'])}", flush=True)
                previous = phase
            if kind == "status":
                return
            if not sent:
                if not d["ym_active"] or not d["ym_ready"]:
                    raise RuntimeError("请先完成归位，摇杆回中，S1 中位、S2 上位静止后重新提交")
                sock.sendall(f"YPOS {kind.upper()} {angle:.7g} {stamp}\n".encode("ascii"))
                sent = True
                deadline = time.monotonic() + 14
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
                                  or abs(args.angle) > (3 if args.kind == "rel" else 180)):
        parser.error("请输入有效角度，世界角 ±180°，单次转角不超过 3°")
    try:
        with socket.create_connection(("127.0.0.1", 9001), timeout=2) as sock:
            try:
                run(sock, args.kind, args.angle)
            except KeyboardInterrupt:
                sock.sendall(b"YHOLD\n")
                raise SystemExit("已请求保持。请检查实车，必要时 S2 下位锁定。")
    except (OSError, ValueError, RuntimeError, KeyError) as exc:
        raise SystemExit(str(exc)) from exc


if __name__ == "__main__":
    main()
