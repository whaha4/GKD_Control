#!/usr/bin/env python3
"""DM-IMU-L1 只读对比，Ctrl+C 退出。"""
import math
import struct
import subprocess
import time

PORT = "/dev/serial/by-id/usb-DM-Tech_DM-IMU-L1_DMIMU20250212-if00"


def frames(buf):
    while len(buf) >= 4:
        start = buf.find(b"\x55\xaa")
        if start < 0:
            del buf[:-1]
            break
        del buf[:start]
        if len(buf) < 4:
            break
        kind = buf[3]
        size = 23 if kind == 4 else 19
        if kind not in (1, 2, 3, 4):
            del buf[0]
            continue
        if len(buf) < size:
            break
        if buf[size - 1] != 10:
            del buf[0]
            continue
        values = struct.unpack_from("<4f" if kind == 4 else "<3f", buf, 4)
        device = buf[2]
        del buf[:size]
        if not all(map(math.isfinite, values)):
            continue
        if kind == 3:
            yield device, kind, values[1]
        elif kind == 4 and 0.8 <= sum(v*v for v in values) <= 1.2:
            w, x, y, z = values
            yield device, kind, math.degrees(math.asin(max(-1, min(1, 2*(w*y-z*x)))))


def main():
    import serial
    if subprocess.run(["fuser", "-s", PORT]).returncode == 0:
        raise SystemExit("IMU 串口被占用，请先退出 bubin 或其他读串口程序。")
    buf = bytearray()
    latest = {}
    device = None
    last = time.monotonic()
    with serial.Serial(PORT, 115200, timeout=0.02, exclusive=True) as port:
        while True:
            buf.extend(port.read(port.in_waiting or 1))
            now = time.monotonic()
            for ident, kind, pitch in frames(buf):
                if device is None:
                    device = ident
                if ident == device:
                    latest[kind] = now, pitch
            if now - last < 0.1:
                continue
            last = now
            te, e = latest.get(3, (0, None))
            tq, q = latest.get(4, (0, None))
            imu = f"{e:+7.2f}°" if e is not None and now-te < 0.1 else "无 0x03 帧"
            nuc = f"{q:+7.2f}°" if q is not None and now-tq < 0.1 else "无 0x04 帧"
            delta = "—"
            if e is not None and q is not None and now-min(te, tq) < 0.1 and abs(te-tq) <= 0.02:
                delta = f"{e-q:+6.2f}°"
            print(f"IMU 欧拉角 Pitch {imu} | NUC 解算 Pitch {nuc} | 差值 {delta}", flush=True)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
    except OSError as exc:
        raise SystemExit(str(exc))
