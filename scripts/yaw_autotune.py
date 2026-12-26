#!/usr/bin/env python3
"""NUC-local, supervised auto-tuning for the normal ID7 cascade.

The running infantry_tunnel process stays in the normal cascade mode.  This helper only
uses the existing scope protocol, so it does not create another control loop.
It first compares stationary speed-loop candidates, then compares the position
and follow loop during a small 3 degree / 4 second oscillation.  Ctrl+C sends
YHOLD and restores the parameters that were present at startup.
"""

from __future__ import annotations

import argparse
import json
import math
import signal
import socket
import statistics
import threading
import time
from collections import deque
from datetime import datetime
from pathlib import Path
from typing import Callable, Iterable


class TuneError(RuntimeError):
    pass


def finite(value: object, default: float = 0.0) -> float:
    try:
        value = float(value)
    except (TypeError, ValueError):
        return default
    return value if math.isfinite(value) else default


def rms(values: Iterable[float]) -> float:
    data = list(values)
    return math.sqrt(sum(x * x for x in data) / len(data)) if data else float("inf")


def p2p(values: Iterable[float]) -> float:
    data = list(values)
    return max(data) - min(data) if data else float("inf")


def wrap_deg(value: float) -> float:
    return (value + 180.0) % 360.0 - 180.0


def levels(base: float, factors: tuple[float, ...], minimum: float = 0.0) -> list[float]:
    result = []
    for factor in factors:
        value = max(minimum, base * factor)
        if not any(abs(value - old) < 1e-7 for old in result):
            result.append(value)
    return result


class ScopeClient:
    """Reader for the line-oriented scope server, with a bounded data queue."""

    def __init__(self, host: str, port: int):
        self.sock = socket.create_connection((host, port), timeout=3)
        self.sock.settimeout(1.0)
        self.stop_event = threading.Event()
        self.condition = threading.Condition()
        self.channels: list[str] = []
        self.params: dict[str, float] = {}
        self.rows: deque[dict[str, float]] = deque(maxlen=50000)
        self.responses: deque[str] = deque(maxlen=200)
        self.last_lock = ""
        self.reader = threading.Thread(target=self._read, name="yaw-autotune-scope", daemon=True)
        self.reader.start()

    def _read(self) -> None:
        buffer = b""
        try:
            while not self.stop_event.is_set():
                try:
                    chunk = self.sock.recv(8192)
                except socket.timeout:
                    continue
                if not chunk:
                    break
                buffer += chunk
                while b"\n" in buffer:
                    raw, buffer = buffer.split(b"\n", 1)
                    line = raw.decode("utf-8", errors="replace").strip()
                    if not line:
                        continue
                    with self.condition:
                        if line.startswith("CH "):
                            self.channels = line[3:].split(",")
                        elif line.startswith("PAR "):
                            self.params = {}
                            for item in line[4:].split(","):
                                if "=" in item:
                                    key, value = item.split("=", 1)
                                    self.params[key] = finite(value, float("nan"))
                        elif line.startswith("D ") and self.channels:
                            parts = line.split()
                            if len(parts) == len(self.channels) + 2:
                                row = {"t": finite(parts[1])}
                                row.update(zip(self.channels, (finite(v) for v in parts[2:])))
                                self.rows.append(row)
                        elif line.startswith("LOCK "):
                            self.last_lock = line
                        elif line.startswith(("OK ", "ERR ")):
                            self.responses.append(line)
                        self.condition.notify_all()
        finally:
            with self.condition:
                self.condition.notify_all()

    def wait(self, predicate: Callable[[], bool], timeout: float, description: str) -> None:
        deadline = time.monotonic() + timeout
        with self.condition:
            while not predicate():
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise TuneError(f"等待超时：{description}")
                if not self.reader.is_alive():
                    raise TuneError("9001 连接中断")
                self.condition.wait(min(remaining, 0.25))

    def latest(self) -> dict[str, float]:
        with self.condition:
            return dict(self.rows[-1]) if self.rows else {}

    def rows_since(self, index: int) -> list[dict[str, float]]:
        with self.condition:
            return list(self.rows)[index:]

    def row_count(self) -> int:
        with self.condition:
            return len(self.rows)

    def command(self, command: str, expected: str, timeout: float = 3.0) -> str:
        with self.condition:
            self.responses.clear()
        self.sock.sendall((command.rstrip() + "\n").encode("ascii"))
        deadline = time.monotonic() + timeout
        with self.condition:
            while True:
                for line in list(self.responses):
                    if line.startswith("ERR "):
                        raise TuneError(line)
                    if line.startswith(expected):
                        self.responses.remove(line)
                        return line
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise TuneError(f"命令无响应：{command}")
                self.condition.wait(min(remaining, 0.25))

    def set_params(self, values: dict[str, float]) -> None:
        for key, value in values.items():
            self.command(f"SET {key} {value:.8g}", "OK SET", 3.0)

    def close(self) -> None:
        self.stop_event.set()
        try:
            self.sock.shutdown(socket.SHUT_RDWR)
        except OSError:
            pass
        try:
            self.sock.close()
        except OSError:
            pass
        self.reader.join(timeout=1.0)


def values(rows: list[dict[str, float]], key: str) -> list[float]:
    return [finite(row.get(key)) for row in rows]


def static_score(rows: list[dict[str, float]]) -> float:
    if len(rows) < 40:
        return float("inf")
    angle = values(rows, "yaw_world_deg")
    center = statistics.median(angle)
    angle_error = [wrap_deg(x - center) for x in angle]
    rate = values(rows, "yaw_world_rate_deg_s")
    torque = values(rows, "yaw_tff_nm")
    limited = sum(finite(row.get("yc_rel_limited")) > 0.5 for row in rows) / len(rows)
    # Angle is the main objective.  Rate and torque terms stop a noisy,
    # high-effort candidate from winning on a short accidental quiet interval.
    return (8.0 * rms(angle_error) + 0.25 * p2p(angle_error) +
            0.035 * rms(rate) + 0.40 * rms(torque) + 2.0 * limited)


def motion_score(rows: list[dict[str, float]]) -> float:
    if len(rows) < 80:
        return float("inf")
    error = []
    for row in rows:
        target = row.get("yc_goal_deg", row.get("yaw_world_target_deg", 0.0))
        error.append(wrap_deg(finite(target) - finite(row.get("yaw_world_deg"))))
    rate_error = values(rows, "yc_rate_error_deg_s")
    relative = values(rows, "follow_rel_deg")
    torque = values(rows, "yaw_tff_nm")
    limited = sum(finite(row.get("yc_rel_limited")) > 0.5 for row in rows) / len(rows)
    return (rms(error) + 0.025 * rms(rate_error) + 0.10 * rms(relative) +
            0.25 * rms(torque) + 4.0 * limited + 0.15 * p2p(error))


def in_trial(row, phase):
    if not row.get("yc_active"):
        return False
    if phase == 0:
        return row.get("s2") == 1 and row.get("yc_phase") in (0, 5)
    return row.get("s2") == 3 and row.get("yc_phase") == phase


def collect_window(client: ScopeClient, seconds: float, settle: float,
                   phase: int, initial_lock: float) -> list[dict[str, float]]:
    client.wait(lambda: bool(client.latest()), 3.0, "遥测")
    start = client.row_count()
    deadline = time.monotonic() + settle + seconds
    while time.monotonic() < deadline:
        row = client.latest()
        if (finite(row.get("lock_count")) != initial_lock or row.get("fault") or
                row.get("rearm_blocked")):
            raise TuneError("车端已锁定或故障，停止整定")
        if not in_trial(row, phase):
            raise TuneError("串级控制阶段或 S2 档位已改变")
        time.sleep(.02)
    rows = client.rows_since(start)
    if rows:
        cutoff = rows[0]["t"] + settle
        rows = [r for r in rows if r["t"] >= cutoff and in_trial(r, phase)]
    if len(rows) < (40 if phase == 0 else 80):
        raise TuneError("有效遥测样本不足")
    return rows


def candidate_report(name: str, candidate: dict[str, float], score: float) -> None:
    settings = ", ".join(f"{key}={value:.6g}" for key, value in candidate.items())
    print(f"{name}: {settings}  score={score:.5f}", flush=True)


def run(args: argparse.Namespace) -> int:
    client: ScopeClient | None = None
    original: dict[str, float] = {}
    best = {}
    report = {"started": datetime.now().isoformat(timespec="seconds"), "static": [], "motion": []}
    aborted = False
    success = False
    try:
        client = ScopeClient(args.host, args.port)
        client.wait(lambda: bool(client.channels and client.params and client.latest()), 5.0, "车端通道和参数")
        latest = client.latest()
        if latest.get("s2_friction_mode"):
            client.close()
            client = None
            raise TuneError("普通驾驶时 S2 上位会启动摩擦轮。串级整定请用 GKD_YAW_TEST=cascade。")
        if not finite(latest.get("yc_enabled")) or not finite(latest.get("yc_active")):
            raise TuneError("当前不是普通驾驶串级版本")
        if finite(latest.get("ys_enabled")) > 0.5 or finite(latest.get("bench")) > 0.5:
            raise TuneError("整定模式或轮台模式已开启")
        if finite(latest.get("fault")) > 0.5:
            raise TuneError("车端已有故障锁定")
        required = ("yaw_angle_kp", "yaw_angle_kd", "yaw_rate_kp", "yaw_rate_kd",
                    "yaw_rate_ki", "follow_kp")
        if "follow_deadband_deg" not in client.params:
            required += ("follow_kd",)
        missing = [key for key in required if key not in client.params]
        if missing:
            raise TuneError("车端缺少参数：" + ",".join(missing))
        original = {key: client.params[key] for key in required}
        best = dict(original)
        initial_lock = finite(latest.get("lock_count"))
        direct = bool(latest.get("yc_continuous"))
        print("静止筛选阶段保持 S1 中位、摇杆居中、S2 上位。", flush=True)
        client.wait(lambda: (lambda row: (in_trial(row, 0) and row.get("s1")==3 if direct
                                          else finite(row.get("yc_ready")) > .5) and
                             finite(row.get("s2")) == 1 and
                             all(abs(finite(row.get(f"ch{i}"))) <= 35 for i in range(4)))(client.latest()),
                    args.ready_timeout, "静止就绪")

        kp0, kd0 = original["yaw_rate_kp"], original["yaw_rate_kd"]
        kp_levels = levels(kp0, (.7, 1.0, 1.3), .05)
        kd_levels = sorted(set(round(x, 7) for x in (0.0, kd0, max(kd0 * 2.0, .001))))
        print(f"开始静止速度环筛选，共 {len(kp_levels) * len(kd_levels)} 组。", flush=True)
        static_best_score = float("inf")
        for kp in kp_levels:
            for kd in kd_levels:
                candidate = {"yaw_rate_kp": kp, "yaw_rate_kd": kd}
                client.set_params(candidate)
                rows = collect_window(client, args.static_seconds, args.settle_seconds, 0, initial_lock)
                score = static_score(rows)
                report["static"].append({"params": candidate, "score": score, "samples": len(rows)})
                candidate_report("静止", candidate, score)
                if score < static_best_score:
                    static_best_score = score
                    best.update(candidate)
                client.set_params({"yaw_rate_kp": best["yaw_rate_kp"], "yaw_rate_kd": best["yaw_rate_kd"]})
        client.set_params({"yaw_rate_kp": best["yaw_rate_kp"], "yaw_rate_kd": best["yaw_rate_kd"]})
        print(f"静止最佳：Kp={best['yaw_rate_kp']:.6g} Kd={best['yaw_rate_kd']:.6g}", flush=True)

        if direct:
            print("静止筛选完成。将 S2 拨到中位后直接开始往复。", flush=True)
            client.wait(lambda: client.latest().get("yc_ready") == 1, args.ready_timeout, "S2 中位")
        latest = client.latest()
        stamp = finite(latest.get("t"), 0.0)
        client.command(f"YOSC {args.amplitude:.6g} {args.period:.6g} {stamp:.6f}", "OK YOSC", 3.0)
        if not direct:
            client.wait(lambda: client.latest().get("yc_phase") == 1, 1.0, "车端暂存往复")
            time.sleep(.11)
            if client.latest().get("yc_phase") != 1:
                raise TuneError("往复已取消或提前确认")
            print("往复目标已暂存。确认场地和急停后，只把 S2 从上位拨到中位。", flush=True)
        client.wait(lambda: in_trial(client.latest(), 6), 10.0, "小角度往复开始")

        angle0, angled0 = original["yaw_angle_kp"], original["yaw_angle_kd"]
        motion_candidates = []
        for kp in levels(angle0, (.75, 1.0, 1.25), .1):
            motion_candidates.append({"yaw_angle_kp": kp, "yaw_angle_kd": angled0})
        for kd in sorted(set(round(x, 7) for x in (0.0, angled0, angled0 * 2.0))):
            motion_candidates.append({"yaw_angle_kp": angle0, "yaw_angle_kd": kd})
        motion_best_score = float("inf")
        print(f"开始小角度往返筛选，共 {len(motion_candidates)} 组。", flush=True)
        for candidate in motion_candidates:
            settings = {"yaw_angle_kp": best["yaw_angle_kp"] if "yaw_angle_kp" in best else angle0,
                        "yaw_angle_kd": best["yaw_angle_kd"] if "yaw_angle_kd" in best else angled0}
            settings.update(candidate)
            client.set_params(settings)
            rows = collect_window(client, args.motion_seconds, args.settle_seconds, 6, initial_lock)
            score = motion_score(rows)
            report["motion"].append({"params": settings, "score": score, "samples": len(rows)})
            candidate_report("往复", settings, score)
            if score < motion_best_score:
                motion_best_score = score
                best.update(settings)

        follow0 = original["follow_kp"]
        follow_candidates = [{"follow_kp": follow0 * scale} for scale in (1., .8, 1.2)]
        if "follow_kd" in original:
            for candidate in follow_candidates:
                candidate["follow_kd"] = original["follow_kd"]
            follow_candidates.extend({"follow_kp": follow0, "follow_kd": original["follow_kd"] * scale}
                                     for scale in (.7, 1.3))
        follow_best_score = float("inf")
        print(f"开始底盘跟随筛选，共 {len(follow_candidates)} 组。", flush=True)
        for candidate in follow_candidates:
            settings = {"yaw_angle_kp": best.get("yaw_angle_kp", angle0),
                        "yaw_angle_kd": best.get("yaw_angle_kd", angled0),
                        "yaw_rate_kp": best["yaw_rate_kp"],
                        "yaw_rate_kd": best["yaw_rate_kd"],
                        **candidate}
            client.set_params(settings)
            rows = collect_window(client, args.motion_seconds, args.settle_seconds, 6, initial_lock)
            score = motion_score(rows)
            report["motion"].append({"params": settings, "score": score, "samples": len(rows)})
            candidate_report("跟随", settings, score)
            if score < follow_best_score:
                follow_best_score = score
                best.update(candidate)

        client.command("YHOLD", "OK YHOLD", 3.0)
        client.set_params(best)
        report["best"] = best
        report["original"] = original
        report["static_score"] = static_best_score
        report["motion_score"] = min(x["score"] for x in report["motion"])
        out = Path("build") / ("yaw_autotune_" + datetime.now().strftime("%Y%m%d_%H%M%S") + ".json")
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
        print("自动整定完成，最佳参数已在线写入本次进程。", flush=True)
        print("结果文件：", out, flush=True)
        success = True
        return 0
    except KeyboardInterrupt:
        aborted = True
        print("收到 Ctrl+C，正在停止往复并恢复启动参数。", flush=True)
        return 130
    finally:
        if client is not None:
            try:
                client.command("YHOLD", "OK YHOLD", 2.0)
            except Exception:
                pass
            if aborted or not success:
                try:
                    if original:
                        client.set_params(original)
                except Exception:
                    pass
            client.close()


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=9001)
    parser.add_argument("--ready-timeout", type=float, default=60.0)
    parser.add_argument("--settle-seconds", type=float, default=1.0)
    parser.add_argument("--static-seconds", type=float, default=4.0)
    parser.add_argument("--amplitude", type=float, default=3.0)
    parser.add_argument("--period", type=float, default=4.0)
    parser.add_argument("--motion-seconds", type=float, default=8.0)
    args = parser.parse_args()
    if not (0.5 <= abs(args.amplitude) <= 180 and 0.5 <= args.period <= 120):
        parser.error("amplitude 需在 0.5..180°，period 需在 0.5..120 s")
    try:
        return run(args)
    except (TuneError, OSError) as exc:
        print(f"自动整定未完成：{exc}", flush=True)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())

