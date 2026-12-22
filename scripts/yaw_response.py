"""Read-only ID7 release analysis for ordinary B mode. No motor or network API."""
import csv
from collections import deque
from dataclasses import dataclass
from math import isfinite, remainder


@dataclass(frozen=True)
class Release:
    t: float
    peak_rate: float
    travel: float
    error_peak: float
    rebound: float
    relative_peak: float
    settling: float | None
    length: float
    gains: tuple

    def summary(self):
        if len(self.gains) == 9:
            params = "\n".join(f"{name} PID  " + " / ".join(f"{x:g}" for x in self.gains[i:i+3])
                               for i, name in zip((0, 3, 6), ("位置", "速度", "跟随")))
        else:
            kp, ki, damping = self.gains
            params = f"Kp {kp:g}   Ki {ki:g}   阻尼 {damping:g}"
        settled = ("观察不足 2 秒" if self.length < 2 else
                   "2 秒内未回稳" if self.settling is None else f"回稳 {self.settling:.2f} s")
        return (f"{params}\n"
                f"目标行程 {self.travel:+.1f}°   峰速 {self.peak_rate:.0f}°/s\n"
                f"世界误差峰值 {self.error_peak:.2f}°\n"
                f"反向回摆 {self.rebound:.2f}°   {settled}\n"
                f"相对角峰值 {self.relative_peak:.2f}°")


class ReleaseMonitor:
    """Measure clean, one-direction commands followed by a stationary world target."""
    def __init__(self):
        self.results = deque(maxlen=30)
        self.previous = None
        self.turn = []
        self.hold = []
        self.need_neutral = True
        self.hint = "等待普通 B 模式下的转向和松杆"

    def finish(self):
        if not self.hold:
            return
        length = self.hold[-1][0] - self.hold[0][0]
        if length >= .5:
            errors = [x[1] for x in self.hold]
            # First excursion outside the noise band defines the initial side.
            side = next((1 if v > 0 else -1 for v in errors if abs(v) > .5), 0)
            last_out = max((i for i, v in enumerate(errors) if abs(v) > .5), default=-1)
            settle = None
            if last_out + 1 < len(errors):
                entry = self.hold[last_out + 1][0]
                if self.hold[-1][0] - entry >= .3:
                    settle = entry - self.hold[0][0]
            self.results.append(Release(self.hold[0][0], max(abs(v) for _, v in self.turn),
                                        self.travel, max(map(abs, errors)),
                                        max(0, max(-side*v for v in errors)),
                                        max(abs(x[2]) for x in self.hold),
                                        settle if length >= 2 else None, length, self.gains))
        self.hold = []
        self.turn = []

    def reset(self, reason):
        self.finish()
        self.need_neutral = True
        self.previous = None
        self.turn = []
        self.hint = reason

    def push(self, r):
        try:
            t = float(r.get("t", r.get("t_s")))
            target, error, rel, ch1, ch2, ch3 = values = tuple(
                float(r[k]) for k in ("yaw_world_target_deg", "yaw_error_deg", "yaw_rel_deg",
                                      "ch1", "ch2", "ch3"))
            if float(r.get("yc_enabled", 0)):
                if not float(r["yc_active"]) or float(r["yc_phase"]) not in (0, 4):
                    return self.reset("等待串级遥控转向，指定角度动作不计入松杆分析")
                rate = float(r["yc_stick_deg_s"])
                # Older cascade CSVs used a P/PI controller and lack these terms.
                gains = tuple(float(r.get(k, 0) if k in ("yaw_angle_ki", "yaw_angle_kd", "yaw_rate_kd") else r[k])
                              for k in ("yaw_angle_kp", "yaw_angle_ki", "yaw_angle_kd", "yaw_rate_kp",
                                        "yaw_rate_ki", "yaw_rate_kd", "follow_kp", "follow_ki", "follow_kd"))
            else:
                rate = float(r["yaw_target_rate_deg_s"])
                gains = tuple(float(r[k]) for k in ("yaw_pos_kp", "yaw_ki", "yaw_damp_nm_s_per_rad"))
            if not all(map(isfinite, (t, *values, rate, *gains))):
                raise ValueError
            if float(r.get("ys_enabled", 0)) or float(r.get("bench", 0)):
                return self.reset("当前为专用测试程序，请使用普通驾驶版")
            if (not float(r["yaw_world_control"]) or not float(r["armed"]) or
                    float(r.get("drive", 1)) != 1 or float(r.get("s2", 3)) != 3 or
                    float(r.get("fire", 0)) or float(r.get("rearm_blocked", 0))):
                return self.reset("等待普通 B 模式世界角闭环")
        except (ValueError, TypeError, KeyError):
            return self.reset("缺少有效的世界角、摇杆或参数数据")
        if max(abs(ch1), abs(ch2), abs(ch3)) > 35:
            return self.reset("有平移或俯仰输入，已截断本次观察")
        if self.previous is not None and (not 0 < t-self.previous[0] <= .16 or gains != self.gains):
            self.reset("数据间断或参数改变，等待下一次转向")
        self.gains = gains
        if self.need_neutral and abs(rate) > .1:
            return
        self.need_neutral = False
        if abs(rate) > .1:
            self.finish()
            if self.turn and rate*self.turn[-1][1] < 0:
                self.turn = []
            if not self.turn:
                self.travel = 0.
            if self.previous is not None:
                self.travel += remainder(target-self.previous[1], 360)
            if len(self.turn) >= 6000:
                return self.reset("连续转向过长，等待下一次转向")
            self.turn.append((t, rate))
            self.hint = "记录转向中，松杆后保持静止 2 秒"
        elif self.turn:
            if not self.hold:
                self.travel += remainder(target-self.previous[1], 360)
                if abs(self.travel) < 2 or t-self.turn[0][0] < .1:
                    return self.reset("行程过短，等待下一次转向")
                self.fixed = target
            if abs(remainder(target-self.fixed, 360)) > .05:
                return self.reset("目标角变化，等待下一次转向")
            self.hold.append((t, error, rel))
            elapsed = t-self.hold[0][0]
            self.hint = f"松杆后观察中   {elapsed:.1f} / 2 秒"
            if elapsed >= 2:
                self.finish()
                self.hint = "已记录，等待下一次转向"
        self.previous = (t, target)


if __name__ == "__main__":
    import sys
    for filename in sys.argv[1:]:
        monitor = ReleaseMonitor()
        with open(filename, encoding="utf-8-sig", newline="") as source:
            for row in csv.DictReader(source):
                monitor.push(row)
        monitor.finish()
        print(filename)
        if not monitor.results:
            print("无有效松杆段。", monitor.hint)
        for event in monitor.results:
            print(f"{event.t:.3f}s / 观察 {event.length:.2f}s", event.summary().replace("\n", "  "))
