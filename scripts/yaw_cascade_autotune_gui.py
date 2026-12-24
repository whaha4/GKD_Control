"""State machine used by the Windows scope GUI for normal cascade tuning."""

from __future__ import annotations

import json
import math
import statistics
import time
from pathlib import Path


REQUIRED = ("yaw_angle_kp", "yaw_angle_kd", "yaw_rate_kp", "yaw_rate_kd",
            "yaw_rate_ki", "follow_kp", "follow_kd", "yaw_rate_limit",
            "yaw_accel_deg_s2")


def finite(value, default=0.0):
    try:
        value = float(value)
    except (TypeError, ValueError):
        return default
    return value if math.isfinite(value) else default


def wrap(value):
    return (value + 180.0) % 360.0 - 180.0


def rms(values):
    values = list(values)
    return math.sqrt(sum(value * value for value in values) / len(values)) if values else float("inf")


def p2p(values):
    values = list(values)
    return max(values) - min(values) if values else float("inf")


def levels(base, factors, minimum=0.0):
    result = []
    for factor in factors:
        value = max(minimum, base * factor)
        if not any(abs(value - old) < 1e-7 for old in result):
            result.append(value)
    return result


def static_score(rows):
    if len(rows) < 40:
        return float("inf")
    angle = [finite(row.get("yaw_world_deg")) for row in rows]
    center = statistics.median(angle)
    error = [wrap(value - center) for value in angle]
    rate = [finite(row.get("yaw_world_rate_deg_s")) for row in rows]
    torque = [finite(row.get("yaw_tff_nm")) for row in rows]
    limited = sum(finite(row.get("yc_rel_limited")) > .5 for row in rows) / len(rows)
    return 8 * rms(error) + .25 * p2p(error) + .035 * rms(rate) + .4 * rms(torque) + 2 * limited


def motion_score(rows):
    if len(rows) < 80:
        return float("inf")
    error = [wrap(finite(row.get("yc_goal_deg", row.get("yaw_world_target_deg"))) -
                 finite(row.get("yaw_world_deg"))) for row in rows]
    rate_error = [finite(row.get("yc_rate_error_deg_s")) for row in rows]
    relative = [finite(row.get("follow_rel_deg")) for row in rows]
    torque = [finite(row.get("yaw_tff_nm")) for row in rows]
    limited = sum(finite(row.get("yc_rel_limited")) > .5 for row in rows) / len(rows)
    return rms(error) + .025 * rms(rate_error) + .10 * rms(relative) + .25 * rms(torque) + 4 * limited + .15 * p2p(error)


class CascadeAutoTune:
    """GUI-side candidate scheduler. The NUC remains the only motion loop."""

    def __init__(self, app, amplitude=30.0, period=.5):
        self.app = app
        self.amplitude = abs(float(amplitude))
        self.period = float(period)
        self.settle = 1.0
        self.static_seconds = 4.0
        self.motion_seconds = 6.0
        self.started = time.monotonic()
        self.phase = "static"
        self.done = False
        self.stopped = False
        self.start_t = 0.0
        self.collect_t = 0.0
        self.candidates = []
        self.index = 0
        self.best = {}
        self.original = {}
        self.static_results = []
        self.motion_results = []
        self.best_static = float("inf")
        self.best_motion = float("inf")
        self.initial_lock = finite(app.rows[-1].get("lock_count")) if app.rows else 0
        self.confirm_by = 0.0
        self.confirm_sent = False
        self.waiting_since = None
        self.can_confirm = False
        self.report_path = None
        self.direct = bool(app.rows and app.rows[-1].get("yc_continuous"))
        keys = [key for key in REQUIRED if not self.direct or key != "yaw_accel_deg_s2"]
        if "follow_deadband_deg" in app.wire.all_params:
            keys.remove("follow_kd")
        missing = [key for key in keys if key not in app.wire.all_params]
        if missing:
            raise ValueError("车端缺少串级参数：" + ",".join(missing))
        self.original = {key: float(app.wire.all_params[key]) for key in keys}
        self.best = dict(self.original)
        self._set_static_candidates()
        self._apply_next()

    def _set_static_candidates(self):
        kp = self.original["yaw_rate_kp"]
        kd = self.original["yaw_rate_kd"]
        self.candidates = [{"yaw_rate_kp": value, "yaw_rate_kd": d}
                           for value in levels(kp, (.7, 1.0, 1.3), .05)
                           for d in sorted(set(round(x, 7) for x in (0.0, kd, max(kd * 2, .001))))]
        self.index = 0

    def _set_motion_candidates(self):
        kp = self.original["yaw_angle_kp"]
        kd = self.original["yaw_angle_kd"]
        self.candidates = ([{"yaw_angle_kp": value, "yaw_angle_kd": kd}
                           for value in levels(kp, (.75, 1.0, 1.25), .1)] +
                          [{"yaw_angle_kp": kp, "yaw_angle_kd": value}
                           for value in sorted(set(round(x, 7) for x in (0.0, kd, kd * 2)))])
        self.index = 0

    def _set_follow_candidates(self):
        if "follow_kd" not in self.original:
            self.candidates = [{"follow_kp": v} for v in levels(self.original["follow_kp"], (1., .8, 1.2))]
            self.index = 0
            return
        kp, kd = self.original["follow_kp"], self.original["follow_kd"]
        self.candidates = [{"follow_kp": kp, "follow_kd": kd},
                           {"follow_kp": kp * .8, "follow_kd": kd},
                           {"follow_kp": kp * 1.2, "follow_kd": kd},
                           {"follow_kp": kp, "follow_kd": kd * .7},
                           {"follow_kp": kp, "follow_kd": kd * 1.3}]
        self.index = 0

    def _send_params(self, values):
        for key, value in values.items():
            if not self.app.send(f"SET {key} {float(value):.8g}"):
                raise RuntimeError("参数写入失败")

    def _apply_next(self):
        if self.index >= len(self.candidates):
            return
        candidate = self.candidates[self.index]
        self._send_params(candidate)
        self.start_t = self.app.rows[-1]["t"] if self.app.rows else 0.0
        duration = self.static_seconds if self.phase == "static" else self.motion_seconds
        self.collect_t = time.monotonic() + self.settle + duration

    def _samples(self):
        stationary = self.phase == "static"
        phases, s2 = ((0, 5), 1) if stationary else ((6,), 3)
        rows = [r for r in self.app.rows if r["t"] >= self.start_t + self.settle and
                r.get("yc_active") and r.get("yc_phase") in phases and r.get("s2") == s2]
        if len(rows) < (40 if stationary else 80):
            raise RuntimeError("有效遥测样本不足")
        return rows

    def _record(self, rows, score):
        candidate = dict(self.candidates[self.index])
        item = {"params": candidate, "score": score, "samples": len(rows)}
        if self.phase == "static":
            self.static_results.append(item)
        else:
            self.motion_results.append(item)
        return candidate

    def _advance_static(self, now):
        usable = self._samples()
        score = static_score(usable)
        candidate = self._record(usable, score)
        self.app.log(f"静止 {self.index + 1}/{len(self.candidates)} 组  score={score:.4f}")
        if score < self.best_static:
            self.best_static = score
            self.best.update(candidate)
        self.index += 1
        if self.index < len(self.candidates):
            self._apply_next()
            return
        self._send_params({"yaw_rate_kp": self.best["yaw_rate_kp"], "yaw_rate_kd": self.best["yaw_rate_kd"]})
        motion = {"yaw_rate_limit": 420.0}
        if not self.direct:
            motion["yaw_accel_deg_s2"] = 5000.0
        self._send_params(motion)
        self.best.update(motion)
        self.phase = "confirm"
        self.confirm_sent = False
        self.confirm_by = now + 10

    def _advance_motion(self):
        usable = self._samples()
        score = motion_score(usable)
        candidate = self._record(usable, score)
        self.app.log(f"{('位置环' if self.phase == 'motion' else '跟随')} "
                     f"{self.index + 1}/{len(self.candidates)} 组  score={score:.4f}")
        if score < self.best_motion:
            self.best_motion = score
            self.best.update(candidate)
        self.index += 1
        if self.index < len(self.candidates):
            self._apply_next()
            return
        if self.phase == "motion":
            self._send_params({k: self.best[k] for k in ("yaw_angle_kp", "yaw_angle_kd")})
            self.best_motion = float("inf")
            self._set_follow_candidates()
            self.phase = "follow"
            self._apply_next()
        else:
            self._finish()

    def _finish(self):
        if not self.app.send("YHOLD"):
            raise RuntimeError("保持指令发送失败")
        self._send_params(self.best)
        self.app.send("GET")
        report = {"started": time.strftime("%Y-%m-%d %H:%M:%S"),
                  "amplitude_deg": self.amplitude, "period_s": self.period,
                  "original": self.original, "best": self.best,
                  "static": self.static_results, "motion": self.motion_results}
        path = Path(__file__).resolve().parents[1] / "build" / (
            "yaw_cascade_autotune_" + time.strftime("%Y%m%d_%H%M%S") + ".json")
        try:
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8")
            self.report_path = str(path)
        except OSError:
            self.report_path = None
        self.done = True
        self.phase = "done"
        self.app.log("串级自动整定完成，已发送最佳参数，请核对读回值" +
                     (f"，结果 {path}" if self.report_path else ""))

    def stop(self, restore=True):
        if self.done or self.stopped:
            return
        self.stopped = True
        self.app.send("YHOLD")
        if restore:
            try:
                self._send_params(self.original)
                self.app.send("GET")
            except RuntimeError:
                self.app.log("整定已停止，恢复参数发送失败，请重连核对", True)
                return
        self.app.log("串级自动整定已停止" + ("，已请求恢复原参数" if restore else ""), True)

    def _confirm(self, now, live):
        phase, s2 = live.get("yc_phase"), live.get("s2")
        if not self.direct and now >= self.confirm_by:
            raise RuntimeError("等待往复就绪或 S2 确认超时")
        if self.confirm_sent and phase == 6 and s2 == 3:
            self.phase = "motion"
            self._set_motion_candidates()
            self._apply_next()
            return
        if self.direct:
            if s2 == 1 and not self.confirm_sent:
                return
            if s2 != 3 or phase not in (0, 5):
                raise RuntimeError("已退出往复准备状态")
            if self.confirm_sent or not live.get("yc_ready"):
                return
        elif s2 != 1:
            raise RuntimeError("往复确认前 S2 离开上位")
        if self.confirm_sent and phase == 1:
            if self.waiting_since is None:
                self.waiting_since = live["t"]
            if not self.can_confirm and live["t"] - self.waiting_since >= .1:
                self.can_confirm = True
                self.app.log("高速往复目标已暂存。确认安全后，只把 S2 从上位拨到中位")
            return
        if phase not in (0, 5) or self.waiting_since is not None:
            raise RuntimeError("车端已取消往复")
        if not self.confirm_sent and live.get("yc_ready"):
            if not self.app.send(f"YOSC {self.amplitude:.7g} {self.period:.7g} {live['t']:.4f}"):
                raise RuntimeError("往复请求发送失败")
            self.confirm_sent = True
            self.confirm_by = now + 10

    def tick(self, now):
        if self.done or self.stopped:
            return
        try:
            if not self.app.sock or not self.app.rows or now - self.app.last_rx > .5:
                raise RuntimeError("遥测中断")
            live = self.app.rows[-1]
            if (not live.get("yc_active") or live.get("fault") or live.get("rearm_blocked") or
                    finite(live.get("lock_count")) != self.initial_lock):
                raise RuntimeError("串级控制退出或车端锁定")
            if self.phase == "confirm":
                self._confirm(now, live)
            elif self.phase == "static":
                # S2 上拨取消旧目标后，车端以阶段 5 保持，直到接收下一条指令。
                if live.get("yc_phase") not in (0, 5) or live.get("s2") != 1:
                    raise RuntimeError("静止保持已退出")
                if now >= self.collect_t:
                    self._advance_static(now)
            else:
                if live.get("yc_phase") != 6 or live.get("s2") != 3:
                    raise RuntimeError("往复已退出")
                if now >= self.collect_t:
                    self._advance_motion()
        except RuntimeError as exc:
            self.stop()
            self.app.log(f"串级自动整定中止  {exc}", True)

    def status(self, live):
        if self.done:
            return "完成 · 请核对最佳参数读回值"
        if self.stopped:
            return "已停止 · 请核对车端参数"
        if self.phase == "static":
            return f"静止速度环 {self.index + 1}/{len(self.candidates)} 组 · S2 保持上位"
        if self.phase == "confirm":
            if self.direct:
                return "已下发往复" if self.confirm_sent else "静止筛选完成 · S2 拨到中位即开始往复"
            if self.can_confirm:
                return "高速往复已暂存 · 确认安全后只拨 S2 上位到中位"
            return "等待车端确认往复 · S2 保持上位"
        title = "位置环" if self.phase == "motion" else "底盘跟随"
        return f"{title} {self.index + 1}/{len(self.candidates)} 组 · 30° / 0.5 s"
