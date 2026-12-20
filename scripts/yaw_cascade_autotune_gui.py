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
        self.report_path = None
        missing = [key for key in REQUIRED if key not in app.wire.all_params]
        if missing:
            raise ValueError("车端缺少串级参数：" + ",".join(missing))
        self.original = {key: float(app.wire.all_params[key]) for key in REQUIRED}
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

    def _rows(self):
        return [row for row in self.app.rows if row.get("t", -1) >= self.start_t]

    def _record(self, rows, score):
        candidate = dict(self.candidates[self.index])
        item = {"params": candidate, "score": score, "samples": len(rows)}
        if self.phase == "static":
            self.static_results.append(item)
        else:
            self.motion_results.append(item)
        return candidate

    def _advance_static(self, now):
        rows = [row for row in self._rows() if row.get("yc_phase") == 0]
        usable = [row for row in rows if row.get("t", 0) >= self.start_t + self.settle]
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
        # Reproduce the user's fast 30 deg / 0.5 s run.  The normal binary
        # default is intentionally lower after a restart, so set the test
        # motion limits explicitly and keep them if the run succeeds.
        self._send_params({"yaw_rate_limit": 420.0, "yaw_accel_deg_s2": 5000.0})
        self.best.update({"yaw_rate_limit": 420.0, "yaw_accel_deg_s2": 5000.0})
        self.phase = "confirm"
        self.confirm_sent = False
        self.confirm_by = now + 10

    def _advance_motion(self):
        rows = [row for row in self._rows() if row.get("yc_phase") == 6]
        usable = [row for row in rows if row.get("t", 0) >= self.start_t + self.settle]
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
            self._set_follow_candidates()
            self.phase = "follow"
            self._apply_next()
        else:
            self._finish()

    def _finish(self):
        self.app.send("YHOLD")
        self._send_params(self.best)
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
        self.app.log("串级自动整定完成，最佳参数已写入当前进程" +
                     (f"，结果 {path}" if self.report_path else ""))

    def stop(self, restore=True):
        if self.done or self.stopped:
            return
        self.stopped = True
        self.app.send("YHOLD")
        if restore:
            try:
                self._send_params(self.original)
            except RuntimeError:
                pass
        self.app.log("串级自动整定已停止" + ("，已恢复原参数" if restore else ""), True)

    def tick(self, now):
        if self.done or self.stopped:
            return
        if not self.app.sock or not self.app.rows:
            self.stop()
            return
        live = self.app.rows[-1]
        if (live.get("fault") or live.get("rearm_blocked") or
                finite(live.get("lock_count")) != self.initial_lock):
            self.stop()
            self.app.log("检测到车端保护或锁定，自动整定已停止", True)
            return
        if self.phase == "static":
            if live.get("yc_phase") != 0 or live.get("s2") != 1:
                self.stop()
                return
            if now >= self.collect_t:
                if len([row for row in self._rows() if row.get("t", 0) >= self.start_t + self.settle]) < 40:
                    self.stop()
                    self.app.log("静止整定遥测样本不足，已停止", True)
                    return
                self._advance_static(now)
            return
        if self.phase == "confirm":
            if not self.confirm_sent:
                stamp = live.get("t", 0.0)
                if not self.app.send(f"YOSC {self.amplitude:.7g} {self.period:.7g} {stamp:.4f}"):
                    self.stop()
                    return
                self.confirm_sent = True
                self.app.log("高速往复目标已暂存。确认安全后，只把 S2 从上位拨到中位")
            if live.get("yc_phase") == 6:
                self.phase = "motion"
                self._set_motion_candidates()
                self._apply_next()
            elif now > self.confirm_by:
                self.stop()
                self.app.log("等待 S2 中位确认超时", True)
            return
        if self.phase in ("motion", "follow") and now >= self.collect_t:
            if len([row for row in self._rows() if row.get("t", 0) >= self.start_t + self.settle]) < 80:
                self.stop()
                self.app.log("往复整定遥测样本不足，已停止", True)
                return
            self._advance_motion()

    def status(self, live):
        if self.done:
            return "完成 · 最佳参数已写入当前进程"
        if self.stopped:
            return "已停止 · 原参数已恢复"
        if self.phase == "static":
            return f"静止速度环 {self.index + 1}/{len(self.candidates)} 组 · S2 保持上位"
        if self.phase == "confirm":
            return "高速往复已暂存 · 确认安全后只拨 S2 上位到中位"
        title = "位置环" if self.phase == "motion" else "底盘跟随"
        return f"{title} {self.index + 1}/{len(self.candidates)} 组 · 30° / 0.5 s"
