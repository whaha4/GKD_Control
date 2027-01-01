"""Tk canvas oscilloscope. Each physical unit has its own vertical scale."""
import math
import tkinter as tk
from bisect import bisect_left
from itertools import groupby

from chassis_scope import TRACES

DARK = "#101e33"
GRID = "#25364d"
TICK = "#99aec7"
MONO = ("Consolas", -13)


def scale(lo, hi, ticks):
    if hi == lo:
        lo, hi = lo-1, hi+1
    ideal = (hi-lo) / ticks
    base = 10 ** math.floor(math.log10(ideal))
    step = next(n * base for n in (1, 2, 2.5, 5, 10) if n*base >= ideal)
    return math.floor(lo/step), math.ceil(hi/step), step


def angle_spans(values, segments):
    """Do not draw a line across the -180°/+180° boundary."""
    for start, end in segments:
        for i in range(start + 1, end):
            if abs(values[i] - values[i - 1]) > 180:
                yield start, i
                start = i
        yield start, end


def speed_scale(lo, hi, pixels, division=None, center=None):
    """Return integer grid limits and °/s per major division."""
    half = max(1, int(pixels / 48))
    if division is not None:
        anchor = round(center / division)
        return anchor - half, anchor + half, division
    mid = (lo + hi) / 2
    radius = max(.05, (hi - lo) * .54)
    return scale(mid - radius, mid + radius, max(2, int(pixels / 25)))


def clipped_paths(points, top, bottom):
    """Clip at the lane edges. Do not draw false plateaus outside the viewport."""
    path = []
    for (x0, y0), (x1, y1) in zip(points, points[1:]):
        if max(y0, y1) < top or min(y0, y1) > bottom:
            continue
        if not top <= y0 <= bottom:
            edge = top if y0 < top else bottom
            path = [(x0 + (x1 - x0) * (edge - y0) / (y1 - y0), edge)]
        elif not path:
            path = [(x0, y0)]
        if top <= y1 <= bottom:
            path.append((x1, y1))
        else:
            edge = top if y1 < top else bottom
            path.append((x0 + (x1 - x0) * (edge - y0) / (y1 - y0), edge))
            yield path
            path = []
    if len(path) > 1:
        yield path


class Plot(tk.Canvas):
    def __init__(self, parent):
        super().__init__(parent, bg=DARK, height=240, width=300, highlightthickness=0)
        self.cursor = None
        self.speed_axes = {}
        self.bind("<Motion>", self.move)
        self.bind("<Leave>", lambda e: setattr(self, "cursor", None))

    def move(self, e):
        self.cursor = e.x

    def draw(self, rows, wheel, traces, seconds):
        """底盘兼容入口：channel 为 chassis_<trace><wheel>。"""
        series = [(k, TRACES[k][0], TRACES[k][1], TRACES[k][2],
                   f"chassis_{k}{wheel}", k == "tgt") for k in traces]
        self.draw_series(rows, series, seconds)

    def draw_series(self, rows, series, seconds, *, speed_view=None, groups=None):
        """按 series=(key, label, unit, color, channel, dashed) 绘制多单位曲线。"""
        self.delete("all")
        self.speed_axes.clear()
        width, height = self.winfo_width(), self.winfo_height()
        if height < 80 or width < 150:
            return
        left, right = 90, width-27
        if not rows:
            self.create_text(width/2, height/2, text="等待遥测数据",
                             font=("Microsoft YaHei UI", -16), fill=TICK)
            return
        available = [s for s in series if len(s) >= 5 and s[4] in rows[-1]]
        if not available:
            self.create_text(width/2, height/2,
                             text="请勾选要显示的曲线" if not series else "等待遥测数据",
                             font=("Microsoft YaHei UI", -16), fill=TICK)
            return
        lanes = {}
        for s in available:
            lane = "误差" if speed_view is not None and s[0] == "rate_err" else s[2]
            lanes.setdefault(groups[s[0]] if groups else lane, []).append(s)
        end = rows[-1]["t"]
        start = max(0, end-seconds)
        rows = rows[bisect_left(rows, start, key=lambda r: r["t"]):]
        times = [row["t"] for row in rows]
        x = lambda t: left + (t-start) * (right-left) / seconds
        xs = list(map(x, times))
        # Break traces at telemetry gaps. Never connect points across a dropout.
        segments = []
        begin = 0
        for j in range(1, len(rows)):
            if times[j] - times[j-1] > 0.06:
                segments.append((begin, j))
                begin = j
        segments.append((begin, len(rows)))
        lane_height = (height-31)/len(lanes)
        bottom = height-31
        for j in range(11):
            t = start + j*seconds/10
            self.create_line(x(t), 17, x(t), bottom, fill=GRID)
            if j % 2 == 0 or width >= 880:
                self.create_text(x(t), bottom+15, text=f"{t:.1f}", fill=TICK, font=MONO)
        self.create_text(12, bottom+15, anchor="w", text="t / s", fill=TICK, font=MONO)
        for lane, (axis, items) in enumerate(lanes.items()):
            unit = items[0][2]
            top, base = lane*lane_height+(25 if groups else 20), (lane+1)*lane_height-3
            if base <= top:
                continue
            data = {s[0]: [r[s[4]] for r in rows] for s in items}
            extent = [0.0] if unit in ("m/s", "raw", "rpm") else []
            valid_diff = [bool(r.get("yc_id7_diff_valid")) for r in rows] if "id7_diff" in data else []
            for key, values in data.items():
                if groups:
                    values = [v for v in values if v is not None]
                if key == "id7_diff":
                    values = [v for v, valid in zip(values, valid_diff) if valid]
                if values:
                    extent.extend([min(values), max(values)])
            trip = rows[-1] if "velocity" in data and rows[-1].get("gui_id7_trip") else None
            if trip:
                threshold = trip["lock_yaw_trip_deg_s"]
                extent.extend([-threshold, threshold, trip["lock_yaw_velocity_deg_s"]])
            if not extent:
                extent = [0.]
            minimum = {"m/s": 0.05, "raw": 100, "rpm": 100, "°": 1.0,
                       "N·m": 0.2, "rad/s": 0.5}.get(unit)
            motor_angle = unit == "°" and all(s[4].startswith(("neck_", "head_")) for s in items)
            if motor_angle or (groups and axis in ("Yaw", "Pitch")):
                # 编码器带机械零偏。静止时围绕当前位置显示，保留小幅跟踪误差。
                mid = (max(extent) + min(extent)) / 2
                extent.extend([mid - 0.5, mid + 0.5])
            elif minimum:
                extent.extend([-minimum, minimum])
            lo, hi = min(extent), max(extent)
            pad = max((hi-lo)*0.04, 1 if unit == "°C" else 0)
            speed_lane = speed_view is not None and unit == "°/s"
            if speed_lane:
                division, center = speed_view[axis]
                if axis == "误差":
                    lo, hi = min(0, lo), max(0, hi)
                low, high, step = speed_scale(lo, hi, base-top, division, center)
                self.speed_axes[axis] = (top, base, low, high, step)
                title = "速度误差" if axis == "误差" else "角速度"
                self.create_text(left, top-10, text=f"{title}   {step:g} °/s / 格", anchor="w",
                                 font=("Microsoft YaHei UI", -11), fill="#c6d7ef")
                if min(extent) < low*step or max(extent) > high*step:
                    self.create_text(right, top-10, text="部分超出显示范围", anchor="e",
                                     font=("Microsoft YaHei UI", -11), fill="#ffbc62")
            else:
                low, high, step = scale(lo-pad, hi+pad, max(2, int((base-top)/42)))
                self.create_text(14, top-(14 if groups else 7), text=f"{axis}  {unit}" if groups else unit, anchor="w",
                                 font=("Microsoft YaHei UI" if groups else "Consolas", -13, "bold"),
                                 fill="#c6d7ef")
            def y(v):
                return base - ((v/step)-low)*(base-top)/(high-low)
            for j in range(low, high+1):
                v = j*step
                self.create_line(left, y(v), right, y(v), fill=GRID if j else "#526583")
                if (base-top)/(high-low) >= 15 or j in (low, high):
                    tick = f"{v:.7g}" if speed_lane else f"{v:.4g}"
                    self.create_text(left-10, y(v), anchor="e", text=tick, font=MONO, fill=TICK)
            for s in items:
                key, label, _, color, _, dashed = s
                spans = segments
                if key == "id7_diff" or (groups and None in data[key]):
                    validity = valid_diff if key == "id7_diff" else [v is not None for v in data[key]]
                    spans = []
                    for start_i, end_i in segments:
                        for valid, group in groupby(range(start_i, end_i), key=validity.__getitem__):
                            if valid:
                                indices = list(group)
                                spans.append((indices[0], indices[-1]+1))
                if groups and axis == "Yaw":
                    spans = angle_spans(data[key], spans)
                for a, b in spans:
                    if b-a < 2:
                        continue
                    # Keep local extrema when many samples land in one pixel.
                    indices = range(a, b)
                    if b-a > 2*(right-left):
                        out = []
                        for _, group in groupby(indices, key=lambda j: int(xs[j])):
                            g = list(group)
                            out.extend(sorted({min(g, key=data[key].__getitem__),
                                               max(g, key=data[key].__getitem__)}))
                        indices = out
                    points = [(xs[j], y(data[key][j])) for j in indices]
                    paths = clipped_paths(points, top, base) if speed_lane and division else (points,)
                    for path in paths:
                        self.create_line(path, fill=color, width=2, dash=(7, 4) if dashed else ())
                if data[key][-1] is None:
                    continue
                px, py = xs[-1], y(data[key][-1])
                if top <= py <= base and (key != "id7_diff" or valid_diff[-1]):
                    self.create_oval(px-3, py-3, px+3, py+3, outline="", fill=color)
            if trip:
                color = "#ff697e"
                for guard in (-threshold, threshold):
                    if top <= y(guard) <= base:
                        self.create_line(left, y(guard), right, y(guard), fill=color,
                                         dash=(4, 5), tags="id7_threshold")
                value = trip["lock_yaw_velocity_deg_s"]
                px, py = xs[-1], y(value)
                if top <= py <= base:
                    self.create_oval(px-5, py-5, px+5, py+5, outline="white", fill=color, tags="id7_trip")
                self.create_text(right-6, top+11, anchor="e", fill=color, font=MONO,
                                 text=f"ID7 {value:+.1f}   |   ±{threshold:g} °/s", tags="id7_label")
        if self.cursor is not None and left <= self.cursor <= xs[-1]:
            j = min(bisect_left(xs, self.cursor), len(rows)-1)
            cx = xs[j]
            self.create_line(cx, 8, cx, bottom, fill="#c1d8eb", dash=(3, 3))
            tx = cx+12 if cx < width-260 else cx-252
            self.create_rectangle(tx, 8, tx+240, 42+len(available)*22, fill="#192c44", outline="#486078")
            self.create_text(tx+12, 24, text=f"t = {times[j]:.3f} s", font=MONO, anchor="w", fill="white")
            for line, s in enumerate(available):
                key, label, unit, color, channel, _ = s
                v = rows[j][channel]
                self.create_text(tx+12, 48+line*22, text=label, fill=color,
                                 anchor="w", font=("Microsoft YaHei UI", -13))
                if v is None or (key == "id7_diff" and not rows[j].get("yc_id7_diff_valid")):
                    value = "—"
                else:
                    value = f"{v:+.3f}" if unit == "°/s" else f"{v:.4g}"
                self.create_text(tx+230, 48+line*22, text=f"{value} {unit}", font=MONO, anchor="e", fill=color)
