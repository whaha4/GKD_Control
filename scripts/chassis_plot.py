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


class Plot(tk.Canvas):
    def __init__(self, parent):
        super().__init__(parent, bg=DARK, height=240, width=300, highlightthickness=0)
        self.cursor = None
        self.bind("<Motion>", self.move)
        self.bind("<Leave>", lambda e: setattr(self, "cursor", None))

    def move(self, e):
        self.cursor = e.x

    def draw(self, rows, wheel, traces, seconds):
        """底盘兼容入口：channel 为 chassis_<trace><wheel>。"""
        series = [(k, TRACES[k][0], TRACES[k][1], TRACES[k][2],
                   f"chassis_{k}{wheel}", k == "tgt") for k in traces]
        self.draw_series(rows, series, seconds)

    def draw_series(self, rows, series, seconds):
        """按 series=(key, label, unit, color, channel, dashed) 绘制多单位曲线。"""
        self.delete("all")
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
            lanes.setdefault(s[2], []).append(s)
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
        for lane, (unit, items) in enumerate(lanes.items()):
            top, base = lane*lane_height+20, (lane+1)*lane_height-3
            self.create_text(14, top-7, text=unit, anchor="w",
                             font=("Consolas", -13, "bold"), fill="#c6d7ef")
            data = {s[0]: [r[s[4]] for r in rows] for s in items}
            extent = [0.0] if unit in ("m/s", "raw", "rpm") else []
            for values in data.values():
                extent.extend([min(values), max(values)])
            minimum = {"m/s": 0.05, "raw": 100, "rpm": 100, "°": 1.0,
                       "N·m": 0.2, "rad/s": 0.5}.get(unit)
            motor_angle = unit == "°" and all(s[4].startswith(("neck_", "head_")) for s in items)
            if motor_angle:
                # 编码器带机械零偏。静止时围绕当前位置显示，保留小幅跟踪误差。
                mid = (max(extent) + min(extent)) / 2
                extent.extend([mid - 0.5, mid + 0.5])
            elif minimum:
                extent.extend([-minimum, minimum])
            lo, hi = min(extent), max(extent)
            pad = max((hi-lo)*0.04, 1 if unit == "°C" else 0)
            low, high, step = scale(lo-pad, hi+pad, max(2, int((base-top)/42)))
            def y(v):
                return base - ((v/step)-low)*(base-top)/(high-low)
            for j in range(low, high+1):
                v = j*step
                self.create_line(left, y(v), right, y(v), fill=GRID if j else "#526583")
                if (base-top)/(high-low) >= 15 or j in (low, high):
                    self.create_text(left-10, y(v), anchor="e", text=f"{v:.4g}", font=MONO, fill=TICK)
            for s in items:
                key, label, _, color, _, dashed = s
                for a, b in segments:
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
                    self.create_line(points, fill=color, width=2, dash=(7, 4) if dashed else ())
                px, py = xs[-1], y(data[key][-1])
                self.create_oval(px-3, py-3, px+3, py+3, outline="", fill=color)
        if self.cursor is not None and left <= self.cursor <= xs[-1]:
            j = min(bisect_left(xs, self.cursor), len(rows)-1)
            cx = xs[j]
            self.create_line(cx, 8, cx, bottom, fill="#c1d8eb", dash=(3, 3))
            tx = cx+12 if cx < width-230 else cx-220
            self.create_rectangle(tx, 8, tx+208, 42+len(available)*22, fill="#192c44", outline="#486078")
            self.create_text(tx+12, 24, text=f"t = {times[j]:.3f} s", font=MONO, anchor="w", fill="white")
            for line, s in enumerate(available):
                key, label, unit, color, channel, _ = s
                v = rows[j][channel]
                self.create_text(tx+12, 48+line*22, text=label, fill=color,
                                 anchor="w", font=("Microsoft YaHei UI", -13))
                self.create_text(tx+195, 48+line*22, text=f"{v:.4g} {unit}", font=MONO, anchor="e", fill=color)
