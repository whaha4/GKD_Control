#!/usr/bin/env python3
"""GKD chassis scope for Windows / Linux. Run with Python 3.10+."""
import argparse
import csv
import queue
import socket
import threading
import time
import tkinter as tk
from collections import deque
from pathlib import Path
from tkinter import filedialog, messagebox, ttk

from chassis_scope import DEFAULTS, DM_MODULES, PARAMS, TRACES, WHEELS, Demo, Protocol, Response, number
from chassis_plot import DARK, Plot
from yaw_response import ReleaseMonitor
from yaw_link import YawLink, STOP_TEXT, read_batch
from yaw_fine import FineHistory, FineWindow, stage

BG, WHITE, INK, MUTED = "#eef2f7", "#ffffff", "#13253e", "#556980"
TEAL, PALE, RED = "#007f77", "#dff6f2", "#c73d4c"
FONT = "Microsoft YaHei UI"
MODULE_ORDER = ("chassis", "neck", "head", "trigger", "yaw", "friction")
CASCADE_KEYS = {"yaw_angle_kp", "yaw_rate_kp", "yaw_rate_ki", "yaw_rate_limit", "yaw_tau_limit"}
LEGACY_KEYS = {"yaw_pos_kp", "yaw_ki", "yaw_damp_nm_s_per_rad", "yaw_speed_deg_s", "yaw_rate_ff"}
MODULE_LABELS = {"chassis": "底盘", "neck": "颈部", "head": "头部",
                  "trigger": "拨弹", "yaw": "yaw", "friction": "摩擦"}


def font(size=14, bold=False, family=FONT):
    return (family, -size, "bold" if bold else "normal")


def box(parent, bg=WHITE, **kw):
    return tk.Frame(parent, bg=bg, **kw)


def label(parent, text, size=14, color=INK, bold=False, **kw):
    return tk.Label(parent, text=text, bg=parent["bg"], fg=color, font=font(size, bold),
                    bd=0, padx=0, pady=0, **kw)


def button(parent, text, action, bg="#e8eef5", fg=INK, **kw):
    return tk.Button(parent, text=text, command=action, bg=bg, fg=fg, bd=0, relief="flat",
                     activebackground="#c4e5e4", activeforeground=INK, cursor="hand2",
                     disabledforeground="#94a7ba", padx=12, pady=6, font=font(14, True), **kw)


def field(parent, default, width=8, dark=False):
    w = tk.Entry(parent, width=width, relief="flat", font=font(16, False, "Consolas"),
                 bg="#233752" if dark else "#f7f9fc", fg=WHITE if dark else INK,
                 insertbackground=WHITE if dark else INK, highlightthickness=1,
                 highlightbackground="#40556d" if dark else "#dbe3ed", highlightcolor=TEAL,
                 justify="center")
    w.insert(0, default)
    return w


def set_text(entry, value):
    entry.delete(0, "end")
    entry.insert(0, str(value))


class Scope:
    def __init__(self, root, host="192.168.1.10", port=9001):
        self.root = root
        root.title("GKD  |  底盘调试助手")
        root.configure(bg=BG)
        root.geometry(f"{min(1350,root.winfo_screenwidth()-32)}x{min(855,root.winfo_screenheight()-85)}")
        root.minsize(1070, 712)
        self.wheel = 0
        self.module = "chassis"
        self.dm_entries = {}
        self.dm_param_rows = {}
        self.metric_titles = []
        self.rows = deque(maxlen=6000)
        self.snapshot = None
        self.wire = Protocol()
        self.sock = self.pending = self.sim = None
        self.cascade_connected = False
        self.running = self.until = self.keep = self.last_rx = self.last_draw = 0
        self.started = False
        self.sweeping = self.sweep_ack = False
        self.fine = FineHistory()
        self.fine_window = self.fine_source = None
        self.yaw_link = None
        self.sweep_confirm_by = None
        self.sweep_trip = ""
        self.first_sweep_lock = ""
        self.s2_wait_start = None
        self.release_monitor = ReleaseMonitor()
        self.build_header(host, port)
        self.status = label(root, "", 13, MUTED, anchor="w")
        self.status.pack(side="bottom", fill="x", padx=20, pady=(6, 9))
        body = box(root, BG)
        body.pack(fill="both", expand=True, padx=16, pady=(14, 0))
        side = box(body, WHITE, width=316)
        side.pack(side="left", fill="y", padx=(0, 14))
        side.pack_propagate(False)
        self.build_controls(side)
        area = box(body, BG)
        area.pack(side="left", expand=True, fill="both")
        self.build_analysis(area)
        self.build_chart(area)
        self.demo()
        root.bind("<Escape>", lambda e: self.stop("ESC"))
        root.protocol("WM_DELETE_WINDOW", self.close)
        self.loop()

    def build_header(self, host, port):
        top = box(self.root, DARK)
        top.pack(fill="x")
        logo = tk.Canvas(top, bg=DARK, width=38, height=36, highlightthickness=0)
        logo.pack(side="left", padx=(18, 9), pady=14)
        logo.create_line(1, 19, 8, 19, 14, 5, 22, 31, 28, 13, 32, 19, 37, 19,
                         fill="#38d8c3", width=3, joinstyle="round")
        label(top, "GKD  底盘调试助手", 19, WHITE, True).pack(side="left")
        self.badge = label(top, "", 14, "#ffcd82", True)
        self.badge.pack(side="left", padx=20)
        button(top, "急停  ESTOP", self.estop, RED, WHITE).pack(side="right", padx=(14, 18))
        self.connect_btn = button(top, "连接实车", self.toggle_connection, "#35d5bf")
        self.connect_btn.pack(side="right", padx=(10, 0))
        self.port = field(top, port, 6, True)
        self.port.pack(side="right", ipady=5)
        label(top, " : ", 16, WHITE).pack(side="right")
        self.host = field(top, host, 16, True)
        self.host.pack(side="right", ipady=5)
        label(top, "TCP", 13, "#b1c5dc", True).pack(side="right", padx=9)
        self.demo_btn = button(top, "离线仿真", self.demo, "#263c57", WHITE)
        self.demo_btn.pack(side="right", padx=10)

    def build_controls(self, parent):
        bar = box(parent)
        bar.pack(fill="x", padx=12, pady=(10, 0))
        self.module_buttons = {}
        for col, key in enumerate(MODULE_ORDER):
            bar.columnconfigure(col, weight=1, uniform="module")
            b = button(bar, MODULE_LABELS[key], lambda k=key: self.set_module(k))
            b.configure(padx=2, pady=3, font=font(12, True))
            b.grid(row=0, column=col, sticky="ew", padx=1)
            self.module_buttons[key] = b
        panel = box(parent)
        panel.pack(fill="both", expand=True, padx=16, pady=(6, 10))
        self.chassis_panel = panel
        title = box(panel)
        title.pack(fill="x")
        label(title, "底盘电机", 17, bold=True).pack(side="left")
        label(title, "M3508    /    can0", 13, MUTED).pack(side="right")
        grid = box(panel)
        grid.pack(fill="x", pady=(8, 0))
        grid.columnconfigure((0, 1), weight=1, uniform="wheel")
        self.cards = []
        for i, name in enumerate(WHEELS):
            card = button(grid, name, lambda j=i: self.select(j))
            card.configure(padx=2, pady=5, justify="center", font=font(14, True))
            card.grid(row=i//2, column=(0, 1, 1, 0)[i], sticky="ew", padx=3, pady=3)
            self.cards.append(card)
        self.availability = label(panel, "", 13, TEAL, True)
        self.availability.pack(anchor="w", pady=(7, 4))
        run = box(panel)
        run.pack(fill="x")
        run.columnconfigure((0, 1), weight=1, uniform="input")
        for i, text in enumerate(("目标轮速  m/s", "时长  s")):
            label(run, text, 13, MUTED).grid(row=0, column=i, sticky="w", padx=3)
        self.speed, self.duration = field(run, "0.00"), field(run, "3.0")
        for i, w in enumerate((self.speed, self.duration)):
            w.grid(row=1, column=i, sticky="ew", padx=3, pady=4, ipady=5)
        self.start_btn = button(run, "开始测试", self.start, TEAL, WHITE)
        self.start_btn.grid(row=2, column=0, sticky="ew", padx=3, pady=4)
        button(run, "停止  Esc", self.stop, "#ffebed", RED).grid(row=2, column=1, sticky="ew", padx=3)
        self.hint = label(panel, "", 12, MUTED)
        self.hint.pack(anchor="w", pady=(3, 10))
        box(panel, "#e2e9f0", height=1).pack(fill="x")
        title = box(panel)
        title.pack(fill="x", pady=(10, 6))
        label(title, "速度环 PI", 17, bold=True).pack(side="left")
        label(title, "四轮共用", 13, MUTED).pack(side="right")
        self.entries = {}
        self.param_rows = []
        for k, (name, val, *_) in PARAMS.items():
            row = box(panel)
            self.param_rows.append(row)
            row.pack(fill="x", pady=3, expand=True)
            label(row, name, 14, MUTED).pack(side="left")
            self.entries[k] = field(row, val, 13)
            self.entries[k].pack(side="right", ipady=3)
        actions = box(panel)
        actions.pack(fill="x", pady=(7, 0))
        button(actions, "读取参数", self.read_params).pack(side="left", expand=True, fill="x", padx=(0, 5))
        self.apply_btn = button(actions, "应用参数", self.apply, PALE, TEAL)
        self.apply_btn.pack(side="right", expand=True, fill="x", padx=(5, 0))
        self.compact = None
        def resize(event):
            compact = event.height < 680
            if self.compact == compact:
                return
            self.compact = compact
            for row, entry in zip(self.param_rows, self.entries.values()):
                row.pack_configure(pady=1 if compact else 3)
                entry.pack_configure(ipady=0 if compact else 3)
            for card in self.cards:
                card.configure(pady=1 if compact else 5)
            self.hint.pack_configure(pady=(0, 2) if compact else (3, 10))
        parent.bind("<Configure>", resize)
        self.dm_panel = box(parent)
        self._build_dm_panel()
        self._style_module_buttons()

    def _style_module_buttons(self):
        for k, b in self.module_buttons.items():
            active = k == self.module
            b.configure(bg=TEAL if active else "#e8eef5", fg=WHITE if active else INK)

    def _build_dm_panel(self):
        inner = box(self.dm_panel)
        inner.pack(fill="both", expand=True, padx=16, pady=10)
        self.dm_title = label(inner, "", 17, bold=True)
        self.dm_title.pack(anchor="w")
        self.dm_sub = label(inner, "", 12, MUTED, wraplength=248, justify="left")
        self.dm_sub.pack(anchor="w", pady=(2, 4))
        self.dm_state = label(inner, "", 13, TEAL, True, anchor="w", justify="left")
        self.dm_state.pack(fill="x", pady=(0, 8))
        box(inner, "#e2e9f0", height=1).pack(fill="x")
        title = box(inner)
        title.pack(fill="x", pady=(10, 6))
        label(title, "电机参数", 17, bold=True).pack(side="left")
        label(title, "可在线调", 13, MUTED).pack(side="right")
        self.dm_param_box = box(inner)
        self.dm_param_box.pack(fill="x")
        actions = box(inner)
        actions.pack(fill="x", pady=(8, 0))
        button(actions, "读取参数", self.read_params).pack(side="left", expand=True, fill="x", padx=(0, 5))
        self.dm_apply_btn = button(actions, "应用参数", self.apply, PALE, TEAL)
        self.dm_apply_btn.pack(side="right", expand=True, fill="x", padx=(5, 0))
        self.dm_hint = label(inner, "", 12, MUTED)
        self.dm_hint.pack(anchor="w", pady=(8, 0))

    def build_dm_params(self, key):
        for w in self.dm_param_box.winfo_children():
            w.destroy()
        self.dm_entries = {}
        meta = DM_MODULES[key]
        parent = self.dm_param_box
        self.dm_param_rows = {}
        if key in ("neck", "head"):
            tabs = ttk.Notebook(parent)
            tabs.pack(fill="x")
            motion = box(tabs)
            tabs.add(motion, text="升降与联动" if key == "neck" else "位置与回平")
            if key == "neck":
                hold = box(tabs)
                tabs.add(hold, text="位置与保持")
            feedforward = box(tabs)
            tabs.add(feedforward, text="运动前馈")
        if key == "yaw":
            tabs = ttk.Notebook(parent)
            tabs.pack(fill="x")
            pages = []
            for title in ("串级", "归位", "跟随", "自动整定", "松杆分析", "目标"):
                page = box(tabs)
                tabs.add(page, text=title)
                pages.append(page)
            self.yaw_tabs = tabs
            target = pages[5]
            self.goal_status = label(target, "", 13, TEAL, True, wraplength=242, justify="left")
            self.goal_status.pack(anchor="w", pady=(7, 4))
            self.goal_numbers = label(target, "", 13, INK, justify="left")
            self.goal_numbers.pack(anchor="w", pady=3)
            row = box(target)
            row.pack(fill="x", pady=3)
            label(row, "角度 (°)   ±180", 13, MUTED).pack(side="left")
            self.goal_angle = field(row, "", 10)
            self.goal_angle.pack(side="right", ipady=3)
            row = box(target)
            row.pack(fill="x", pady=3)
            self.goal_buttons = []
            for kind, title in (("ABS", "世界角"), ("REL", "相对转角")):
                b = button(row, title, lambda k=kind: self.request_goal(k), TEAL, WHITE, state="disabled")
                b.pack(side="left", expand=True, fill="x", padx=2)
                self.goal_buttons.append(b)
            self.goal_hold = button(target, "取消目标并保持   Esc", self.stop, PALE, TEAL, state="disabled")
            self.goal_hold.pack(fill="x", pady=3)
            label(target, "S1 中位，摇杆居中，S2 上位提交。\n回中位后底盘会跟随，须备物理急停。",
                  12, RED, justify="left").pack(anchor="w", pady=4)
            panel = pages[3]
            label(pages[4], "普通 B 模式  ·  只读分析", 14, TEAL, True).pack(anchor="w", pady=6)
            self.release_hint = label(pages[4], "", 13, MUTED, wraplength=240, justify="left")
            self.release_hint.pack(anchor="w")
            self.release_result = label(pages[4], "", 13, INK, True, justify="left", wraplength=244)
            self.release_result.pack(anchor="w", pady=7)
            label(pages[4], "回稳要求世界角误差保持在 ±0.5° 内。\n请在相似行程和速度下比较。", 12,
                  MUTED, justify="left").pack(anchor="w")
            self.sweep_header = label(panel, "", 14, TEAL, True)
            self.sweep_header.pack(anchor="w", pady=3)
            self.sweep_state = label(panel, "", 14, bold=True, wraplength=244, justify="left", anchor="w")
            self.sweep_state.pack(fill="x", pady=(0, 6))
            self.sweep_rc = label(panel, "", 12, MUTED, justify="left", anchor="w")
            self.sweep_rc.pack(fill="x", pady=(0, 3))
            self.sweep_begin = button(panel, "开始整定", self.start_sweep, TEAL, WHITE)
            self.sweep_begin.configure(state="disabled")
            self.sweep_begin.pack(fill="x", pady=3)
            self.sweep_end = button(panel, "终止整定  Esc", self.stop_sweep, RED, WHITE)
            self.sweep_end.pack(fill="x", pady=3)
            button(panel, "精调排名与速度对比", self.open_fine).pack(fill="x", pady=2)
            label(panel, "中止锁定整机。支撑云台，备好断电。", 12, RED).pack(anchor="w", pady=2)
        for name, (text, default, low, high) in meta["params"].items():
            if key == "yaw":
                parent = pages[2 if name.startswith("follow_") else 1 if name.startswith("yaw_rel_") else 0]
            elif key in ("neck", "head"):
                if name.endswith(("_vel_ff", "_gravity_scale", "_accel_ff", "_friction_ff")):
                    parent = feedforward
                elif key == "neck" and (name in ("neck_pos_kp", "neck_ki", "neck_max_torque_nm",
                                                 "neck_default_gravity_nm") or name.startswith("neck_hold_")):
                    parent = hold
                else:
                    parent = motion
            row = box(parent)
            row.pack(fill="x", pady=2)
            self.dm_param_rows[name] = label(row, text, 13, MUTED)
            self.dm_param_rows[name].pack(side="left")
            entry = field(row, "", 10 if key in ("neck", "head") else 12)
            entry.pack(side="right", ipady=2)
            self.dm_entries[name] = entry
        if key in ("neck", "head"):
            label(feedforward, "MIT 速度比例控制下发的目标速度。\n估算总力矩包含驱动器的速度反馈。",
                  12, MUTED, justify="left").pack(anchor="w", pady=(7, 2))
        self.fill_dm_params()

    def fill_dm_params(self):
        if self.module not in DM_MODULES or not hasattr(self, "dm_entries"):
            return
        meta = DM_MODULES[self.module]
        values = self.wire.all_params if self.wire.all_params else {}
        if self.module == "yaw":
            self.yaw_layout(not self.sock or not values or "yaw_angle_kp" in values)
        if self.module == "neck":
            shared = self.sock and values and "neck_down_speed_deg_s" not in values
            for key in ("neck_speed_deg_s", "neck_accel_deg_s2"):
                title = meta["params"][key][0]
                self.dm_param_rows[key].configure(text=title.replace("抬升", "升降") if shared else title)
        for name, entry in self.dm_entries.items():
            _, default, _, _ = meta["params"][name]
            entry.configure(state="normal")
            if self.sock and name not in values:
                set_text(entry, "不支持" if values else "")
                entry.configure(state="disabled")
            else:
                set_text(entry, f"{values.get(name, default):g}")

    def set_module(self, key):
        if key not in MODULE_LABELS or (self.module == key and getattr(self, "module_ready", False)):
            return
        if self.sweeping:
            self.log("请先结束 yaw 整定，Esc 可立即请求锁定", True)
            return
        if self.running:
            self.stop()
        self.module = key
        self.module_ready = True
        self.analysis_title.configure(text="响应分析" if key == "chassis" else "信号读数")
        self.analysis_hint.configure(text=self.chassis_hint if key == "chassis" else
            "ID7   /   指令力矩为 MIT 前馈项   /   速度取电机反馈" if key == "yaw" else
            "实线为反馈，虚线为目标或估算值  ·  目标速度取升降规划" if key == "neck" else
            "实线为反馈，虚线为目标或估算值  ·  目标速度取指令角变化率" if key == "head" else "")
        self._style_module_buttons()
        if key == "chassis":
            self.dm_panel.pack_forget()
            self.chassis_panel.pack(fill="both", expand=True, padx=16, pady=(6, 10))
        else:
            self.chassis_panel.pack_forget()
            self.dm_panel.pack(fill="both", expand=True, padx=16, pady=(6, 10))
            meta = DM_MODULES[key]
            self.dm_title.configure(text=meta["name"])
            self.dm_sub.configure(text=meta["bus"])
            self.build_dm_params(key)
        if hasattr(self, "legend"):
            self.build_legend()
        if key == "yaw" and self.cascade_connected:
            self.show_cascade()
        if hasattr(self, "timer"):
            self.draw(time.monotonic())

    def build_legend(self):
        for w in self.legend.winfo_children():
            w.destroy()
        self.toggles, self.readings = {}, {}
        if self.module == "chassis":
            items = [(k, v[0], v[1], v[2], k in ("tgt", "meas", "err"))
                     for k, v in TRACES.items()]
        else:
            meta = DM_MODULES[self.module]
            defaults = set(meta.get("default", []))
            items = [(k, v[0], v[1], v[2], k in defaults)
                     for k, v in meta["traces"].items()]
        for j, (k, name, unit, color, checked) in enumerate(items):
            self.legend.columnconfigure(j % 3, weight=1, uniform="curve")
            row = box(self.legend)
            row.grid(row=j//3, column=j % 3, sticky="ew", padx=4, pady=2)
            self.toggles[k] = tk.BooleanVar(value=checked)
            check = tk.Checkbutton(row, variable=self.toggles[k], text=name, bg=WHITE, fg=INK,
                                   font=font(13), highlightthickness=0, cursor="hand2",
                                   activebackground=WHITE, pady=1, padx=1)
            check.pack(side="left")
            box(row, color, width=15, height=4).pack(side="left", padx=3)
            self.readings[k] = label(row, "—", 13, MUTED)
            self.readings[k].configure(font=font(13, False, "Consolas"))
            self.readings[k].pack(side="right", padx=3)

    def build_chart(self, area):
        panel = box(area)
        panel.pack(fill="both", expand=True)
        bar = box(panel)
        bar.pack(fill="x", padx=15, pady=10)
        self.title = label(bar, "", 17, bold=True)
        self.title.pack(side="left")
        self.rate = label(bar, "", 13, TEAL, True)
        self.rate.pack(side="left", padx=12)
        for name, cmd in (("导出 CSV", self.export), ("清空", self.clear), ("暂停", self.pause)):
            b = button(bar, name, cmd)
            b.pack(side="right", padx=(6, 0))
            if name == "暂停":
                self.pause_btn = b
        self.window = ttk.Combobox(bar, values=("1 s", "2 s", "5 s", "10 s", "20 s", "30 s", "60 s"),
                                   state="readonly", width=6, font=font(14))
        self.window.set("10 s")
        self.window.pack(side="right", padx=4, ipady=3)
        self.plot = Plot(panel)
        self.plot.pack(fill="both", expand=True, padx=14, side="top")
        self.s2_banner = tk.Label(self.plot, font=font(20, True), bg="#ffe4a3", fg="#622c00",
                                  justify="center", wraplength=640, padx=8, pady=10)
        self.legend = box(panel)
        self.legend.pack(side="bottom", fill="x", padx=14, pady=8, before=self.plot)
        self.toggles, self.readings = {}, {}
        self.build_legend()

    def build_analysis(self, area):
        bottom = box(area)
        bottom.pack(side="bottom", fill="x", pady=(12, 0))
        panel = box(bottom)
        panel.pack(fill="x", padx=18, pady=12)
        title = box(panel)
        title.pack(fill="x")
        self.analysis_title = label(title, "响应分析", 16, bold=True)
        self.analysis_title.pack(side="left")
        self.chassis_hint = "最近一次起速  /  含加速斜坡  /  误差带 ±5% 或 ±0.01 m/s 取较大值"
        self.analysis_hint = label(title, self.chassis_hint, 12, MUTED)
        self.analysis_hint.pack(side="right")
        metrics = box(panel)
        metrics.pack(fill="x", pady=(10, 5))
        self.metrics = []
        for j, name in enumerate(("上升时间  10–90%", "超调量", "调节时间  ≥ 250 ms", "末段平均误差  0.5 s")):
            metrics.columnconfigure(j, weight=1, uniform="metric")
            title_label = label(metrics, name, 13, MUTED)
            title_label.grid(row=0, column=j, sticky="w")
            self.metric_titles.append(title_label)
            w = label(metrics, "—")
            w.configure(font=font(22, True, "Consolas"))
            w.grid(row=1, column=j, sticky="w", pady=2)
            self.metrics.append(w)
        self.advice = label(panel, "", 13, TEAL, anchor="w", wraplength=630, justify="left")
        self.advice.pack(fill="x")

    def log(self, text, error=False):
        self.status.configure(text=text, fg=RED if error else MUTED)

    def clear(self):
        if self.sweeping:
            self.log("请先结束整定，再清空记录", True)
            return
        self.rows.clear()
        self.release_monitor = ReleaseMonitor()
        self.responses = [Response() for _ in WHEELS]
        self.snapshot = None
        self.pause_btn.configure(text="暂停")

    def pause(self):
        if self.snapshot is None:
            self.snapshot = (list(self.rows), [r.result for r in self.responses])
        else:
            self.snapshot = None
        self.pause_btn.configure(text="继续" if self.snapshot else "暂停")

    def push(self, d):
        if self.sock and not self.sim:
            self.release_monitor.push(d)
        self.rows.append(d)
        for i, r in enumerate(self.responses):
            r.push(d["t"], d[f"chassis_tgt{i}"], d[f"chassis_meas{i}"],
                   d[f"chassis_cur{i}"], self.params.get("max_out", 0))

    def select(self, wheel):
        if self.wheel == wheel:
            return
        if self.running:
            self.stop()
        self.wheel = wheel
        set_text(self.speed, "0.00")
        if self.sim and self.sim.preview:
            self.demo()

    def demo(self):
        if self.sock or self.pending:
            return
        self.clear()
        self.sim = Demo()
        self.params = self.sim.params
        self.read_params()
        self.running = 0
        set_text(self.speed, "0.00")
        for _ in range(780):
            self.push(self.sim.sample(self.wheel))
        self.next_sample = time.monotonic()
        self.badge.configure(text="●  离线仿真", fg="#ffcd82")
        self.log("离线仿真  ·  正在循环演示正反转。输入非零速度并开始测试可接管仿真，点击「离线仿真」重置。")

    def toggle_connection(self):
        if self.pending or self.sock:
            self.disconnect("已断开连接，点击「离线仿真」可查看示例")
            return
        try:
            port = int(self.port.get())
            if not 1 <= port <= 65535 or not self.host.get().strip():
                raise ValueError()
        except ValueError:
            self.log("请检查地址和端口", True)
            return
        self.sim = None
        self.running = 0
        self.sweep_trip = ""
        self.first_sweep_lock = ""
        self.s2_wait_start = None
        self.sweep_confirm_by = None
        self.clear()
        self.params = {}
        self.wire = Protocol()
        self.rx = b""
        set_text(self.speed, "0.00")
        for entry in self.entries.values():
            set_text(entry, "")
        for entry in self.dm_entries.values():
            set_text(entry, "")
        self.badge.configure(text="●  连接中", fg="#ffcd82")
        self.connect_btn.configure(text="断开")
        self.demo_btn.configure(state="disabled")
        self.log("等待车端示波器握手，请确保没有其他上位机占用端口")
        addr = (self.host.get().strip(), port)
        pending = self.pending = queue.Queue()
        def connect():
            try:
                s = socket.create_connection(addr, timeout=3)
                s.setblocking(False)
                pending.put(s)
            except (OSError, UnicodeError) as exc:
                pending.put(exc)
        threading.Thread(target=connect, daemon=True).start()

    stop_log = Path(__file__).resolve().parents[1] / "build" / "yaw_stop.log"

    def save_yaw_stop(self):
        # Disk I/O happens on Tk only after keepalives have stopped.
        event = self.yaw_link.take_event() if self.yaw_link else None
        if not event:
            return
        stamp, remote, rx, ui, timing, reason, text = event
        when = time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(stamp))
        try:
            self.stop_log.parent.mkdir(parents=True, exist_ok=True)
            with self.stop_log.open("a", encoding="utf-8") as out:
                out.write(f"{when}  {reason} {text}  t={remote:.4f}  "
                          f"rx_gap_ms={rx*1000:.0f}  ui_gap_ms={ui*1000:.0f}  {timing}\n")
        except OSError as exc:
            self.log(f"无法写入中止记录  {exc}", True)

    def disconnect(self, msg, error=False, reason="DISCONNECT"):
        if self.yaw_link:
            self.yaw_link.close(reason)
            self.save_yaw_stop()
            self.yaw_link = None
        elif self.sock:
            if self.running or self.sweeping:
                try:
                    self.sock.sendall(b"YSTOP\n" if self.sweeping else b"WSTOP\n")
                except OSError:
                    pass
            self.sock.close()
        if self.sweeping and self.rows and self.rows[-1].get("ys_fine"):
            self.fine.status = "连接中断，请检查实车停止状态"
        self.sweeping = self.sweep_ack = False
        self.sock = self.pending = None
        self.cascade_connected = False
        self.running = 0
        self.badge.configure(text="●  未连接", fg="#ffcd82")
        self.connect_btn.configure(text="连接实车")
        self.demo_btn.configure(state="normal")
        self.log(msg, error)

    def send(self, line):
        if self.sock:
            try:
                if self.yaw_link:
                    self.yaw_link.send(line)
                else:
                    self.sock.sendall((line+"\n").encode("ascii"))
                return True
            except OSError as exc:
                self.disconnect(f"发送失败，已断开连接  {exc}", True)
        return False

    def batches(self):
        if self.yaw_link:
            yield from self.yaw_link.drain()
            return
        for _ in range(4):
            try:
                self.rx, batch = read_batch(self.sock, self.wire, self.rx)
            except BlockingIOError:
                return
            yield batch

    def receive(self, now):
        if self.pending:
            try:
                s = self.pending.get_nowait()
            except queue.Empty:
                return
            self.pending = None
            if isinstance(s, Exception):
                self.disconnect(f"连接失败  {s}", True)
                return
            self.sock, self.last_rx = s, now
        if not self.sock:
            return
        try:
            for received, batch in self.batches():
                for line, d in batch:
                    if d:
                        if d.get("yc_enabled") and not self.cascade_connected:
                            self.cascade_connected = True
                            if self.module == "yaw":
                                self.show_cascade()
                        if not self.rows:
                            self.badge.configure(text="●  实车在线", fg="#39e4c3")
                            self.log("已连接世界角串级控制。yaw → 目标可指定角度，Esc 请求保持。" if d.get("yc_enabled")
                                     else "已接入旧版整定模式，结果不适用于串级控制。" if d.get("ys_enabled")
                                     else "已连接普通驾驶版 · 松杆分析只读取数据，不会自动试参。" if self.module == "yaw" and not d.get("bench")
                                     else "已接入车端。单轮测试前请架空四轮，保持遥控在线、摇杆居中。")
                        if (d.get("rearm_blocked") and not (d.get("ys_enabled") and d.get("ys_phase") == 0)
                                and (not self.rows or not self.rows[-1].get("rearm_blocked"))):
                            self.log("保护锁定  ·  " + (d.get("last_lock_reason") or "请检查 NUC 日志"), True)
                        if d.get("ys_phase") == 1 and d.get("s2") == 1 and d.get("rc_ok"):
                            if self.s2_wait_start is None:
                                self.s2_wait_start = d["t"]
                        elif d.get("ys_phase") != 4:
                            self.s2_wait_start = None
                        if d.get("ys_enabled"):
                            d.setdefault("gui_stop_reason", "")
                        if d.get("ys_phase") == 4 and not self.sweep_trip:
                            self.first_sweep_lock = d.get("last_lock_reason") or "整定锁定"
                            if d.get("gui_stop_reason") and not d.get("ys_stop_detail"):
                                self.first_sweep_lock += " · 本机记录：" + d["gui_stop_reason"]
                            if ("等待确认超时" in self.first_sweep_lock and self.s2_wait_start is not None
                                    and d["t"] - self.s2_wait_start >= 9.7):
                                self.first_sweep_lock = "确认超时 · 10 秒内未收到 S2 中位"
                            self.sweep_trip = (self.trip_snapshot(d) if self.rows and
                                               self.rows[-1].get("ys_phase") in (1, 2) else "请查看 NUC 日志")
                        self.push(d)
                        if self.sweep_ack and d.get("ys_fine") and (self.sweeping or
                                (d.get("ys_phase") == 4 and len(self.fine.results) < 20)):
                            if d.get("ys_phase") == 4:
                                self.fine.push(dict(d, last_lock_reason=self.first_sweep_lock))
                            else:
                                self.fine.push(d)
                        self.last_rx = received
                        if self.sweeping and d.get("ys_phase") in (3, 4) and self.sweep_ack:
                            self.sweeping = False
                            if d["ys_phase"] == 3 and d.get("ys_fine"):
                                self.log(self.fine.status)
                            elif d["ys_phase"] == 3:
                                self.log(f"9 组完成 · 建议 Kp {d['ys_kp']:g}，阻尼 {d['ys_damp']:g} · 已恢复原参数")
                            else:
                                self.log("整定已中止 · " + self.first_sweep_lock + "。检查现场后重启专用程序。", True)
                        if self.running:
                            if d.get("wheel_index", -1) == self.wheel:
                                self.started = True
                            elif self.started:
                                self.running = 0
                                self.log("测试已停止，请检查车端状态和曲线")
                    elif line.startswith("PAR "):
                        self.params = self.wire.params
                        self.fill_params()
                        if self.rows:
                            self.log("已从车端读回当前参数")
                    elif line in ("OK YSTART", "OK YFSTART", "OK YFINE") and self.sweeping:
                        self.sweep_ack = True
                        self.log("等待现场确认 · 10 秒内将 S2 从上位拨到中位，随后保持不动")
                    elif line == "OK YGO":
                        self.log("目标已暂存。S2 上位保持 0.1 秒以上，确认安全后 10 秒内回中位。")
                    elif line == "OK YHOLD":
                        self.log("已请求保持当前角度。底盘仍可能跟随，检查实际转速。")
                    elif line == "OK YSTOP":
                        self.log("已收到中止请求回执，请核对锁定状态和实际转速", True)
                    elif line == "ERR yaw inactive" and self.sweeping and self.sweep_ack:
                        # The last keepalive may cross the final trial boundary.
                        # Only the NUC's done/aborted frame can declare the outcome.
                        self.log("正在核对车端结束状态")
                    elif line.startswith("ERR "):
                        if line == "ERR stale yaw telemetry":
                            line = "遥测时间戳过期或无效，请检查网络延迟"
                        if self.sweeping:
                            self.sweeping = False
                            self.fine.status = "车端拒绝指令 · " + line
                        if self.running:
                            self.stop()
                        self.log(f"车端拒绝指令  {line}", True)
                    elif line in ("OK ESTOP", "OK WSTOP"):
                        self.log(f"车端已确认  {line}，请核对实际转速")
            if now-self.last_rx > (0.5 if self.rows or self.running else 3):
                raise OSError("遥测超时")
            self.save_yaw_stop()
            if (self.sweeping and self.yaw_link and self.yaw_link.reason
                    and self.yaw_link.reason != "LOCK"):
                self.sweeping = False
                self.fine.status = "已请求停止 · " + STOP_TEXT[self.yaw_link.reason]
                self.log(self.fine.status + "，请核对车端锁定状态", True)
            if self.running and now >= self.keep:
                if now >= self.until or now-self.last_rx > 0.16:
                    self.stop()
                else:
                    if self.rows:
                        self.send(f"WKEEP {self.rows[-1]['t']:.4f}")
                    self.keep = now + 0.08
        except (OSError, ValueError) as exc:
            self.disconnect(f"连接中断  {exc}", True)

    def fill_params(self):
        for k, entry in self.entries.items():
            set_text(entry, f"{self.params[k]:g}")
        if self.module in DM_MODULES:
            self.fill_dm_params()

    def read_params(self):
        if self.sim:
            self.fill_params()
        elif self.sock:
            self.send("GET")

    def apply(self):
        if self.sweeping or (self.sock and self.rows and self.rows[-1].get("ys_enabled")):
            self.log("自动整定台架禁用手动写参", True)
            return
        if self.running:
            return
        if self.module != "chassis":
            meta = DM_MODULES[self.module]
            if self.sim:
                self.log("离线仿真只演示底盘；达妙电机参数请连接实车后修改", True)
                return
            if not (self.sock and self.wire.all_params):
                self.log("尚未读回车端参数", True)
                return
            try:
                changes = []
                for name, (text, _, low, high) in meta["params"].items():
                    if self.module == "yaw" and name in (LEGACY_KEYS if self.cascade_connected else CASCADE_KEYS):
                        continue
                    if name not in self.wire.all_params:
                        continue
                    value = number(self.dm_entries[name].get(), low, high, text)
                    current = self.wire.all_params.get(name)
                    if current is None or abs(value - current) > 1e-9:
                        changes.append(f"SET {name} {value:.9g}")
            except (KeyError, ValueError) as e:
                self.log(str(e), True)
                return
            if not changes:
                self.log("参数没有变化")
                return
            if not messagebox.askokcancel("确认写入实车",
                    "以下更改立即影响 " + meta["name"] + "，重启后复原。\n\n" + "\n".join(changes)):
                return
            if self.send("\n".join(changes + ["GET"])):
                self.log("已发送设置，等待读回")
            return
        if not self.params:
            return
        try:
            values = {k: number(self.entries[k].get(), low, high, label)
                      for k, (label, _, low, high) in PARAMS.items()}
        except ValueError as e:
            self.log(str(e), True)
            return
        if self.sim:
            if self.sim.preview:
                self.sim.stop()
            self.params.update(values)
            self.log("仿真参数已更新，输入速度后开始测试")
        elif self.sock:
            changes = [f"SET chassis_{k} {v:.9g}" for k, v in values.items() if v != self.params[k]]
            if changes and not messagebox.askokcancel("确认写入实车", "以下更改立即影响四个车轮，重启后复原。\n\n" +
                                                      "\n".join(changes)):
                return
            if self.send("\n".join(changes + ["GET"])):
                self.log("已发送设置，等待读回")

    def ready(self):
        return bool(self.sim or (self.sock and self.params and self.rows
                    and self.rows[-1].get("bench") and self.rows[-1].get("wheel_ready")
                    and time.monotonic() - self.last_rx < 0.15))

    def start(self):
        if self.running or not self.ready():
            return
        try:
            limit = min(0.7, self.params["max_wheel_mps"])
            speed = number(self.speed.get(), -limit, limit, "目标轮速")
            duration = number(self.duration.get(), 0.2, 10, "时长")
            if abs(speed) < 0.01:
                raise ValueError("请输入绝对值至少为 0.01 m/s 的轮速，停止请按 Esc")
        except ValueError as e:
            self.log(str(e), True)
            return
        if self.snapshot:
            self.pause()
        if self.sim:
            if self.sim.preview:
                self.sim = Demo()
                self.sim.params = self.params
                self.clear()
                self.sim.stop()
                for _ in range(20):
                    self.push(self.sim.sample(self.wheel))
            self.sim.run(self.wheel, speed, duration)
        else:
            if not messagebox.askokcancel("开始单轮测试",
                    f"{WHEELS[self.wheel]}    {speed:+.3f} m/s    {duration:g} s\n\n"
                    "确认底盘已可靠架空，人员远离车轮，遥控器在手。"):
                return
            self.receive(time.monotonic())
            if not self.ready() or not self.send(
                    f"WHEEL {self.rows[-1]['t']:.4f} {self.wheel} {speed:.9g} {round(duration*1000)}"):
                self.log("测试未启动，请检查连接和遥控状态", True)
                return
        self.started = False
        self.running = 1
        self.until = time.monotonic()+duration
        self.keep = time.monotonic()+0.08
        self.log(f"{WHEELS[self.wheel]}  ·  请求 {speed:+.3f} m/s，持续 {duration:g} s。Esc 停止，暂停波形不停止电机。")

    def open_fine(self):
        if self.fine_window is None:
            self.fine_window = FineWindow(self)
        self.fine_window.win.deiconify()
        self.fine_window.win.lift()
        self.fine_window.refresh(time.monotonic())

    def can_fill_fine(self):
        if not (self.module == "yaw" and self.fine.recommendation and self.sock and
                self.rows and not self.sweeping and time.monotonic()-self.last_rx < .15):
            return False
        d = self.rows[-1]
        try:
            peer = self.sock.getpeername()
        except OSError:
            return False
        return (peer == self.fine_source and d.get("ys_enabled") == 0 and not d.get("yc_enabled") and
                d.get("bench") == 0 and d.get("armed") == 0 and not d.get("drive") and
                not d.get("fault") and all(k in self.wire.all_params for k in self.fine.recommendation))

    def fill_recommendation(self):
        if not self.can_fill_fine():
            return
        self.fill_dm_params()
        for k, v in self.fine.recommendation.items():
            set_text(self.dm_entries[k], f"{v:g}")
        self.dm_param_box.winfo_children()[0].select(0)
        self.fine_window.win.withdraw()
        self.log("已填入复测推荐值，尚未发送。保持未使能，核对后点击应用参数。")

    def start_sweep(self):
        if self.sweeping or not self.sock or self.sim or self.running or self.module != "yaw":
            return
        follow = bool(self.rows and self.rows[-1].get("ys_follow"))
        fine = bool(self.rows and self.rows[-1].get("ys_fine"))
        warning = ("联动模式会驱动四个车轮，底盘将跟随旋转！确认在限定旋转、限制平移的安全测试场地，"
                   if follow else "单轴模式，确认已固定车架，")
        if fine:
            warning = ("精调约 148 秒。先走 3° 往返，再进行 20 组 43° 往返，目标 20°/s。"
                       "四轮接地跟随，实际行程可能超出目标。确认旋转空间和线缆余量，限制平移，")
        peer = self.sock
        if not messagebox.askokcancel("ID7 整定", warning + "支撑云台防失能下落，"
                "隔离发射机构和人员，备好物理断电。\n\n点确定后仍需遥控确认。看到黄色倒计时后，"
                "10 秒内再次把 S2 从上位拨到中位，拨到中位就会开始运动。"
                "\n双手松开两根摇杆，运动由程序自动完成。\n动摇杆会触发锁定。运行中拨 S2 至上位或按 Esc 可中止。"
                + ("关闭排名窗口也会中止精调。" if fine else ""), default="cancel"):
            return
        now = time.monotonic()
        # Native Windows dialogs may have blocked Tk's receive callbacks.
        # Drain pending frames once; the NUC still validates its own timestamp.
        if self.sock is peer and now - self.last_rx >= .12:
            self.receive(now)
        live = self.rows[-1] if self.rows else {}
        if not (self.sock and self.sock is peer and live.get("ys_enabled") and live.get("ys_ready") and
                bool(live.get("ys_fine")) == fine and
                bool(live.get("ys_follow")) == follow and now-self.last_rx < .12):
            self.log("台架未就绪或遥测过期，未启动", True)
            return
        if self.snapshot:
            self.pause()
        op = "YFINE" if fine else "YFSTART" if follow else "YSTART"
        if fine:
            self.fine = FineHistory()
            self.fine_source = self.sock.getpeername()
        self.save_yaw_stop()
        self.sweep_deadline = now + (164 if fine else 68)
        try:
            if not self.yaw_link:
                self.yaw_link = YawLink(self.sock, self.wire, self.rx)
                self.rx = b""
            self.yaw_link.begin(op, live, self.last_rx, self.sweep_deadline)
        except OSError as exc:
            self.disconnect(f"整定通信失败  {exc}", True)
        except ValueError as exc:
            self.log(str(exc), True)
        else:
            self.sweeping, self.sweep_ack = True, False
            self.sweep_confirm_by = now + 10
            self.sweep_trip = ""
            self.first_sweep_lock = ""
            self.s2_wait_start = None
            self.log("已请求整定，等待车端确认")

    def stop_sweep(self, reason="BUTTON"):
        self.sweeping = False
        if self.send("YSTOP " + reason if self.yaw_link else "YSTOP"):
            msg = "已请求停止 · " + STOP_TEXT[reason] + "，请核对车端锁定状态"
            if self.rows and self.rows[-1].get("ys_fine"):
                self.fine.status = msg
            self.log(msg, True)

    @staticmethod
    def trip_snapshot(live):
        positions = {1: "上", 2: "下", 3: "中"}
        channels = [live.get(f"ch{i}", 0) for i in range(4)]
        i = max(range(4), key=lambda n: abs(channels[n]))
        return (f"锁定帧 S2 {positions.get(live.get('s2'), '?')}位 · "
                f"ch{i} {channels[i]:+.0f}" + (" 超出 ±35" if abs(channels[i]) > 35 else ""))

    def confirmation_prompt(self, now):
        live = self.rows[-1] if self.rows else {}
        if not (self.sock and live.get("ys_enabled") and live.get("ys_phase") == 1):
            return ""
        left = (self.sweep_confirm_by or 0) - now
        if not (self.sweeping and self.sweep_ack and left > 0 and now - self.last_rx < .15
                and live.get("rc_ok") and live.get("s1") == 3 and live.get("s2") == 1
                and all(abs(live.get(f"ch{i}", 0)) <= 35 for i in range(4))):
            return "正在核对车端状态，请勿拨动开关"
        return (f"等待遥控确认   ·   约剩 {left:.1f} 秒\n"
                "确认安全后，只拨 S2 上位 → 中位，即将运动\n"
                "保持 S1 中位、摇杆居中。按 Esc 可中止")

    def sweep_display(self, live):
        phase = live.get("ys_phase")
        online = bool(self.sock and live.get("ys_enabled"))
        positions = {1: "上", 2: "下", 3: "中"}
        s1, s2 = (positions.get(live.get(k), "?") for k in ("s1", "s2"))
        axes = [live.get(f"ch{i}", 0) for i in range(4)]
        moved = any(abs(x) > 35 for x in axes)
        rc = f"S1 {s1}位    S2 {s2}位    " + ("摇杆偏离" if moved else "摇杆居中")
        rc += "\nch0–3    " + "    ".join(f"{v:+.0f}" for v in axes)
        if not live.get("rc_ok"):
            rc = "遥控信号无效，请检查遥控器"
        self.sweep_rc.configure(text=rc if online else "", fg=RED if moved or not live.get("rc_ok") else TEAL)
        ready = bool(self.sock and live.get("ys_ready") and not self.sweeping)
        self.sweep_end.configure(state="normal" if self.sock and
                                 (self.sweeping or phase in (1, 2)) else "disabled")
        follow = self.sock and live.get("ys_follow")
        fine = self.sock and live.get("ys_fine")
        self.sweep_header.configure(text="精调 · 43° 往返 / 20 组 / 约 148 秒" if fine else
                                   "ID7  ·  ±3°  /  9 组  /  约 54 秒" if online else "ID7  ·  等待专用模式")
        self.sweep_begin.configure(state="normal" if ready else "disabled",
                                   text="开始精调 · 底盘会转" if fine else "联动整定 · 底盘会转" if follow else "开始单轴整定")
        if not self.sock:
            msg = "请先启动车端程序，再点「连接实车」。"
        elif not live:
            msg = "正在等待车端数据…"
        elif live.get("yc_enabled"):
            msg = "旧整定针对单环参数，无法用于当前串级控制。"
        elif not online:
            msg = "普通驾驶模式。精调需在 NUC 启动时指定 GKD_YAW_TEST=fine。"
        elif phase == 1:
            msg = self.confirmation_prompt(time.monotonic()).split("\n")
            msg = msg[0] if len(msg) == 1 else msg[0] + "\n只拨 S2 上 → 中，摇杆保持居中"
        elif fine and phase == 2:
            group = int(live["ys_completed"])+1 if live.get("yf_checked") else 0
            msg = f"{stage(group)}  {group}/20   ·   领先组 {int(live['yf_winner'])}\nS2 离开中位即中止"
        elif fine and phase == 3:
            msg = (f"推荐第 {int(live['yf_winner'])} 组 · 见排名" if live.get("yf_accepted")
                   else "复测优势不足，保留原参数")
        elif phase == 2:
            msg = (f"第 {int(live['ys_completed'])+1} / 9 组 · Kp {live['yaw_pos_kp']:g}  "
                   f"阻尼 {live['yaw_damp_nm_s_per_rad']:g}\nS2 拨离中位即中止")
        elif phase == 3:
            msg = (f"完成 · 建议 Kp {live['ys_kp']:g}  阻尼 {live['ys_damp']:g}\n"
                   f"最低分 {live['ys_best']:.3f} · 已恢复原参数")
        elif phase == 4:
            msg = (self.first_sweep_lock or live.get("last_lock_reason") or "已锁定 · 排查后重启整定程序") + "\n" + self.sweep_trip
            if "时间戳" in msg or "无新遥测" in msg:
                msg += "\n检查网络延迟，建议用有线连接"
        elif ready:
            msg = "保持 S2 上位，点击开始。\n看到倒计时后再拨 S2 到中位。"
        elif live.get("rearm_blocked"):
            msg = "等待首次使能 · 确认归位安全后\nS1 中位，S2 上位 1 秒再拨中位"
        elif live.get("homing"):
            msg = "归位中，请保持摇杆居中，等待 B 模式稳定。"
        elif moved or s1 != "中":
            msg = "请将 S1 拨至中位，松开两根摇杆。"
        elif live.get("yaw_world_control") and s2 == "上":
            checks = [("相对角", "yaw_rel_deg", 1), ("世界误差", "yaw_error_deg", .5),
                      ("电机速度", "yaw_velocity_deg_s", 4), ("世界速度", "yaw_world_rate_deg_s", 4)]
            reasons = [f"{title} {live[k]:.2f}，需 |值| < {limit:g}"
                       for title,k,limit in checks if abs(live.get(k,0)) >= limit]
            if not live.get("wheels_ok"):
                reasons.append("检查四轮反馈")
            if max(abs(live.get(f"chassis_meas{i}",0)) for i in range(4)) >= .025:
                reasons.append("等待轮速低于 0.025 m/s")
            msg = "保持 S2 上位 · 等待就绪\n" + (reasons[0] if reasons else "请核对遥控、温度和联锁")
        else:
            msg = "B 模式稳定后，S1 中位、摇杆回中，S2 拨至上位，等待就绪。"
        self.sweep_state.configure(text=msg, bg="#fff1d9" if online and phase == 1 else WHITE,
                                   fg=RED if online and phase in (1, 4) else INK)

    def yaw_layout(self, cascade):
        if getattr(self.yaw_tabs, "cascade_layout", None) == cascade:
            return
        self.yaw_tabs.cascade_layout = cascade
        self.yaw_tabs.tab(0, text="串级" if cascade else "旧环")
        for name, entry in self.dm_entries.items():
            if name in CASCADE_KEYS | LEGACY_KEYS | {"yaw_accel_deg_s2", "yaw_max_torque_nm", "yaw_ch0_sign"}:
                entry.master.pack_forget()
                if name not in (LEGACY_KEYS if cascade else CASCADE_KEYS):
                    entry.master.pack(fill="x", pady=2)

    def show_cascade(self):
        self.yaw_layout(True)
        if self.yaw_tabs.index("current") == 4:
            return
        self.yaw_tabs.select(5)
        for k, flag in self.toggles.items():
            flag.set(k in ("world", "world_tgt", "rate", "gyro", "tff"))

    def request_goal(self, kind):
        d = self.rows[-1] if self.rows else {}
        if not (self.sock and self.cascade_connected and not self.sim and not self.snapshot
                and d.get("yc_active") and d.get("yc_ready") and time.monotonic() - self.last_rx <= .12):
            self.log("未就绪。请恢复实时显示，S1 中位，S2 上位，摇杆居中等待静止。", True)
            return
        try:
            degrees = number(self.goal_angle.get(), -180, 180, "目标角度")
        except ValueError as exc:
            self.log(str(exc), True)
            return
        if self.send(f"YGO {kind} {degrees:.7g} {d['t']:.4f}"):
            self.log("等待车端接收目标，请保持 S2 上位")

    def display_goal(self, d, now):
        active = self.cascade_connected and d.get("yc_active") and now - self.last_rx <= .12
        ready = active and d.get("yc_ready") and not self.snapshot
        for b in self.goal_buttons:
            b.configure(state="normal" if ready else "disabled")
        self.goal_hold.configure(state="normal" if self.cascade_connected else "disabled")
        status, numbers = "等待连接普通驾驶版串级控制", ""
        if self.cascade_connected:
            status = "等待归位并进入 B 模式" if now-self.last_rx <= .12 else "遥测超时，禁止提交"
            if d.get("rearm_blocked"):
                status = "保护锁定，请先检查锁定原因"
            if active:
                status = ("可提交目标 · 保持 S2 上位" if ready else
                          {1: "目标暂存 · 10 秒内 S2 回中位", 2: "正在转向", 3: "已到位",
                           4: "遥控器接管", 5: "已取消 · 保持当前世界角"}.get(int(d["yc_phase"]), "保持中 · S2 上位静止后可提交"))
                if self.snapshot:
                    status += " · 绘图已暂停"
                numbers = (f"世界角 {d['yaw_world_deg']:+.2f}°   目标 {d['yc_goal_deg']:+.2f}°\n"
                           f"速度误差 {d['yc_rate_error_deg_s']:+.1f}°/s   " +
                           ("力矩限幅" if d.get("yc_saturated") else "纯力矩"))
        self.goal_status.configure(text=status)
        self.goal_numbers.configure(text=numbers)

    def stop(self, reason="BUTTON"):
        if self.cascade_connected:
            self.send("YHOLD")
            return
        if self.sweeping or (self.sock and self.rows and self.rows[-1].get("ys_phase") in (1, 2)):
            self.stop_sweep(reason)
            return
        self.running = 0
        if self.sim:
            self.sim.stop()
            self.log("仿真已停止")
        elif self.send("WSTOP"):
            self.log("已请求停止单轮测试，等待确认")

    def estop(self):
        self.sweeping = False
        self.running = 0
        if self.sim:
            self.stop()
        elif self.send("ESTOP"):
            self.log("已发送整机急停，请检查车端状态", True)

    def export(self):
        if self.running or self.sweeping:
            self.log("请在测试结束后导出，以免阻塞测试心跳")
            return
        rows = self.snapshot[0] if self.snapshot else list(self.rows)
        if not rows:
            self.log("暂无数据可导出", True)
            return
        name = ("sim" if self.sim else "bubin") + time.strftime("_%Y%m%d_%H%M%S.csv")
        path = filedialog.asksaveasfilename(defaultextension=".csv", initialfile=name,
                                            filetypes=[("CSV", "*.csv")])
        if path:
            try:
                keys = ["t"] + [k for k in rows[0] if k != "t"]
                with open(path, "w", encoding="utf-8-sig", newline="") as f:
                    writer = csv.DictWriter(f, keys, extrasaction="ignore")
                    writer.writeheader()
                    writer.writerows(rows)
                self.log(f"已导出 {len(rows)} 帧  ·  {path}")
            except OSError as exc:
                self.log(str(exc), True)

    def draw(self, now):
        prompt = self.confirmation_prompt(now)
        if prompt:
            self.s2_banner.configure(text=prompt)
            self.s2_banner.place(relx=.5, rely=.5, relwidth=.97, anchor="center")
        else:
            self.s2_banner.place_forget()
        if self.module == "chassis":
            self._draw_chassis(now)
        else:
            self._draw_dm(now)

    @staticmethod
    def _fmt_dm(v, unit):
        if unit == "m/s":
            return f"{v:+.3f} m/s"
        if unit in ("°", "N·m", "rad/s", "°/s"):
            return f"{v:+.2f} {unit}"
        if unit == "°C":
            return f"{v:.0f} °C"
        return f"{v:.0f}" if abs(v) >= 10 else f"{v:.2f}"

    def _dm_state(self, live):
        if self.sim:
            return "离线仿真  ·  演示曲线"
        if not (self.sock and live):
            return "等待车端数据"
        if live.get("ys_enabled") and live.get("ys_phase") == 4:
            return "整定锁定 · 需重启车端程序"
        if live.get("ys_enabled") and live.get("rearm_blocked"):
            return "等待遥控确认归位"
        if live.get("rearm_blocked"):
            return f"保护锁定  #{int(live['lock_count'])}  ·  等待遥控复位"
        if live.get("fault"):
            return "整机保护锁定  fault=1"
        mode = live.get("mode")
        mode_txt = chr(int(mode)) if mode else "?"
        if self.module == "neck":
            states = {0: "Free", 1: "Approach", 2: "Hold", 3: "Release"}
            return f"模式 {mode_txt}  ·  颈部 {states.get(int(live.get('neck_state', -1)), '?')}"
        if self.module == "head":
            return f"模式 {mode_txt}  ·  IMU pitch {live.get('imu_pitch_deg', 0):+.2f}°"
        if self.module == "trigger":
            return f"状态 {live.get('trigger_status', 0):.0f}  ·  fire={live.get('fire', 0):.0f}  摩擦轮达标={live.get('friction_ready', 0):.0f}"
        if self.module == "yaw":
            return f"世界闭环={'开' if live.get('yaw_world_control', 0) else '关'}  ·  模式 {mode_txt}"
        if self.module == "friction":
            return f"fire={live.get('fire', 0):.0f}  ·  摩擦轮达标={live.get('friction_ready', 0):.0f}"
        return ""

    def _dm_advice(self, live):
        if self.sim:
            return "离线仿真仅演示曲线；连接实车后可修改并读回参数"
        if not (self.sock and live):
            return "等待车端遥测数据"
        if live.get("ys_enabled") and live.get("ys_phase") == 0 and live.get("rearm_blocked"):
            return "首次使能将带动头部、颈部和云台归位，请先确认安全。"
        if live.get("rearm_blocked"):
            return f"{live.get('last_lock_reason') or '请检查车端日志'}   ·   锁定时 ID7 速度 {live['lock_yaw_velocity_deg_s']:+.1f}°/s"
        if live.get("fault"):
            return "整机保护锁定，请检查车端日志和故障原因"
        if self.module == "neck":
            return f"预紧 {live.get('preload_nm', 0):.2f} N·m  ·  Hold修正 {live.get('neck_hold_trim_nm', 0):+.2f} N·m"
        if self.module == "head":
            return "模式 A 由 IMU pitch 自动水平；模式 B 用 ch1 手动抬头/低头"
        if self.module == "trigger":
            return f"线圈 {live.get('trigger_temp_rot', 0):.0f}°C / MOS {live.get('trigger_temp_mos', 0):.0f}°C  ·  shoot_allowed={live.get('shoot_allowed', 0):.0f}"
        if self.module == "yaw":
            if live.get("yaw_world_control"):
                return (f"世界角误差 {live.get('yaw_error_deg', 0):+.2f}°   ·   "
                        f"相对角 {live.get('yaw_rel_deg', 0):+.2f}°   ·   "
                        f"跟随指令 {live.get('follow_w_mps', 0):+.3f} m/s")
            return f"ch0={live.get('ch0', 0):+.0f}  ·  相对角 {live.get('yaw_rel_deg', 0):+.2f}°"
        if self.module == "friction":
            return "只有 S1 高位且两侧摩擦轮达到目标速度后才启动拨弹"
        return ""

    def _draw_dm(self, now):
        meta = DM_MODULES[self.module]
        live = self.rows[-1] if self.rows else {}
        rows, _ = self.snapshot or (list(self.rows), None)
        self.title.configure(text=f"{meta['name']}   /   实时波形")
        self.dm_title.configure(text=meta["name"])
        self.dm_sub.configure(text=meta["bus"])
        locked = bool(self.sock and live.get("rearm_blocked"))
        self.dm_state.configure(text=self._dm_state(live), fg=RED if locked else TEAL if (self.sock and live) else MUTED)
        self.dm_hint.configure(wraplength=240, justify="left", fg=RED if locked else MUTED,
            text=("排除故障后，摇杆回中，S1 中位，S2 上位保持 0.5 秒再回中位保持 0.4 秒。"
                  if locked else "应用前请检查所有标签页。实车确认后写入并读回。"
                  if self.module in ("yaw", "neck", "head") else "应用后将自动读回参数。"))
        if self.module in ("neck", "head") and self.sock and live and not locked:
            if f"{self.module}_tau_est_nm" not in live:
                self.dm_hint.configure(text="旧版车端缺少部分通道。缺失值显示为 —，请更新 NUC。", fg=RED)
        if self.module == "yaw":
            self.sweep_display(live)
            self.display_goal(live, now)
            if self.sock and live:
                self.yaw_layout(bool(live.get("yc_enabled")))
            if self.cascade_connected and not locked:
                if "yaw_rel_trip_deg_s" in live:
                    state = "松杆减速" if live.get("yaw_release_brake") else "正常"
                    hint = (f"世界上限 {live['yaw_rate_limit']:.0f}°/s  ·  {state}\n"
                            f"ID7 相对速度保护 {live['yaw_rel_trip_deg_s']:.0f}°/s")
                    if live["yaw_rel_trip_deg_s"] > 220:
                        hint += f"\n超过 220°/s 已持续 {live.get('yaw_over_ms', 0):.0f} / 80 ms"
                    self.dm_hint.configure(text=hint)
                else:
                    self.dm_hint.configure(text="世界限速 5–360°/s。旧版车端未上报相对速度保护阈值。")
            monitor = self.release_monitor
            self.release_hint.configure(text=monitor.hint if self.sock else "连接普通驾驶版，转向后松杆 2 秒。")
            latest = monitor.results[-1] if monitor.results else None
            self.release_result.configure(text=(f"上次松杆  {latest.t:.2f} s\n" + latest.summary())
                                          if latest else "等待记录 · 不会自动驱动电机")
            if live.get("ys_enabled"):
                self.dm_hint.configure(text="整定已中止，请先检查机械和日志。重启台架程序才能重新使能。"
                                       if live.get("ys_phase") == 4 else
                                       "联动整定 · 四轮会跟随旋转。暂停绘图不会停止运动。" if live.get("ys_follow")
                                       else "单轴整定 · 暂停绘图不会停止运动。")
        self.dm_apply_btn.configure(state="normal" if (self.sock and self.wire.all_params and
                                                      not live.get("ys_enabled")) else "disabled")
        series = []
        for k, flag in self.toggles.items():
            name, unit, color, channel = meta["traces"][k]
            v = rows[-1].get(channel) if rows else None
            self.readings[k].configure(text="—" if v is None else self._fmt_dm(v, unit))
            if flag.get() and v is not None:
                dashed = k in ("target", "world_tgt", "cmd") or (
                    self.module in ("neck", "head") and k in ("plan", "tff", "tau_est"))
                series.append((k, name, unit, color, channel, dashed))
        self.plot.draw_series(rows, series, int(self.window.get().split()[0]))
        for j, (title, channel, unit) in enumerate(meta["metrics"]):
            self.metric_titles[j].configure(text=title)
            v = rows[-1].get(channel) if rows else None
            self.metrics[j].configure(text="—" if v is None else self._fmt_dm(v, unit))
        self.advice.configure(text=self._dm_advice(live), fg=RED if locked else TEAL)
        hz = 0
        if len(rows) > 1:
            count = min(100, len(rows)-1)
            span = rows[-1]["t"] - rows[-count-1]["t"]
            hz = round(count/span) if span > 0 else 0
        self.rate.configure(text="已冻结" if self.snapshot else (
            f"{hz} Hz" if hz and (self.sim or self.sock) else "—"))

    def _draw_chassis(self, now):
        for w, title in zip(self.metric_titles,
                            ("上升时间  10–90%", "超调量", "调节时间  ≥ 250 ms", "末段平均误差  0.5 s")):
            w.configure(text=title)
        i = self.wheel
        live = self.rows[-1] if self.rows else {}
        rows, reports = self.snapshot or (list(self.rows), [r.result for r in self.responses])
        self.title.configure(text=f"{WHEELS[i]}   /   实时波形")
        for j, card in enumerate(self.cards):
            v = live.get(f"chassis_meas{j}")
            value = "—" if v is None else f"{v:+.3f} m/s"
            card.configure(text=f"{WHEELS[j]}\n{value}", bg=TEAL if i == j else "#eff4f8",
                           fg=WHITE if i == j else MUTED)
        if self.running:
            state = f"测试中  ·  剩余 {max(0, self.until-now):.1f} s"
        elif self.sim:
            state = "仿真示例  ·  循环播放" if self.sim.preview else "仿真就绪  ·  不连接硬件"
        elif not (self.sock and live):
            state = "等待车端数据"
        elif "bench" not in live:
            state = "旧版车端  ·  仅监测与调参"
        elif not live["bench"]:
            state = "普通模式  ·  仅监测与调参"
        elif not live.get("wheels_ok"):
            state = "台架锁定  ·  检查四轮反馈"
        elif not live.get("wheel_ready"):
            state = "台架锁定  ·  检查遥控、归位和驾驶状态"
        else:
            state = "台架就绪  ·  单轮测试"
        self.availability.configure(text=state, fg=TEAL if self.ready() else MUTED)
        self.start_btn.configure(state="normal" if self.ready() and not self.running else "disabled")
        self.apply_btn.configure(state="normal" if (self.sim or self.sock) and self.params
                                 and not self.running else "disabled")
        limit = min(.70, self.params.get("max_wheel_mps", .70))
        self.hint.configure(text=f"范围 ±{limit:g} m/s    ·    0.2–10 s    ·    切轮即停")
        hz = 0
        if len(rows) > 1:
            count = min(100, len(rows)-1)
            span = rows[-1]["t"] - rows[-count-1]["t"]
            hz = round(count/span) if span > 0 else 0
        self.rate.configure(text="已冻结" if self.snapshot else (
            f"{hz} Hz" if hz and (self.sim or self.sock) else "—"))
        traces = []
        for k, flag in self.toggles.items():
            v = rows[-1].get(f"chassis_{k}{i}") if rows else None
            text = "—"
            if v is not None:
                unit = TRACES[k][1]
                text = (f"{v:+.3f}" if unit == "m/s" else f"{v:.0f}") + " " + unit
                if flag.get():
                    traces.append(k)
            self.readings[k].configure(text=text)
        self.plot.draw(rows, i, traces, int(self.window.get().split()[0]))
        r = reports[i]
        for w, value in zip(self.metrics, (r.rise, r.overshoot, r.settling, r.bias)):
            w.configure(text=value)
        self.advice.configure(text=r.note, fg=TEAL)

    def loop(self):
        now = time.monotonic()
        if self.sim:
            self.next_sample = max(self.next_sample, now-0.2)
            while self.next_sample <= now:
                self.push(self.sim.sample(self.wheel))
                self.next_sample += 0.01
            if self.running and self.sim.wheel == -1:
                self.running = 0
                self.log("仿真测试结束，响应分析保留至下次测试")
        else:
            self.receive(now)
        if now - self.last_draw >= 0.045:
            self.draw(now)
            self.last_draw = now
        if self.fine_window:
            self.fine_window.refresh(now)
        self.timer = self.root.after(10, self.loop)

    def close(self):
        self.root.after_cancel(self.timer)
        self.disconnect("", reason="CLOSE")
        self.root.destroy()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="192.168.1.10")
    parser.add_argument("--port", type=int, default=9001)
    args = parser.parse_args()
    app = tk.Tk()
    Scope(app, args.host, args.port)
    app.mainloop()
