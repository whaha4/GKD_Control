#!/usr/bin/env python3
"""GKD chassis scope for Windows / Linux. Run with Python 3.10+."""
import argparse
import csv
import math
import queue
import socket
import threading
import time
import tkinter as tk
from bisect import bisect_left, bisect_right
from collections import deque
from pathlib import Path
from tkinter import filedialog, messagebox, ttk

import aim_stream
from chassis_scope import (DEFAULTS, DM_MODULES, OPTIONAL_CHASSIS_PARAMS, PARAMS, TRACES, WHEELS,
                           WHEEL_FF, WHEEL_PI, WHEEL_PI_KEYS, Demo, Protocol, Response, number,
                           yaw_cap, yaw_osc_demand)
from chassis_plot import DARK, Plot
from yaw_response import ReleaseMonitor
from yaw_link import YawLink, STOP_TEXT, read_batch
from yaw_fine import FineHistory, FineWindow, stage
from yaw_cascade_autotune_gui import CascadeAutoTune

BG, WHITE, INK, MUTED = "#eef2f7", "#ffffff", "#13253e", "#556980"
TEAL, PALE, RED = "#007f77", "#dff6f2", "#c73d4c"
FONT = "Microsoft YaHei UI"
SPEED_DIVISIONS = (.05, .1, .2, .5, 1, 2, 5, 10, 20, 50, 100, 200, 500)
ID7_DIAGNOSTICS = {"gyro", "velocity", "id7_diff"}
LEGACY_YAW_CURVES = {"id7_pred", "rel_budget", "drive_scale", "reverse", "follow_scale",
                     "brake", "rel_limited", "over_ms", "yaw_ff"}
MODULE_ORDER = ("chassis", "neck", "head", "trigger", "yaw", "friction")
CASCADE_KEYS = {"yaw_angle_kp", "yaw_angle_ki", "yaw_angle_kd",
                "yaw_rate_kp", "yaw_rate_ki", "yaw_rate_kd", "yaw_rate_limit", "yaw_tau_limit"}
UNUSED_CONTINUOUS = {"yaw_accel_deg_s2", "yaw_rel_kp", "yaw_rel_damp",
                     "follow_ki", "follow_max_iout", "follow_rate_ff"}
MODE_A_MIT_KEYS = {"yaw_mode_a_mit_kp", "yaw_mode_a_mit_kd"}
PID_KEYS = {f"yaw_{loop}_k{term}" for loop in ("angle", "rate") for term in "pid"}
CASCADE_KEYS |= MODE_A_MIT_KEYS
PD_FOLLOW_KEYS = {"follow_ki", "follow_kd", "follow_max_out", "follow_max_iout", "follow_rate_ff"}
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
        self.yaw_write = {}
        self.yaw_write_at = 0
        self.yaw_write_error = ""
        self.running = self.until = self.keep = self.last_rx = self.last_draw = 0
        self.started = False
        self.sweeping = self.sweep_ack = False
        self.cascade_auto = None
        self.fine = FineHistory()
        self.fine_window = self.fine_source = None
        self.yaw_link = None
        self.sweep_confirm_by = None
        self.sweep_trip = ""
        self.first_sweep_lock = ""
        self.s2_wait_start = None
        self.release_monitor = ReleaseMonitor()
        self.aim_monitor = None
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
        self.aim_btn = button(top, "自瞄监控", self.open_aim, "#264b59", "#70f0df")
        self.aim_btn.pack(side="right")

    def open_aim(self):
        if self.aim_monitor is None or not self.aim_monitor.window.winfo_exists():
            self.aim_monitor = AimMonitor(self.root, self.host.get().strip())
        self.aim_monitor.window.deiconify()
        self.aim_monitor.window.lift()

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
        label(title, "M3508    /    CAN_CHASSIS", 13, MUTED).pack(side="right")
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
        self.availability.pack(anchor="w", pady=(4, 2))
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
        self.entries = {}
        self.param_rows = []
        table = box(panel)
        table.pack(fill="x", pady=(4, 2))
        table.columnconfigure((1, 2, 3), weight=1, uniform="wheel_params")
        for col, name in enumerate(("速度环", "Kp", "Ki", "前馈 raw")):
            label(table, name, 13, MUTED, True).grid(row=0, column=col, pady=(0, 2))
        for row, (name, pair, ff) in enumerate(zip(WHEELS, WHEEL_PI, WHEEL_FF), 1):
            label(table, name, 12).grid(row=row, column=0, sticky="w", padx=(0, 3))
            for col, key in enumerate((*pair, ff), 1):
                entry = field(table, DEFAULTS[key], 5)
                entry.grid(row=row, column=col, sticky="ew", padx=2, pady=1, ipady=3)
                self.entries[key] = entry

        def param_row(*keys):
            row = box(panel)
            self.param_rows.append(row)
            row.pack(fill="x", pady=3, expand=True)
            row.columnconfigure(tuple(range(len(keys))), weight=1, uniform="params")
            for col, k in enumerate(keys):
                name, val, *_ = PARAMS[k]
                cell = box(row)
                cell.grid(row=0, column=col, sticky="ew",
                          padx=(4 if col else 0, 4 if col < len(keys) - 1 else 0))
                label(cell, name, 12, MUTED).pack(side="left", padx=(0, 4))
                self.entries[k] = field(cell, val, 6)
                self.entries[k].pack(side="right", fill="x", expand=True, ipady=3)

        param_row("kp", "ki", "kd")
        self.shared_label = label(self.param_rows[0], "四轮共用参数", 13, MUTED, True)
        self.shared_label.grid(row=0, column=0, columnspan=2, sticky="w")
        param_row("max_out", "max_iout")
        param_row("accel_mps2", "max_wheel_mps")
        actions = box(panel)
        actions.pack(fill="x", pady=(7, 0))
        button(actions, "读取参数", self.read_params).pack(side="left", expand=True, fill="x", padx=(0, 5))
        self.apply_btn = button(actions, "应用参数", self.apply, PALE, TEAL)
        self.apply_btn.pack(side="right", expand=True, fill="x", padx=(5, 0))
        self.compact = None
        def resize(event):
            compact = event.height < 760
            if self.compact == compact:
                return
            self.compact = compact
            for row in self.param_rows:
                row.pack_configure(pady=1 if compact else 3)
            for entry in self.entries.values():
                if entry.master is table:
                    entry.grid_configure(ipady=0 if compact else 3)
                else:
                    entry.pack_configure(ipady=0 if compact else 3)
            for card in self.cards:
                card.configure(pady=1 if compact else 5)
                card.grid_configure(pady=1 if compact else 3)
            grid.pack_configure(pady=(3 if compact else 8, 0))
            actions.pack_configure(pady=(3 if compact else 7, 0))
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
        inner.pack(fill="both", expand=True, padx=16, pady=5)
        self.dm_title = label(inner, "", 17, bold=True)
        self.dm_title.pack(anchor="w")
        self.dm_sub = label(inner, "", 12, MUTED, wraplength=248, justify="left")
        self.dm_sub.pack(anchor="w", pady=(2, 4))
        self.dm_state = label(inner, "", 13, TEAL, True, anchor="w", justify="left")
        self.dm_state.pack(fill="x", pady=(0, 4))
        box(inner, "#e2e9f0", height=1).pack(fill="x")
        title = box(inner)
        title.pack(fill="x", pady=(5, 3))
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
        self.dm_hint.pack(anchor="w", pady=(4, 0))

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
            tabs.add(motion, text="升降与联动" if key == "neck" else "俯仰控制")
            if key == "neck":
                hold = box(tabs)
                tabs.add(hold, text="位置与保持")
            else:
                move = box(tabs)
                tabs.add(move, text="Yaw 联动")
                self.head_move_status = label(move, "", 13, TEAL, True, wraplength=250, justify="left")
                self.head_move_status.pack(anchor="w", pady=(6, 3))
                self.head_move_info = label(move, "", 13, INK, justify="left")
                self.head_move_info.pack(anchor="w", pady=3)
                row = box(move)
                row.pack(fill="x", pady=2)
                label(row, "Yaw 相对转角 (°)", 13, MUTED).pack(side="left")
                self.head_move_yaw = field(row, "0", 8)
                self.head_move_yaw.pack(side="right", ipady=3)
                row = box(move)
                row.pack(fill="x", pady=2)
                label(row, "头部抬/低 (°) 正=抬", 13, MUTED).pack(side="left")
                self.head_move_pitch = field(row, "0", 8)
                self.head_move_pitch.pack(side="right", ipady=3)
                row = box(move)
                row.pack(fill="x", pady=3)
                self.head_move_btn = button(row, "Yaw+头部一起转", self.request_head_move, TEAL, WHITE,
                                            state="disabled")
                self.head_move_btn.pack(side="left", expand=True, fill="x", padx=2)
                self.head_move_hold = button(row, "取消保持", self.stop, PALE, TEAL, state="disabled")
                self.head_move_hold.pack(side="left", padx=2)
                label(move, "S1 中位，摇杆居中。请按上方车端状态提交联动目标。"
                            "连续串级版提交即运动。", 12, RED, wraplength=250, justify="left").pack(anchor="w", pady=3)
        if key == "yaw":
            tabs = ttk.Notebook(parent)
            tabs.pack(fill="x")
            pages = []
            for title in ("串级", "归位", "跟随", "自动整定", "松杆分析", "目标"):
                page = box(tabs)
                tabs.add(page, text=title)
                pages.append(page)
            self.yaw_tabs = tabs
            self.follow_note = label(pages[2], "",
                                     12, MUTED, justify="left", wraplength=244)
            def pid_grid(page, prefix, heading):
                grid = box(page)
                grid.columnconfigure((1, 2, 3), weight=1, uniform="pid")
                for column, title in enumerate((heading, "Kp", "Ki", "Kd")):
                    label(grid, title, 12, MUTED, True).grid(row=0, column=column, pady=3)
                for index, (loop, title) in enumerate((("angle", "位置"), ("rate", "速度")), 1):
                    label(grid, title, 13, INK).grid(row=index, column=0, padx=4)
                    for column, term in enumerate("pid", 1):
                        entry = field(grid, "", 6)
                        entry.grid(row=index, column=column, sticky="ew", padx=2, pady=2, ipady=2)
                        self.dm_entries[f"{prefix}_{loop}_k{term}"] = entry
                return grid

            self.pid_grid = pid_grid(pages[0], "yaw", "B 世界角")
            target = pages[5]
            self.goal_status = label(target, "", 13, TEAL, True, wraplength=242, justify="left")
            self.goal_status.pack(anchor="w", pady=(3, 1))
            self.goal_numbers = label(target, "", 12, INK, justify="left")
            self.goal_numbers.pack(anchor="w", pady=1)
            row = box(target)
            row.pack(fill="x", pady=1)
            label(row, "角度 (°)   ±180", 13, MUTED).pack(side="left")
            self.goal_angle = field(row, "", 10)
            self.goal_angle.pack(side="right", ipady=2)
            row = box(target)
            row.pack(fill="x", pady=1)
            self.goal_buttons = []
            for kind, title in (("ABS", "世界角"), ("REL", "相对转角")):
                b = button(row, title, lambda k=kind: self.request_goal(k), TEAL, WHITE, state="disabled")
                b.configure(pady=3)
                b.pack(side="left", expand=True, fill="x", padx=2)
                self.goal_buttons.append(b)
            self.goal_hold = button(target, "取消目标并保持   Esc", self.stop, PALE, TEAL, state="disabled")
            self.goal_hold.configure(pady=3)
            self.goal_hold.pack(fill="x", pady=1)
            row = box(target)
            row.pack(fill="x", pady=1)
            label(row, "振幅° ±180", 13, MUTED).pack(side="left")
            self.osc_angle = field(row, "30", 5)
            self.osc_angle.pack(side="left", padx=(4, 8), ipady=2)
            label(row, "周期s", 13, MUTED).pack(side="left")
            self.osc_period = field(row, "4", 5)
            self.osc_period.pack(side="right", ipady=2)
            self.osc_btn = button(target, "以当前朝向为中心往复", self.request_osc, TEAL, WHITE, state="disabled")
            self.osc_btn.configure(pady=3)
            self.osc_btn.pack(fill="x", pady=1)
            self.osc_hint = label(target, "", 11, MUTED, justify="left", wraplength=245)
            self.osc_hint.pack(anchor="w", pady=(2, 0))
            label(target, "连续版提交即运动，Esc 取消，须备物理急停。\n普通驾驶时 S2 上位会启动摩擦轮。",
                  11, RED, justify="left").pack(anchor="w", pady=1)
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
                if name in PID_KEYS:
                    continue
                parent = pages[2 if name.startswith("follow_") else 1 if name.startswith(("yaw_rel_", "yaw_mode_a_")) else 0]
            elif key == "head":
                parent = motion
            elif key == "neck":
                parent = motion if name in ("neck_speed_deg_s", "neck_accel_deg_s2", "neck_head_ff") else hold
            row = box(parent)
            row.pack(fill="x", pady=2)
            self.dm_param_rows[name] = label(row, text, 13, MUTED)
            self.dm_param_rows[name].pack(side="left")
            entry = field(row, "", 10 if key in ("neck", "head") else 12)
            entry.pack(side="right", ipady=2)
            self.dm_entries[name] = entry
        if key == "neck":
            label(hold, "升降使用位置 PI 和重力补偿，MIT 目标速度为 0。\n顶位只保持重力基准和预紧力矩。",
                  12, MUTED, justify="left").pack(anchor="w", pady=(7, 2))
        elif key == "head":
            label(motion, "A 模式 IMU 回平，B 模式保持 IMU 世界角。\nKi 用于回平和保持，设为 0 关闭积分。\nMIT Kd 协议范围 0～5，0 关闭速度反馈。\nB 模式世界角目标限幅 ±15°。",
                  12, MUTED, justify="left").pack(anchor="w", pady=(7, 2))
        if key == "yaw":
            for name, entry in self.dm_entries.items():
                entry.bind("<FocusIn>", lambda e, name=name: self.yaw_range_hint(name))
        self.fill_dm_params()

    def fill_dm_params(self):
        if self.module not in DM_MODULES or not hasattr(self, "dm_entries"):
            return
        meta = DM_MODULES[self.module]
        values = self.wire.all_params if self.wire.all_params else {}
        if self.module == "yaw":
            self.yaw_layout(not self.sock or not values or "yaw_angle_kp" in values)
        for name, entry in self.dm_entries.items():
            _, default, _, _ = meta["params"][name]
            entry.configure(state="normal")
            if self.sock and name not in values:
                set_text(entry, "不支持" if values else "")
                entry.configure(state="disabled")
            else:
                set_text(entry, f"{values.get(name, default):g}")

    def yaw_range_hint(self, key):
        if self.yaw_write or (self.rows and self.rows[-1].get("rearm_blocked")):
            return
        title, _, low, high = DM_MODULES["yaw"]["params"][key]
        note = "可输入范围不代表实车稳定范围"
        if key in MODE_A_MIT_KEYS:
            note = "A 模式 ID7 内置位置 PD，Kp 为刚度，Kd 为阻尼"
        elif key in ("yaw_tau_limit", "yaw_max_torque_nm"):
            note = "软件限矩不限制 A 模式电调内部 PD 输出"
        elif key == "yaw_rel_limit_nm":
            note = "用于归零前保持及旧台架"
        elif key == "yaw_rate_kp":
            note = "已有速度 Kp 为 4 时的超速记录，请小步调节"
        elif key == "yaw_accel_deg_s2":
            note = "世界角速度斜坡，转向和反打共用，当前值以车端读回为准"
        elif key in ("yaw_rate_limit", "yaw_speed_deg_s"):
            note = "世界角速度指令范围与 ID7 相对转速不同"
        elif key.startswith("follow_") and self.drive_pd():
            note = "B 模式按多圈角差跟随，Kd 按 2 ms 标称周期换算"
        elif key.startswith("follow_") and self.proportional_follow():
            note = "单圈相对角比例跟随，和 ch0 转向叠加后限制在 ±0.5 m/s"
        elif key in ("follow_max_out", "follow_max_iout"):
            note = "实际自转请求还受底盘轮速上限约束"
        bounds = "可输入有限 float 数值" if high is None else f"可设 {low:g} 至 {high:g}"
        if high is None and low == 0:
            bounds = "可输入非负有限 float 数值"
        self.log(f"{title} {bounds}  ·  {note}")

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
            "世界目标与 IMU 同参考系，ID7 编码器测相对底盘速度" if key == "yaw" else
            "实线为反馈，虚线为目标或估算值  ·  目标速度取升降规划" if key == "neck" else
            "世界 Pitch 目标与 IMU 欧拉角同向，抬头为正。" if key == "head" else "")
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
            self.speed_tools.pack_forget()
            if key == "yaw":
                self.speed_tools.pack(fill="x", padx=14, pady=(0, 6), before=self.legend)
            self.compact_yaw = False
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
        self.curve_rows = {}
        grid = self.legend
        if self.module == "yaw":
            priority = ("rate", "gyro", "rate_err", "velocity", "error", "tff", "torque", "world", "world_tgt")
            items.sort(key=lambda s: priority.index(s[0]) if s[0] in priority else len(priority))
            self.curve_scroll = canvas = tk.Canvas(self.legend, bg=WHITE, height=96,
                                                   highlightthickness=0, yscrollincrement=30)
            self.curve_bar = scroll = ttk.Scrollbar(self.legend, orient="vertical", command=canvas.yview)
            canvas.configure(yscrollcommand=scroll.set)
            scroll.pack(side="right", fill="y")
            canvas.pack(side="left", fill="x", expand=True)
            grid = box(canvas)
            window = canvas.create_window(0, 0, window=grid, anchor="nw")
            canvas.bind("<Configure>", lambda e: canvas.itemconfigure(window, width=e.width))
            grid.bind("<Configure>", lambda e: canvas.configure(scrollregion=canvas.bbox("all")))
            def scroll_curves(event):
                canvas.yview_scroll(-1 if event.delta > 0 or event.num == 4 else 1, "units")
                return "break"
        for j, (k, name, unit, color, checked) in enumerate(items):
            grid.columnconfigure(j % 3, weight=1, uniform="curve")
            row = box(grid)
            self.curve_rows[k] = row
            row.grid(row=j//3, column=j % 3, sticky="ew", padx=4, pady=2)
            self.toggles[k] = tk.BooleanVar(value=checked)
            check = tk.Checkbutton(row, variable=self.toggles[k], text=name, bg=WHITE, fg=INK,
                                   font=font(13), highlightthickness=0, cursor="hand2",
                                   activebackground=WHITE, pady=1, padx=1)
            check.pack(side="left")
            if self.module == "yaw":
                check.configure(command=self.layout_yaw_curves)
            box(row, color, width=15, height=4).pack(side="left", padx=3)
            self.readings[k] = label(row, "—", 13, MUTED)
            self.readings[k].configure(font=font(13, False, "Consolas"))
            self.readings[k].pack(side="right", padx=3)
            if self.module == "yaw":
                for child in (row, *row.winfo_children()):
                    for event in ("<MouseWheel>", "<Button-4>", "<Button-5>"):
                        child.bind(event, scroll_curves)
        if self.module == "yaw":
            self.layout_yaw_curves()

    def continuous_yaw(self):
        return bool(self.rows and self.rows[-1].get("yc_continuous"))

    def drive_pd(self):
        return bool(self.sock) and ("follow_turn_limit_mps" in self.wire.all_params and
                                 not (self.rows and self.rows[-1].get("ys_enabled")))

    def proportional_follow(self):
        # Older firmware only exposes the PD fields. Keep its controls intact.
        return not self.drive_pd() and ("follow_deadband_deg" in self.wire.all_params and
                                 not (self.rows and self.rows[-1].get("ys_enabled")))

    def hidden_yaw_params(self, cascade):
        hidden = LEGACY_KEYS if cascade else CASCADE_KEYS
        if cascade and self.continuous_yaw():
            hidden = hidden | UNUSED_CONTINUOUS
        if self.drive_pd():
            return hidden | (PD_FOLLOW_KEYS - {"follow_kd"})
        return hidden | (PD_FOLLOW_KEYS if self.proportional_follow() else {"follow_deadband_deg"})

    def simple_yaw(self):
        return bool(self.rows and self.rows[-1].get("yc_simple") and self.rows[-1].get("yc_enabled"))

    def layout_yaw_curves(self):
        self.simple_curves = self.simple_yaw()
        self.continuous_curves = self.continuous_yaw()
        hidden = LEGACY_YAW_CURVES if self.simple_curves else set()
        if self.continuous_curves:
            hidden = hidden | {"rel_trip", "follow_ff"}
        if hidden:
            for key in hidden:
                self.toggles[key].set(False)
        if not any(v.get() for v in self.toggles.values()):
            self.compact_yaw = False
        self.curves_btn.configure(text="全部曲线" if self.compact_yaw else "只看已选")
        j = 0
        for key, row in self.curve_rows.items():
            if (key in hidden or
                    (self.compact_yaw and not self.toggles[key].get())):
                row.grid_remove()
            else:
                row.grid(row=j//3, column=j%3)
                j += 1
        self.curve_scroll.configure(height=min(3, (j+2)//3)*32)
        if j <= 9:
            self.curve_bar.pack_forget()
        else:
            self.curve_bar.pack(side="right", fill="y", before=self.curve_scroll)
        if self.compact_yaw:
            self.curve_scroll.yview_moveto(0)

    def fold_yaw_curves(self):
        self.compact_yaw = not self.compact_yaw
        self.layout_yaw_curves()

    def compare_speed(self):
        for key, checked in self.toggles.items():
            checked.set(key in ("gyro", "rate", "rate_err"))
        self.compact_yaw = True
        self.layout_yaw_curves()
        self.reset_speed_view()

    def id7_channels(self):
        return ID7_DIAGNOSTICS if self.simple_yaw() else ID7_DIAGNOSTICS | {"id7_pred"}

    def diagnose_id7(self):
        for key, checked in self.toggles.items():
            checked.set(key in self.id7_channels())
        self.compact_yaw = True
        self.layout_yaw_curves()
        self.reset_speed_view()
        self.speed_center.set("跟随 ID7")
        self.window.set("1 s")

    def reset_speed_view(self, event=None):
        for selector in self.speed_div.values():
            selector.set("自动")
        self.speed_center.set("跟随目标")

    def speed_view(self, row, series):
        center = self.speed_center.get().strip()
        keys = {s[0] for s in series}
        fallback = next((row[s[4]] for s in series if s[2] == "°/s" and s[0] != "rate_err"), 0.)
        target = row.get("yaw_target_rate_deg_s", fallback) if "rate" in keys else fallback
        if center == "跟随目标":
            anchor = target
        elif center == "跟随 ID7":
            anchor = row.get("yaw_velocity_deg_s", fallback)
        elif center == "跟随 IMU":
            anchor = row.get("yaw_world_rate_deg_s", fallback)
        else:
            try:
                anchor = float(center)
                if not math.isfinite(anchor) or abs(anchor) > 10000:
                    anchor = target
            except ValueError:
                anchor = target
        return {key: (None if box.get() == "自动" else float(box.get()),
                      0. if key == "误差" else anchor) for key, box in self.speed_div.items()}

    def zoom_speed(self, event):
        if self.module != "yaw":
            return
        for axis, (top, base, low, high, step) in self.plot.speed_axes.items():
            if top <= event.y <= base:
                inward = event.delta > 0 or event.num == 4
                choices = [d for d in SPEED_DIVISIONS if d < step*.999] if inward else [
                    d for d in SPEED_DIVISIONS if d > step*1.001]
                if not choices:
                    return
                new = max(choices) if inward else min(choices)
                self.speed_div[axis].set(f"{new:g}")
                if axis == "°/s":
                    fraction = (base-event.y)/(base-top)
                    value = (low + fraction*(high-low))*step
                    half = max(1, int((base-top)/48))
                    self.speed_center.set(f"{value - (2*fraction-1)*half*new:.3f}")
                self.draw(time.monotonic())
                return "break"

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
        self.speed_tools = box(panel)
        self.compact_yaw = False
        self.speed_div = {}
        button(self.speed_tools, "速度对比", self.compare_speed, PALE, TEAL).pack(side="left")
        self.id7_btn = button(self.speed_tools, "ID7 诊断", self.diagnose_id7, PALE, TEAL)
        self.id7_btn.pack(side="left", padx=(4, 0))
        for key, title in (("°/s", "速度/格"), ("误差", "误差/格")):
            label(self.speed_tools, title, 12, MUTED).pack(side="left", padx=(9, 4))
            box_div = ttk.Combobox(self.speed_tools, width=5, state="readonly", font=font(13),
                                   values=("自动", *(f"{n:g}" for n in SPEED_DIVISIONS)))
            box_div.pack(side="left")
            self.speed_div[key] = box_div
        label(self.speed_tools, "中心", 12, MUTED).pack(side="left", padx=(9, 4))
        self.speed_center = ttk.Combobox(self.speed_tools, width=9, font=font(13),
                                         values=("跟随目标", "跟随 IMU", "跟随 ID7", "0"))
        self.speed_center.pack(side="left")
        self.curves_btn = button(self.speed_tools, "只看已选", self.fold_yaw_curves)
        self.curves_btn.pack(side="right")
        button(self.speed_tools, "复位", self.reset_speed_view).pack(side="right", padx=5)
        for item in self.speed_tools.winfo_children():
            if isinstance(item, tk.Button):
                item.configure(padx=6)
        self.reset_speed_view()
        for sequence in ("<MouseWheel>", "<Button-4>", "<Button-5>"):
            self.plot.bind(sequence, self.zoom_speed)
        self.plot.bind("<Double-Button-1>", self.reset_speed_view)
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
        self.yaw_trip_rows = []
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
        if not d.get("rearm_blocked"):
            self.yaw_trip_rows = []
        elif (self.rows and not self.rows[-1].get("rearm_blocked") and
              d.get("lock_yaw_trip_deg_s", 0) > 0 and 0 < d["t"] - self.rows[-1]["t"] <= .06):
            # The first blocked scope frame is the display timestamp. Keep the
            # original samples intact for CSV, live status and all other views.
            trip = dict(d, gui_id7_trip=True)
            for channel, source in (("yaw_velocity_deg_s", "lock_yaw_velocity_deg_s"),
                                    ("yaw_world_rate_deg_s", "lock_yaw_world_deg_s"),
                                    ("yc_id7_pred_deg_s", "lock_yaw_pred_deg_s"),
                                    ("yc_id7_diff_deg_s", "lock_yaw_diff_deg_s"),
                                    ("yc_id7_diff_valid", "lock_yaw_diff_valid")):
                trip[channel] = d[source]
            self.yaw_trip_rows = [row for row in self.rows if row["t"] >= d["t"] - 1] + [trip]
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
        if self.cascade_auto and not self.cascade_auto.done and not self.cascade_auto.stopped:
            self.cascade_auto.stop()
        if self.yaw_link:
            self.yaw_link.close(reason)
            self.save_yaw_stop()
            self.yaw_link = None
        elif self.sock:
            if self.running or (self.sweeping and self.cascade_auto is None):
                try:
                    self.sock.sendall(b"YSTOP\n" if self.sweeping else b"WSTOP\n")
                except OSError:
                    pass
            self.sock.close()
        if self.sweeping and self.rows and self.rows[-1].get("ys_fine"):
            self.fine.status = "连接中断，请检查实车停止状态"
        self.sweeping = self.sweep_ack = False
        self.cascade_auto = None
        self.sock = self.pending = None
        self.cascade_connected = False
        self.running = 0
        if self.yaw_write:
            self.yaw_write.clear()
            msg += "，Yaw 写参未核实，重连后请读取参数"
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
                        if self.yaw_write:
                            self.check_yaw_write()
                        elif self.rows:
                            self.log("已从车端读回当前参数")
                    elif line in ("OK YSTART", "OK YFSTART", "OK YFINE") and self.sweeping:
                        self.sweep_ack = True
                        self.log("等待现场确认 · 10 秒内将 S2 从上位拨到中位，随后保持不动")
                    elif line in ("OK YGO", "OK YMOVE", "OK YOSC") and self.continuous_yaw():
                        self.log("目标已接收，直接执行。按 Esc 取消，底盘仍可能跟随。")
                    elif line == "OK YGO":
                        self.log("目标已暂存。S2 上位保持 0.1 秒以上，确认安全后 10 秒内回中位。")
                    elif line == "OK YOSC" and not self.sweeping:
                        self.log("往复已暂存。S2 上位保持至少 0.1 秒，确认安全后 10 秒内回中位。"
                                 "以回中时的朝向为中心，S2 上位或 Esc 停止。")
                    elif line == "OK YMOVE":
                        self.log("Yaw+头部联动目标已暂存。S2 上位保持 0.1 秒以上，确认安全后 10 秒内回中位开始。")
                    elif line == "OK YHOLD":
                        self.log("已请求保持当前角度。底盘仍可能跟随，检查实际转速。")
                    elif line == "OK YSTOP":
                        self.log("已收到中止请求回执，请核对锁定状态和实际转速", True)
                    elif line == "ERR yaw inactive" and self.sweeping and self.sweep_ack:
                        # The last keepalive may cross the final trial boundary.
                        # Only the NUC's done/aborted frame can declare the outcome.
                        self.log("正在核对车端结束状态")
                    elif line.startswith("ERR "):
                        if self.yaw_write and (line.startswith("ERR SET ") or
                                any(name in line.split() for name in self.yaw_write)):
                            self.yaw_write_error = line
                        if line == "ERR stale yaw telemetry":
                            line = "遥测时间戳过期或无效，请检查网络延迟"
                        if self.sweeping:
                            if self.cascade_auto:
                                self.stop_sweep()
                            else:
                                self.sweeping = False
                                self.fine.status = "车端拒绝指令 · " + line
                        if self.running:
                            self.stop()
                        self.log(f"车端拒绝指令  {line}", True)
                    elif line in ("OK ESTOP", "OK WSTOP"):
                        self.log(f"车端已确认  {line}，请核对实际转速")
            if self.yaw_write and now-self.yaw_write_at > 2:
                self.yaw_write.clear()
                self.log("Yaw 写参读回超时，未核实。请点「读取参数」", True)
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

    def check_yaw_write(self):
        actual = self.wire.all_params
        expected, self.yaw_write = self.yaw_write, {}
        failed = [k for k, v in expected.items() if k not in actual or
                  not math.isclose(actual[k], v, rel_tol=6e-6, abs_tol=1e-10)]
        labels = DM_MODULES["yaw"]["params"]
        if failed or self.yaw_write_error:
            info = [f"{labels[k][0]} 请求 {expected[k]:g} / 读回 " +
                    (f"{actual[k]:g}" if k in actual else "缺失") for k in failed]
            self.log("Yaw 写入未全部确认  " + "  ".join(info + [self.yaw_write_error]), True)
            return
        info = "  ".join(f"{labels[k][0]} = {actual[k]:g}" for k in expected)
        cap = yaw_cap(actual)
        if cap is not None and ("yaw_tau_limit" in expected or "yaw_max_torque_nm" in expected):
            info += f"  ·  串级有效限矩 {cap:g} N·m"
        self.log(f"NUC 已读回并核对 {len(expected)} 项  ·  {info}  ·  重启后复原")

    def fill_params(self):
        independent = all(k in self.params for k in WHEEL_PI_KEYS)
        for k in ("kp", "ki"):
            cell = self.entries[k].master
            if independent:
                cell.grid_remove()
            else:
                cell.grid()
        if independent:
            self.shared_label.grid()
        else:
            self.shared_label.grid_remove()
        for k, entry in self.entries.items():
            if k in OPTIONAL_CHASSIS_PARAMS:
                entry.configure(state="normal")
                if k in WHEEL_PI_KEYS and not independent:
                    set_text(entry, "共用")
                    entry.configure(state="disabled")
                    continue
                if k not in self.params:
                    set_text(entry, "未支持")
                    entry.configure(state="disabled")
                    continue
            set_text(entry, f"{self.params[k]:g}")
        if self.module in DM_MODULES:
            self.fill_dm_params()

    def read_params(self):
        if self.sim:
            self.fill_params()
        elif self.sock:
            self.send("GET")

    def apply(self):
        if self.yaw_write:
            self.log("正在核对上次 Yaw 写入，请稍候")
            return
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
                requested = {}
                for name, (text, _, low, high) in meta["params"].items():
                    if self.module == "yaw" and name in self.hidden_yaw_params(self.cascade_connected):
                        continue
                    if name not in self.wire.all_params:
                        continue
                    value = number(self.dm_entries[name].get(), low, high, text)
                    current = self.wire.all_params.get(name)
                    if current is None or abs(value - current) > (0 if high is None else 1e-9):
                        encoded = str(value).removesuffix(".0") if high is None else f"{value:.9g}"
                        changes.append(f"SET {name} {encoded}")
                        requested[name] = value
            except (KeyError, ValueError) as e:
                self.log(str(e), True)
                return
            if not changes:
                self.log("参数没有变化")
                return
            detail = ""
            if "head_motor_kd" in requested:
                kd = requested["head_motor_kd"]
                if kd < 5 / (2 * 4095):
                    detail += "\nKd 编码为 0，头部只剩力矩前馈，可能下坠。"
                else:
                    detail += "\nKd 同时影响回平和手动控制。过高可能引起抖动或过大的力矩。"
            if self.module == "yaw" and self.cascade_connected:
                params = {**self.wire.all_params, **requested}
                cap = yaw_cap(params)
                if requested.keys() & MODE_A_MIT_KEYS:
                    detail += "\nA 模式使用 ID7 内置位置 PD，软件限矩不限制内部 PD 输出。"
                elif cap is not None:
                    detail += f"\n串级有效限矩 {cap:g} N·m，取串级和共用限矩中的较小值。"
                if self.continuous_yaw():
                    detail += "\n连续串级版没有 ID7 独立超速或反馈力矩锁机。"
                elif (cap is not None and cap >= 9.5) or requested.get("yaw_rel_limit_nm", 0) >= 9.5:
                    detail += "\n警告：反馈达到 9.5 N·m 会锁机，10 N·m 只是 MIT 编码上限。"
                if requested.get("yaw_rate_kp", 0) >= 4:
                    detail += "\n警告：实车在速度 Kp 为 4 时出现过相对速度超限，建议先恢复到 1.5。"
                if requested.get("yaw_accel_deg_s2", 0) > 1500:
                    detail += "\n起速斜坡已超出原调试范围，快速换向可能造成冲击。"
                if requested.get("yaw_rate_limit", 0) > 420:
                    detail += "\n世界速度指令超过 420°/s，底盘可能跟不上。相对角会累积，有绕线风险。"
                if requested.keys() & (PID_KEYS | {"follow_kp", "follow_ki", "follow_kd"}):
                    detail += "\n请小步调节增益，过高或负增益可能引起振荡。"
                if self.rows and self.rows[-1].get("yc_phase") == 6:
                    detail += "\n正在周期往复，在线大幅提高增益可能引起振荡或超速。"
            if not messagebox.askokcancel("确认写入实车",
                    "以下更改立即影响 " + meta["name"] + "，重启后复原。" + detail + "\n\n" + "\n".join(changes)):
                return
            if self.send("\n".join(changes + ["GET"])):
                if self.module == "yaw":
                    self.yaw_write = requested
                    self.yaw_write_at = time.monotonic()
                    self.yaw_write_error = ""
                self.log("已发送设置，等待读回")
            return
        if not self.params:
            return
        try:
            # Never send a legacy all-wheel SET alongside individual gains.
            independent = all(k in self.params for k in WHEEL_PI_KEYS)
            skip = ("kp", "ki") if independent else WHEEL_PI_KEYS
            values = {k: number(self.entries[k].get(), low, high, label)
                      for k, (label, _, low, high) in PARAMS.items()
                      if k in self.params and k not in skip}
        except ValueError as e:
            self.log(str(e), True)
            return
        if self.sim:
            if self.sim.preview:
                self.sim.stop()
            self.params.update(values)
            self.log("仿真参数已更新，输入速度后开始测试")
        elif self.sock:
            changes = []
            for k, v in values.items():
                if v != self.params[k]:
                    encoded = str(v).removesuffix(".0") if PARAMS[k][3] is None else f"{v:.9g}"
                    changes.append(f"SET chassis_{k} {encoded}")
            if changes and not messagebox.askokcancel("确认写入实车", "以下参数写入后立即生效，重启车端后复原。\n\n" +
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
            limit = min(.70, self.params["max_wheel_mps"])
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
        live = self.rows[-1] if self.rows else {}
        if live.get("yc_enabled"):
            self.start_cascade_auto(live)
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

    @staticmethod
    def static_ready(live):
        if live.get("s2_friction_mode"):
            return False
        if live.get("yc_continuous"):
            return (live.get("yc_active") and live.get("s1") == 3 and live.get("s2") == 1
                    and live.get("yc_phase") in (0, 5))
        return live.get("yc_ready")

    def start_cascade_auto(self, live):
        if live.get("s2_friction_mode"):
            self.log("普通驾驶时 S2 上位会启动摩擦轮。串级整定请用 GKD_YAW_TEST=cascade。", True)
            return
        if not (self.sock and self.wire.all_params and live.get("yc_active") and
                self.static_ready(live) and live.get("s2") == 1 and
                all(abs(live.get(f"ch{i}", 0)) <= 35 for i in range(4))):
            self.log("串级自动整定未启动。请保持 S1 中位、摇杆居中、S2 上位并等待就绪", True)
            return
        if "yc_osc_center_deg" not in live:
            self.log("车端缺少以当前角度为中心的往复功能，请先更新 NUC", True)
            return
        warning = ("将使用高速工况进行自动整定。"
                   "先比较静止抖动，再执行 30° / 0.5 s 往复，四轮会跟随旋转。"
                   "确认场地、线缆和独立急停，整定期间可按 Esc 中止。")
        if not messagebox.askokcancel("Yaw 串级自动整定", warning +
                "\n\n保持 S1 中位、摇杆居中、S2 上位。"
                "静止阶段结束后，GUI 会提示你只把 S2 拨到中位开始高速往复。", default="cancel"):
            return
        # The confirmation dialog runs a nested Tk event loop. Recheck live data.
        if (not self.sock or not self.rows or not self.static_ready(self.rows[-1]) or
                time.monotonic() - self.last_rx > .15):
            self.log("当前遥测未就绪，请确认静止状态后再开始", True)
            return
        try:
            self.cascade_auto = CascadeAutoTune(self, amplitude=30.0, period=.5)
        except (KeyError, ValueError, RuntimeError) as exc:
            self.cascade_auto = None
            self.log(f"串级自动整定未启动  {exc}", True)
            return
        self.sweeping = True
        self.sweep_ack = False
        self.sweep_trip = ""
        self.log("串级自动整定开始 · 静止阶段保持 S2 上位")

    def stop_sweep(self, reason="BUTTON"):
        if self.cascade_auto and not self.cascade_auto.done and not self.cascade_auto.stopped:
            self.cascade_auto.stop()
            self.sweeping = False
            self.sweep_ack = False
            return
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
        online = bool(self.sock and (live.get("ys_enabled") or live.get("yc_enabled")))
        positions = {1: "上", 2: "下", 3: "中"}
        s1, s2 = (positions.get(live.get(k), "?") for k in ("s1", "s2"))
        axes = [live.get(f"ch{i}", 0) for i in range(4)]
        moved = any(abs(x) > 35 for x in axes)
        rc = f"S1 {s1}位    S2 {s2}位    " + ("摇杆偏离" if moved else "摇杆居中")
        rc += "\nch0–3    " + "    ".join(f"{v:+.0f}" for v in axes)
        if not live.get("rc_ok"):
            rc = "遥控信号无效，请检查遥控器"
        self.sweep_rc.configure(text=rc if online else "", fg=RED if moved or not live.get("rc_ok") else TEAL)
        cascade = bool(self.sock and live.get("yc_enabled"))
        ready = bool(self.sock and ((self.static_ready(live) if cascade else live.get("ys_ready"))) and
                     not self.sweeping)
        auto_active = bool(cascade and self.cascade_auto and
                           not self.cascade_auto.done and not self.cascade_auto.stopped)
        self.sweep_end.configure(state="normal" if self.sock and
                                 (self.sweeping or phase in (1, 2) or auto_active) else "disabled")
        follow = self.sock and live.get("ys_follow")
        fine = self.sock and live.get("ys_fine")
        self.sweep_header.configure(text="串级自动整定 · 30° / 0.5 s" if cascade else
                                   "精调 · 43° 往返 / 20 组 / 约 148 秒" if fine else
                                   "ID7  ·  ±3°  /  9 组  /  约 54 秒" if online else "ID7  ·  等待专用模式")
        self.sweep_begin.configure(state="normal" if ready else "disabled",
                                   text="开始串级自动整定" if cascade else
                                   "开始精调 · 底盘会转" if fine else "联动整定 · 底盘会转" if follow else "开始单轴整定")
        if not self.sock:
            msg = "请先启动车端程序，再点「连接实车」。"
        elif not live:
            msg = "正在等待车端数据…"
        elif cascade and live.get("s2_friction_mode"):
            msg = "普通驾驶时 S2 上位会启动摩擦轮。串级整定请用 GKD_YAW_TEST=cascade。"
        elif cascade and self.cascade_auto:
            msg = self.cascade_auto.status(live)
        elif cascade:
            msg = "当前是串级控制。保持 S2 上位静止后，点击开始串级自动整定。"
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
        layout = (cascade, self.continuous_yaw(), self.proportional_follow(), self.drive_pd())
        if getattr(self.yaw_tabs, "cascade_layout", None) == layout:
            return
        self.yaw_tabs.cascade_layout = layout
        self.yaw_tabs.tab(0, text="B 串级" if cascade else "旧环")
        self.yaw_tabs.tab(1, text="A / 归位" if cascade else "归位")
        self.pid_grid.pack_forget()
        if cascade:
            self.pid_grid.pack(fill="x", pady=3)
        for name, entry in self.dm_entries.items():
            if name in PID_KEYS:
                continue
            if (name.startswith(("follow_", "yaw_rel_")) or name in CASCADE_KEYS | LEGACY_KEYS | UNUSED_CONTINUOUS
                    | {"yaw_accel_deg_s2", "yaw_max_torque_nm", "yaw_ch0_sign"}):
                entry.master.pack_forget()
                if name not in self.hidden_yaw_params(cascade):
                    entry.master.pack(fill="x", pady=2)

        self.follow_note.pack_forget()
        if self.drive_pd() or self.proportional_follow():
            self.follow_note.configure(text=(
                "A 模式手动转向，B 模式多圈 PD 跟随。\n跟随轮速分量上限 ±0.70 m/s。"
                if self.drive_pd() else "单圈比例跟随，跨 ±180° 时换向。\n跟随与 ch0 转向合计上限 ±0.50 m/s。"))
            self.follow_note.pack(anchor="w", pady=8)

    def show_cascade(self):
        self.yaw_layout(True)
        if self.yaw_tabs.index("current") == 4:
            return
        self.yaw_tabs.select(5)
        for k, flag in self.toggles.items():
            flag.set(k in ("world", "world_tgt", "rate", "gyro", "velocity", "tff"))
        self.layout_yaw_curves()

    def request_goal(self, kind):
        d = self.rows[-1] if self.rows else {}
        if not (self.sock and self.cascade_connected and not self.sim and not self.snapshot and not self.sweeping
                and d.get("yc_active") and d.get("yc_ready") and time.monotonic() - self.last_rx <= .12):
            self.log("未就绪。恢复实时显示，摇杆居中，S1 中位，S2 " +
                     ("中位，提交即执行。" if self.continuous_yaw() else "上位，等待静止。"), True)
            return
        try:
            degrees = number(self.goal_angle.get(), -180, 180, "目标角度")
        except ValueError as exc:
            self.log(str(exc), True)
            return
        if self.send(f"YGO {kind} {degrees:.7g} {d['t']:.4f}"):
            self.log("已发送，车端接收即执行" if self.continuous_yaw() else "等待车端接收目标，请保持 S2 上位")

    def request_osc(self):
        d = self.rows[-1] if self.rows else {}
        if not (self.sock and self.cascade_connected and not self.sim and not self.snapshot and not self.sweeping
                and d.get("yc_active") and d.get("yc_ready") and time.monotonic() - self.last_rx <= .12):
            self.log("未就绪。恢复实时显示，摇杆居中，S1 中位，S2 " +
                     ("中位，提交即执行。" if self.continuous_yaw() else "上位，等待静止。"), True)
            return
        if "yc_osc_center_deg" not in d:
            self.log("旧版 NUC 会追向世界零度，请先切换到新版再往复", True)
            return
        try:
            degrees = number(self.osc_angle.get(), -180, 180, "周期振幅")
            if abs(degrees) < .5:
                raise ValueError("周期振幅绝对值不能小于 0.5°")
            period = number(self.osc_period.get(), .5, 120, "周期时间")
        except ValueError as exc:
            self.log(str(exc), True)
            return
        if self.send(f"YOSC {degrees:.7g} {period:.7g} {d['t']:.4f}"):
            demand, warn = yaw_osc_demand(degrees, period, d)
            self.log("已发送往复目标  ·  " + demand + "  " + warn, bool(warn))

    def request_head_move(self):
        d = self.rows[-1] if self.rows else {}
        if not (self.sock and self.cascade_connected and not self.sim and not self.snapshot and not self.sweeping
                and d.get("yc_active") and d.get("yc_ready") and time.monotonic() - self.last_rx <= .12):
            self.log("未就绪。恢复实时显示，摇杆居中，S1 中位，S2 " +
                     ("中位，提交即执行。" if self.continuous_yaw() else "上位，等待静止。"), True)
            return
        try:
            yaw = number(self.head_move_yaw.get(), -180, 180, "Yaw 相对转角")
            pitch = number(self.head_move_pitch.get(), -30, 30, "头部抬/低角度")
        except ValueError as exc:
            self.log(str(exc), True)
            return
        if self.send(f"YMOVE REL {yaw:.7g} {pitch:.7g} {d['t']:.4f}"):
            self.log("已发送 Yaw 和头部联动目标")

    def display_head_move(self, live):
        if not hasattr(self, "head_move_btn"):
            return
        now = time.monotonic()
        active = self.cascade_connected and live.get("yc_active") and now - self.last_rx <= .12
        ready = active and live.get("yc_ready") and not self.snapshot and not self.sweeping
        self.head_move_btn.configure(state="normal" if ready else "disabled")
        self.head_move_hold.configure(state="normal" if self.cascade_connected else "disabled")
        def fmt(key):
            v = live.get(key)
            return "—" if v is None else f"{v:+.2f}°"
        self.head_move_info.configure(text=(
            f"世界 Pitch 目标  {fmt('pitch_target_deg')}   IMU  {fmt('imu_pitch_deg')}\n"
            f"ID7 编码器   {fmt('yaw_actual_deg')}   世界 yaw {fmt('yaw_world_deg')}\n"
            f"4310 编码器角度  {fmt('head_actual_deg')}"))
        status = "等待连接普通驾驶版串级控制"
        if self.cascade_connected:
            status = "等待归位并进入 B 模式" if now - self.last_rx <= .12 else "遥测超时，禁止提交"
            if live.get("rearm_blocked"):
                status = "保护锁定，请先检查锁定原因"
            if active:
                status = ("可提交 · 保持 S2 上位" if ready else
                          {1: "联动目标暂存 · 10 秒内 S2 回中位", 2: "正在转动（Yaw+头部）",
                           3: "已到位", 4: "遥控器接管", 5: "已取消 · 保持当前姿态",
                           6: "周期运动 · 按 Esc 取消"}.get(
                               int(live.get("yc_phase", 0)), "保持中 · S2 上位静止后可提交"))
        if active and live.get("yc_continuous") and (ready or live.get("yc_phase") in (0, 5)):
            status = "S2 中位 · 联动提交即执行" if ready else "S1、S2 中位且摇杆居中可提交"
        self.head_move_status.configure(text=status)

    def display_goal(self, d, now):
        try:
            amplitude = number(self.osc_angle.get(), -180, 180, "振幅")
            period = number(self.osc_period.get(), .5, 120, "周期")
            if abs(amplitude) < .5:
                raise ValueError
            demand, warn = yaw_osc_demand(amplitude, period, d)
            self.osc_hint.configure(text=demand + ("  " + warn if warn else ""), fg=RED if warn else MUTED)
        except ValueError:
            self.osc_hint.configure(text="振幅绝对值 0.5–180°，周期 0.5–120 s", fg=RED)
        active = self.cascade_connected and d.get("yc_active") and now - self.last_rx <= .12
        ready = active and d.get("yc_ready") and not self.snapshot and not self.sweeping
        for b in self.goal_buttons:
            b.configure(state="normal" if ready else "disabled")
        if hasattr(self, "osc_btn"):
            anchored = "yc_osc_center_deg" in d
            self.osc_btn.configure(state="normal" if ready and anchored else "disabled")
            if self.cascade_connected and not anchored:
                self.osc_hint.configure(text="旧版 NUC 会追向世界零度，请更新后往复", fg=RED)
        self.goal_hold.configure(state="normal" if self.cascade_connected else "disabled")
        status, numbers = "等待连接普通驾驶版串级控制", ""
        if self.cascade_connected:
            status = "等待归位并进入 B 模式" if now-self.last_rx <= .12 else "遥测超时，禁止提交"
            if d.get("rearm_blocked"):
                status = "保护锁定，请先检查锁定原因"
            if active:
                status = ("可提交目标 · 保持 S2 上位" if ready else
                          {1: "目标暂存 · 10 秒内 S2 回中位", 2: "正在转向", 3: "已到位",
                           4: "遥控器接管", 5: "已取消 · 保持当前世界角",
                           6: "周期运动中 · 按 Esc 取消"}.get(int(d["yc_phase"]), "保持中 · S2 上位静止后可提交"))
                if d.get("yc_continuous") and (ready or d.get("yc_phase") in (0, 5)):
                    status = "S2 中位 · 目标提交即执行" if ready else "S1、S2 中位且摇杆居中可提交"
                if self.snapshot:
                    status += " · 绘图已暂停"
                numbers = (f"世界角 {d['yaw_world_deg']:+.2f}°   目标 {d['yc_goal_deg']:+.2f}°\n"
                           f"速度误差 {d['yc_rate_error_deg_s']:+.1f}°/s   " +
                           ("力矩限幅" if d.get("yc_saturated") else "纯力矩"))
                if int(d.get("yc_phase", 0)) in (1, 6) and d.get("yc_osc_period", 0) > 0:
                    if d["yc_phase"] == 1 and "yc_osc_center_deg" in d:
                        numbers = f"回中时取当前朝向 {d['yaw_world_deg']:+.1f}°"
                    numbers += f"\n周期 ±{d.get('yc_osc_amp', 0):g}° / {d['yc_osc_period']:g} s"
                    if d["yc_phase"] == 6 and "yc_osc_center_deg" in d:
                        numbers += f"   中心 {d['yc_osc_center_deg']:+.1f}°"
        self.goal_status.configure(text=status)
        self.goal_numbers.configure(text=numbers)

    def stop(self, reason="BUTTON"):
        if self.sweeping and self.cascade_auto:
            self.stop_sweep(reason)
            return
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
        if self.cascade_auto and not self.cascade_auto.done and not self.cascade_auto.stopped:
            self.cascade_auto.stop(restore=False)
        self.cascade_auto = None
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
        name = ("sim" if self.sim else "infantry_tunnel") + time.strftime("_%Y%m%d_%H%M%S.csv")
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
            target = self._fmt_dm(live["pitch_target_deg"], "°") if "pitch_target_deg" in live else "—"
            encoder = self._fmt_dm(live["head_actual_deg"], "°") if "head_actual_deg" in live else "—"
            imu = self._fmt_dm(live["imu_pitch_deg"], "°") if "imu_pitch_deg" in live else "—"
            return f"模式 {mode_txt}  ·  世界 Pitch 目标 {target}  ·  编码器 {encoder}  ·  IMU {imu}"
        if self.module == "trigger":
            return f"状态 {live.get('trigger_status', 0):.0f}  ·  fire={live.get('fire', 0):.0f}  摩擦轮达标={live.get('friction_ready', 0):.0f}"
        if self.module == "yaw":
            return f"世界闭环={'开' if live.get('yaw_world_control', 0) else '关'}  ·  模式 {mode_txt}"
        if self.module == "friction":
            return f"摩擦轮指令={live.get('friction_on', live.get('fire', 0)):.0f}  ·  摩擦轮达标={live.get('friction_ready', 0):.0f}"
        return ""

    def _dm_advice(self, live):
        if self.sim:
            return "离线仿真仅演示曲线；连接实车后可修改并读回参数"
        if not (self.sock and live):
            return "等待车端遥测数据"
        if live.get("ys_enabled") and live.get("ys_phase") == 0 and live.get("rearm_blocked"):
            return "首次使能将带动头部、颈部和云台归位，请先确认安全。"
        if live.get("rearm_blocked"):
            if self.module == "yaw" and live.get("lock_yaw_trip_deg_s", 0) > 0:
                return (f"锁定时 ID7 {live['lock_yaw_velocity_deg_s']:+.1f}°/s  ·  "
                        f"阈值 {live['lock_yaw_trip_deg_s']:.0f}°/s  ·  "
                        f"IMU {live['lock_yaw_world_deg_s']:+.1f}°/s")
            return f"{live.get('last_lock_reason') or '请检查车端日志'}   ·   锁定时 ID7 速度 {live['lock_yaw_velocity_deg_s']:+.1f}°/s"
        if live.get("fault"):
            return "整机保护锁定，请检查车端日志和故障原因"
        if self.module == "neck":
            return f"预紧 {live.get('preload_nm', 0):.2f} N·m  ·  重力基准 {live.get('gravity_hold_nm', 0):.2f} N·m"
        if self.module == "head":
            return "模式 A 由 IMU pitch 自动水平；模式 B 用 ch1 手动抬头/低头"
        if self.module == "trigger":
            return f"线圈 {live.get('trigger_temp_rot', 0):.0f}°C / MOS {live.get('trigger_temp_mos', 0):.0f}°C  ·  shoot_allowed={live.get('shoot_allowed', 0):.0f}"
        if self.module == "yaw":
            cap = yaw_cap(live)
            if live.get("yc_active") and cap is not None and "yaw_tff_nm" in live:
                state = "已饱和" if live.get("yc_saturated") else "未饱和"
                if live.get("yc_torque_scale", 1) < 1:
                    state = f"同向力矩 {live['yc_torque_scale']:.0%}"
                if cap == 0:
                    state = "输出禁用"
                text = f"指令 {live['yaw_tff_nm']:+.2f} N·m  ·  有效限矩 {cap:g} N·m  ·  {state}"
                if live.get("yc_phase") == 6 and live.get("yc_osc_period", 0) > 0:
                    demand, warn = yaw_osc_demand(live.get("yc_osc_amp", 0), live["yc_osc_period"], live)
                    text += "  ·  " + (warn or demand)
                else:
                    text += f"  ·  跟随 {live.get('follow_w_mps', 0):+.3f} m/s"
                return text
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
        if self.module == "yaw" and (self.simple_curves != self.simple_yaw() or
                                     self.continuous_curves != self.continuous_yaw()):
            self.layout_yaw_curves()
        diagnostic = self.module == "yaw" and {k for k, v in self.toggles.items() if v.get()} == self.id7_channels()
        replay = bool(diagnostic and self.yaw_trip_rows and not self.snapshot)
        if replay:
            rows = self.yaw_trip_rows
        self.title.configure(text="ID7   /   锁机回放" if replay else f"{meta['name']}   /   实时波形")
        self.dm_title.configure(text=meta["name"])
        self.dm_sub.configure(text=meta["bus"])
        locked = bool(self.sock and live.get("rearm_blocked"))
        self.dm_state.configure(text=self._dm_state(live), fg=RED if locked else TEAL if (self.sock and live) else MUTED)
        self.dm_hint.configure(wraplength=240, justify="left", fg=RED if locked else MUTED,
            text=("排除故障后，摇杆回中，S1 中位，S2 上位保持 0.5 秒再回中位保持 0.4 秒。"
                  if locked else "应用前请检查所有标签页。实车确认后写入并读回。"
                  if self.module in ("yaw", "neck", "head") else "应用后将自动读回参数。"))
        if self.module in ("neck", "head") and self.sock and live and not locked:
            if f"{self.module}_tau_est_nm" not in live or (
                    self.module == "head" and not {"pitch_target_deg", "head_actual_deg", "imu_pitch_deg",
                                                   "pitch_plan_deg_s", "head_mit_vel_deg_s"} <= live.keys()):
                self.dm_hint.configure(text="旧版车端缺少部分通道。缺失值显示为 —，请更新 NUC。", fg=RED)
        if self.module == "head":
            self.display_head_move(live)
        if self.module == "yaw":
            self.sweep_display(live)
            self.display_goal(live, now)
            if self.sock and live:
                self.yaw_layout(bool(live.get("yc_enabled")))
            if self.cascade_connected and not locked:
                if self.continuous_yaw() and live.get("mode") == ord("A") and not live.get("homing"):
                    if MODE_A_MIT_KEYS <= live.keys():
                        self.dm_hint.configure(text=(
                            f"A 模式 · MIT 位置 PD · 1 ms\n"
                            f"Kp {live['yaw_mode_a_mit_kp']:g}   Kd {live['yaw_mode_a_mit_kd']:g}"))
                    else:
                        self.dm_hint.configure(text="A 模式 · 编码器回正")
                elif self.continuous_yaw():
                    self.dm_hint.configure(text=(
                        f"连续串级 PID  ·  1 ms  ·  上限 {live['yaw_rate_limit']:.0f}°/s\n"
                        "松杆后继续跟踪累计目标角"))
                elif self.simple_yaw():
                    self.dm_hint.configure(text=(
                        f"简化串级 PID  ·  世界上限 {live['yaw_rate_limit']:.0f}°/s\n"
                        f"ID7 相对速度达到 {live['yaw_rel_trip_deg_s']:.0f}°/s 锁机"))
                elif "yaw_rel_trip_deg_s" in live:
                    state = ("松杆减速" if live.get("yaw_release_brake") else
                             "反打减速" if live.get("yc_reverse_brake") else
                             "相对速度预限" if live.get("yc_rel_limited") else "正常")
                    hint = (f"世界上限 {live['yaw_rate_limit']:.0f}°/s  ·  {state}\n"
                            f"ID7 相对速度保护 {live['yaw_rel_trip_deg_s']:.0f}°/s")
                    # Early firmware did not report the base threshold and used 220°/s.
                    base = live.get("yaw_rel_base_deg_s", 220)
                    if live.get("yaw_release_brake") and live["yaw_rel_trip_deg_s"] > base:
                        hint += f"\n超过 {base:.0f}°/s 已持续 {live.get('yaw_over_ms', 0):.0f} / 80 ms"
                    self.dm_hint.configure(text=hint)
                else:
                    self.dm_hint.configure(text="旧版车端未上报相对速度保护阈值，请核对车端配置。")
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
            invalid = k == "id7_diff" and rows and not rows[-1].get("yc_id7_diff_valid")
            self.readings[k].configure(text="—" if v is None or invalid else self._fmt_dm(v, unit))
            if flag.get() and v is not None:
                dashed = k in ("target", "world_tgt", "cmd", "rate", "id7_pred") or (
                    self.module in ("neck", "head") and k in ("plan", "pitch_plan", "mit_vel", "tff", "tau_est"))
                series.append((k, name, unit, color, channel, dashed))
        speed_view = None
        if self.module == "yaw":
            speed_view = self.speed_view(rows[-1] if rows else {}, series)
            keys = {s[0] for s in series}
            if replay:
                hint = "红点为锁存速度，时间取首帧锁定遥测。解除锁定后恢复实时显示"
            elif self.yaw_trip_rows and not self.snapshot:
                hint = "点击「ID7 诊断」回看锁机前 1 秒"
            elif diagnostic:
                hint = ("蓝线为 ID7 原始反馈，橙线为角度差分" if self.continuous_yaw()
                        else "蓝线为 ID7 原始反馈，橙线为角度差分。超速判断使用原始反馈" if self.simple_yaw()
                        else "蓝线为 ID7 原始反馈，紫色虚线为预测。硬保护使用原始反馈")
            elif {"rate", "velocity"} <= keys and "gyro" not in keys:
                gap = rows[-1]["yaw_target_rate_deg_s"] - rows[-1]["yaw_velocity_deg_s"]
                hint = f"世界目标 − ID7 相对速度 {gap:+.2f}°/s，含底盘转速。看闭环误差请点「速度对比」"
            else:
                hint = "世界目标与 IMU 同参考系，ID7 为相对速度。滚轮缩放，双击复位"
            self.analysis_hint.configure(text=hint)
        self.plot.draw_series(rows, series, 1 if replay else int(self.window.get().split()[0]), speed_view=speed_view)
        for j, (title, channel, unit) in enumerate(meta["metrics"]):
            self.metric_titles[j].configure(text=title)
            v = rows[-1].get(channel) if rows else None
            self.metrics[j].configure(text="—" if v is None else self._fmt_dm(v, unit))
        saturated = self.module == "yaw" and live.get("yc_active") and live.get("yc_saturated")
        self.advice.configure(text=self._dm_advice(live), fg=RED if locked or saturated else TEAL)
        hz = 0
        if len(rows) > 1:
            count = min(100, len(rows)-1)
            span = rows[-1]["t"] - rows[-count-1]["t"]
            hz = round(count/span) if span > 0 else 0
        self.rate.configure(text="锁机回放" if replay else "已冻结" if self.snapshot else (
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
        limit = min(.70, self.params.get("max_wheel_mps", DEFAULTS["max_wheel_mps"]))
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
        if self.cascade_auto and self.sweeping:
            try:
                auto = self.cascade_auto
                auto.tick(now)
            except (OSError, RuntimeError, ValueError) as exc:
                auto.stop()
                self.log(f"串级自动整定中止  {exc}", True)
            if auto.done or auto.stopped:
                self.sweeping = False
                self.sweep_ack = False
        if now - self.last_draw >= 0.045:
            self.draw(now)
            self.last_draw = now
        if self.fine_window:
            self.fine_window.refresh(now)
        self.timer = self.root.after(10, self.loop)

    def close(self):
        self.root.after_cancel(self.timer)
        if self.aim_monitor and self.aim_monitor.window.winfo_exists():
            self.aim_monitor.close()
        self.disconnect("", reason="CLOSE")
        self.root.destroy()


class AimMonitor:
    WINDOWS = (5, 10, 30, 60)
    # Lane, caption, unit, colour, channel, dashed
    CURVES = (
        ("Yaw", "Yaw 目标", "°", "#ffbd68", "plot_yaw_world_target_deg", True),
        ("Yaw", "Yaw IMU", "°", "#43e4cc", "yaw_world_deg", False),
        ("Pitch", "Pitch 目标", "°", "#ffbd68", "pitch_target_deg", True),
        ("Pitch", "Pitch IMU", "°", "#43e4cc", "imu_pitch_deg", False),
        ("误差", "Yaw 误差", "°", "#ff8b99", "plot_yaw_error_deg", False),
        ("误差", "Pitch 误差", "°", "#a69cff", "pitch_error_deg", False),
        ("角速度", "Yaw 目标速度", "°/s", "#ffbd68", "plot_yaw_target_rate_deg_s", True),
        ("角速度", "Yaw IMU 速度", "°/s", "#43e4cc", "yaw_world_rate_deg_s", False),
        ("力矩", "Yaw 下发", "N·m", "#ffbd68", "yaw_tff_nm", True),
        ("力矩", "Yaw 反馈", "N·m", "#43e4cc", "yaw_torque", False),
    )

    def __init__(self, parent, host):
        self.window = win = tk.Toplevel(parent, bg=BG)
        win.title("GKD  |  自瞄实时监控")
        win.geometry(f"{min(1320,win.winfo_screenwidth()-40)}x{min(850,win.winfo_screenheight()-95)}")
        win.minsize(1040, 640)
        win.protocol("WM_DELETE_WINDOW", self.close)
        self.reader = self.frozen = None
        self.rows = deque(maxlen=12000)
        self.path = self.frozen_path = ""
        self.last_rx = 0
        self.message = "未连接"
        self.dirty = True
        self.seconds = tk.IntVar(win, 10)
        self.position = tk.DoubleVar(win)

        bar = box(win, DARK)
        bar.pack(fill="x")
        label(bar, "自瞄实时监控", 19, WHITE, True).pack(side="left", padx=18, pady=14)
        label(bar, "只读 SSH", 13, "#97b5d2").pack(side="left", padx=8)
        self.address = field(bar, "fish@" + host, 23, True)
        self.address.pack(side="left", ipady=4)
        self.connect_btn = button(bar, "连接 NUC", self.connect, "#35d5bf")
        self.connect_btn.pack(side="left", padx=10)
        button(bar, "导出当前窗口", self.save, "#2b425f", WHITE).pack(side="right", padx=(8, 16))
        button(bar, "打开本地 CSV", self.open_csv, "#2b425f", WHITE).pack(side="right")

        body = box(win, BG)
        body.pack(fill="both", expand=True, padx=14, pady=8)
        info = box(body, BG)
        info.pack(fill="x", pady=(0, 8))
        self.status = label(info, "", 14, TEAL, True, anchor="w")
        self.status.pack(side="left", padx=(0, 14))
        self.filename = label(info, "", 13, MUTED, anchor="e")
        self.filename.pack(side="right", fill="x", expand=True)
        cards = box(body, BG)
        cards.pack(fill="x")
        self.metrics = {}
        for i, (_, title, _, _, key, _) in enumerate(self.CURVES[:6]):
            cards.columnconfigure(i, weight=1, uniform="metrics")
            card = box(cards)
            card.grid(row=0, column=i, sticky="ew", padx=(0 if i == 0 else 3, 0))
            label(card, title, 13, MUTED).pack(pady=(6, 0))
            color = "#ae4758" if i >= 4 else (INK, TEAL)[i % 2]
            metric = label(card, "—", 21, color, True)
            metric.pack(pady=(1, 7))
            self.metrics[key] = metric

        tools = box(body, BG)
        tools.pack(fill="x", pady=8)
        self.pause_btn = button(tools, "暂停回看", self.pause, TEAL, WHITE)
        self.pause_btn.pack(side="left")
        label(tools, "时间窗", 13, MUTED).pack(side="left", padx=(16, 5))
        for seconds in self.WINDOWS:
            tk.Radiobutton(tools, text=f"{seconds} s", variable=self.seconds, value=seconds,
                           command=self.redraw, indicatoron=False, relief="flat", bd=0, padx=10,
                           pady=5, bg=WHITE, fg=INK, selectcolor="#b5ebe4", font=font(14),
                           cursor="hand2").pack(side="left", padx=1)
        self.sample = label(tools, "", 14, INK, True)
        self.sample.pack(side="right")

        legend = box(body, DARK)
        legend.pack(fill="x")
        self.enabled = {}
        for lane, title, _, color, key, _ in self.CURVES:
            var = self.enabled[key] = tk.BooleanVar(win, lane != "力矩")
            tk.Checkbutton(legend, variable=var, text=title, command=self.redraw, font=font(13),
                           fg=color, activeforeground=WHITE, bg=DARK, activebackground=DARK,
                           selectcolor="#263e59", bd=0, cursor="hand2").pack(
                               side="left", expand=True, pady=5)
        self.plot = Plot(body)
        self.plot.pack(fill="both", expand=True)
        for event in ("<Configure>", "<Motion>", "<Leave>"):
            self.plot.bind(event, self.redraw, add="+")
        self.plot.bind("<MouseWheel>", self.zoom)
        scrub = box(body, BG)
        scrub.pack(fill="x", pady=(7, 3))
        label(scrub, "回看", 13, MUTED).pack(side="left")
        self.slider = ttk.Scale(scrub, variable=self.position, command=self.seek)
        self.slider.pack(side="left", fill="x", expand=True, padx=12)
        self.clock = label(scrub, "—", 14, INK, True)
        self.clock.pack(side="right")
        label(body, "滚轮缩放 · 拖动时间轴暂停回看 · 悬停读数     |     虚线为目标或下发值。"
              "Yaw 目标与误差仅在世界角控制时显示。日志不含视觉接管状态。", 13, MUTED).pack(anchor="w")
        self.tick()

    def redraw(self, event=None):
        self.dirty = True

    def zoom(self, event):
        index = self.WINDOWS.index(self.seconds.get()) + (-1 if event.delta > 0 else 1)
        if 0 <= index < len(self.WINDOWS):
            self.seconds.set(self.WINDOWS[index])
            self.redraw()

    def pause(self):
        if self.frozen is None:
            if not self.rows:
                return
            self.frozen = list(self.rows)
            self.frozen_path = self.path
            self.pause_btn.configure(text="返回最新")
        else:
            self.frozen = None
            self.pause_btn.configure(text="暂停回看")
        self.redraw()

    def seek(self, value):
        if self.frozen is None:
            self.pause()
        self.redraw()

    def visible(self):
        rows = self.frozen if self.frozen is not None else list(self.rows)
        if not rows:
            return []
        end = len(rows)
        if self.frozen is not None:
            end = max(1, bisect_right(rows, self.position.get(), key=lambda row: row["t"]))
        start = bisect_left(rows, rows[end-1]["t"] - self.seconds.get(), hi=end,
                            key=lambda row: row["t"])
        return rows[start:end]

    def reset(self, path):
        self.path = path
        self.rows.clear()
        self.last_rx = 0
        self.message = "等待日志写入" if path else "等待 NUC 生成日志"
        self.redraw()

    def disconnect(self, message="已断开"):
        if self.reader:
            self.reader.stop()
            self.reader = None
        self.last_rx = 0
        self.message = message
        self.connect_btn.configure(text="连接 NUC")
        self.address.configure(state="normal")

    def start(self, **source):
        self.disconnect()
        if self.frozen is not None:
            self.pause()
        self.reader = aim_stream.Reader(**source)
        self.reset("")
        self.address.configure(state="disabled")
        self.connect_btn.configure(text="断开" if "address" in source else "取消读取")
        self.message = "正在连接，如需密码请切到启动 GUI 的命令行窗口输入" if "address" in source else "读取中"

    def connect(self):
        if self.reader:
            self.disconnect()
            return
        try:
            self.start(address=self.address.get().strip())
        except ValueError as exc:
            self.message = str(exc)

    def open_csv(self):
        path = filedialog.askopenfilename(parent=self.window, filetypes=[("CSV", "*.csv")])
        if path:
            self.start(path=path)

    def save(self):
        rows = self.visible()
        if not rows:
            messagebox.showinfo("导出", "当前窗口没有可导出的数据", parent=self.window)
            return
        path = filedialog.asksaveasfilename(parent=self.window, defaultextension=".csv",
                                            initialfile=f"aim_{rows[0]['t']:.2f}_{rows[-1]['t']:.2f}.csv",
                                            filetypes=[("CSV", "*.csv")])
        if path:
            try:
                aim_stream.export(path, rows)
            except OSError as exc:
                messagebox.showerror("导出失败", str(exc), parent=self.window)

    def draw(self):
        self.dirty = False
        data = self.frozen if self.frozen is not None else self.rows
        self.filename.configure(text=self.frozen_path if self.frozen is not None else self.path)
        self.slider.configure(from_=data[0]["t"] if data else 0, to=data[-1]["t"] if data else 1)
        if self.frozen is None:
            self.position.set(data[-1]["t"] if data else 0)
        rows = self.visible()
        series = [(key, title, unit, color, key, dash)
                  for _, title, unit, color, key, dash in self.CURVES if self.enabled[key].get()]
        groups = {item[4]: item[0] for item in self.CURVES}
        self.plot.draw_series(rows, series, self.seconds.get(), groups=groups)
        row = rows[-1] if rows else {}
        for key, widget in self.metrics.items():
            widget.configure(text=f"{row[key]:.3f}°" if row.get(key) is not None else "—")
        self.clock.configure(text=f"{row['t']:.2f} / {data[-1]['t']:.2f} s" if row else "—")
        self.sample.configure(text=(f"{row['mode']}  ·  {row['state']}     S1  {row['s1']:g}     "
                                    f"S2  {row['s2']:g}      {len(rows)} 点") if row else "")

    def tick(self):
        now = time.monotonic()
        while self.reader and time.monotonic() - now < .008:
            try:
                event, payload = self.reader.events.get_nowait()
            except queue.Empty:
                break
            if event == "file":
                self.reset(payload)
            elif event == "row":
                row, self.last_rx = payload
                self.rows.append(row)
                self.message = "已有记录 · 等待新数据"
                if self.frozen is None:
                    self.redraw()
            elif event == "end":
                self.disconnect(payload)
        live = self.last_rx and now - self.last_rx < 1
        status = "●  实时接收" if live else ("日志停止更新" if self.last_rx else self.message)
        if self.frozen is not None:
            status = "画面已暂停   |   " + status
        self.status.configure(text=status, fg=TEAL if live and self.frozen is None else MUTED)
        if self.dirty:
            self.draw()
        self.timer = self.window.after(max(1, 33 - int((time.monotonic()-now)*1000)), self.tick)

    def close(self):
        self.window.after_cancel(self.timer)
        self.disconnect()
        self.window.destroy()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="192.168.1.10")
    parser.add_argument("--port", type=int, default=9001)
    args = parser.parse_args()
    app = tk.Tk()
    Scope(app, args.host, args.port)
    app.mainloop()
