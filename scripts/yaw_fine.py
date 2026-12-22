"""ID7 follow tuning report. The NUC owns the experiment and all scores."""
import csv
import tkinter as tk
from tkinter import filedialog, ttk

GAINS = ("kp", "damp", "ff", "follow", "kd", "lead", "accel")
KEYS = ("yaw_pos_kp", "yaw_damp_nm_s_per_rad", "yaw_rate_ff", "follow_kp",
        "follow_kd", "follow_rate_ff", "yaw_accel_deg_s2")
METRICS = ("rms", "overshoot", "rebound", "settling", "angle", "effort")
HEADERS = ("组", "阶段", "得分", "Kp", "阻尼", "前馈", "跟随 P", "跟随 D", "跟随前馈", "加速度",
           "RMS", "超调 %", "回摆 °", "回稳 s", "角差 °", "负载")


def stage(group):
    for end, title in ((0, "预检"), (1, "基准"), (5, "世界环"), (7, "速度前馈"), (13, "底盘"),
                       (15, "加速度"), (17, "联合"), (18, "基准复测"), (20, "候选复测")):
        if group <= end:
            return title


class FineHistory:
    def __init__(self):
        self.results = {}
        self.curves = {}
        self.winner = self.current = 0
        self.status = "等待精调数据"
        self.recommendation = None

    def push(self, d):
        if not d.get("ys_fine"):
            return
        n, phase = int(d["ys_completed"]), int(d["ys_phase"])
        if phase == 4:
            self.status = "已中止 · " + (d.get("last_lock_reason") or "请查看车端日志")
            self.recommendation = None
            return
        if phase == 1:
            self.status = "等待车端确认"
            return
        if phase not in (2, 3):
            return
        self.winner = int(d["yf_winner"])
        if n and n not in self.results:
            self.results[n] = (n, stage(n), d["ys_score"],
                               *(d["yf_last_" + k] for k in GAINS),
                               *(d["yf_" + k] for k in METRICS))
        self.current = min(n + 1, 20) if d["yf_checked"] else 0
        if phase == 3:
            self.status = "20 组完成 · 已恢复原参数 · "
            if d["yf_accepted"] and self.winner in self.results and len(self.results) == 20:
                self.recommendation = dict(zip(KEYS, self.results[self.winner][3:10]))
                self.status += f"推荐第 {self.winner} 组，三次均分 {d['ys_best']:.2f}"
            else:
                self.status += "复测优势不足或数据不完整，保留基准"
            return
        self.status = (f"{stage(self.current)}   {self.current} / 20    ·    "
                       f"目标 {d['yaw_target_rate_deg_s']:+.1f}°/s    实测 {d['yaw_world_rate_deg_s']:+.1f}°/s")
        samples = self.curves.setdefault(self.current, [])
        if not samples or d["yf_time"] - samples[-1][0] >= .025:
            samples.append((d["yf_time"], d["yaw_target_rate_deg_s"], d["yaw_world_rate_deg_s"]))

    def ranked(self):
        return sorted(self.results.values(), key=lambda row: -row[2])


class FineWindow:
    def __init__(self, app):
        self.app = app
        self.win = w = tk.Toplevel(app.root)
        w.title("ID7  /  联动精调 · 速度与排名")
        w.geometry("980x620")
        w.minsize(900, 540)
        w.configure(bg="#f1f5f9")
        w.bind("<Escape>", lambda _: app.stop_sweep("ESC") if app.sweeping else w.withdraw())
        w.protocol("WM_DELETE_WINDOW", self.close)
        bar = tk.Frame(w, bg="#10283c", padx=15, pady=10)
        bar.pack(fill="x")
        self.stop = tk.Button(bar, text="终止整定   Esc", fg="white", bg="#c53848",
                              font=("Microsoft YaHei UI", -15, "bold"), relief="flat", command=app.stop_sweep)
        self.stop.pack(side="right")
        self.title = tk.Label(bar, text="", fg="white", bg=bar["bg"], font=("Microsoft YaHei UI", -16, "bold"))
        self.title.pack(side="left")
        self.progress = ttk.Progressbar(w, maximum=20)
        self.progress.pack(fill="x")
        footer = tk.Frame(w, bg=w["bg"], padx=12, pady=8)
        footer.pack(side="bottom", fill="x")
        self.apply = ttk.Button(footer, text="填入推荐参数", command=app.fill_recommendation)
        self.apply.pack(side="right")
        self.export = ttk.Button(footer, text="导出排名", command=self.save)
        self.export.pack(side="right", padx=6)
        self.hint = tk.Label(footer, text="", fg="#425976", bg=w["bg"])
        self.hint.pack(side="left")
        grid = tk.Frame(w)
        grid.pack(side="bottom", fill="x", padx=12)
        self.table = ttk.Treeview(grid, columns=HEADERS, show="headings", height=8)
        scroll = ttk.Scrollbar(grid, command=self.table.yview)
        scroll.pack(side="right", fill="y")
        self.table.configure(yscrollcommand=scroll.set)
        self.table.pack(fill="x", expand=True)
        self.table.tag_configure("winner", background="#cff4e9")
        for k, width in zip(HEADERS, (35,70,51,35,44,44,53,52,66,54,48,56,53,52,52,47)):
            self.table.column(k, width=width, anchor="center", minwidth=30)
            self.table.heading(k, text=k)
        self.chart = tk.Canvas(w, bg="white", highlightthickness=0)
        self.chart.pack(fill="both", expand=True, padx=12, pady=10)
        self.last = -1
        self.marker = None

    def close(self):
        if self.app.sweeping:
            self.app.stop_sweep("REPORT")
        self.win.withdraw()

    def save(self):
        if self.app.sweeping:
            return
        path = filedialog.asksaveasfilename(parent=self.win, initialfile="yaw_fine.csv", defaultextension=".csv")
        if path:
            try:
                with open(path, "w", encoding="utf-8-sig", newline="") as f:
                    writer = csv.writer(f)
                    writer.writerow(HEADERS)
                    writer.writerows(self.app.fine.ranked())
            except OSError as exc:
                self.app.log(str(exc), True)

    def refresh(self, now):
        if self.win.state() not in ("normal", "zoomed") or now - self.last < .1:
            return
        self.last = now
        h = self.app.fine
        self.stop.configure(state="normal" if self.app.sweeping else "disabled")
        self.export.configure(state="normal" if h.results and not self.app.sweeping else "disabled")
        self.apply.configure(state="normal" if self.app.can_fill_fine() else "disabled")
        self.title.configure(text=h.status)
        self.hint.configure(text="保留此窗口，连接同一车的普通模式，未使能时可填入并确认应用。" if h.recommendation else
                            "分数越高越好，绿色标记当前保留组。RMS 为匀速误差，单位 °/s。关闭本窗口将中止正在进行的精调。")
        marker = (id(h), len(h.results), h.winner)
        if marker != self.marker:
            self.marker = marker
            self.progress["value"] = len(h.results)
            self.table.delete(*self.table.get_children())
            for row in h.ranked():
                self.table.insert("", "end", values=[f"{v:.2f}" if isinstance(v, float) else v for v in row],
                                  tags=("winner",) if row[0] == h.winner else ())
        c = self.chart
        w, height = c.winfo_width(), c.winfo_height()
        c.delete("all")
        if w < 200 or height < 100:
            return
        prompt = self.app.confirmation_prompt(now)
        if prompt:
            self.title.configure(text="车端已收到请求，正在等待遥控确认")
            c.create_rectangle(0, 0, w, height, fill="#ffe4a3", outline="")
            c.create_text(w/2, height/2, text=prompt, justify="center", fill="#622c00",
                          font=("Microsoft YaHei UI", -22, "bold"), width=w-30)
            return
        def point(t, y):
            return (45+(w-70)*t/7.2, 36+(height-65)*(.5-y/80))
        for level in (-30,-20,-10,0,10,20,30):
            x,y = point(0,level)
            c.create_line(x,y,w-25,y,fill="#e3eaf2")
            c.create_text(x-19,y,text=str(level),fill="#627794")
        for i in range(8):
            c.create_text(point(i,0)[0],height-14,text=f"{i}s",fill="#627794")
        lines = [(h.current,1,"#64758a","目标 °/s"),(h.winner,2,"#da8125",f"保留组 {h.winner}"),
                 (h.current,2,"#007f77",f"当前组 {h.current}")]
        for j,(group,col,color,title) in enumerate(lines):
            if j==1 and not group:
                continue
            c.create_text(50+j*160,18,text="━  "+title,fill=color,anchor="w",font=("Microsoft YaHei UI",-14,"bold"))
            seq = [point(q[0],q[col]) for q in h.curves.get(group,())]
            if len(seq)>1:
                c.create_line(*seq,fill=color,width=2,dash=(5,4) if col==1 else ())
