"""Read-only replay of ID7 fine CSV data. Never connects to the control socket."""
import argparse
import csv
import hashlib
import math
import os
from pathlib import Path
import queue
import re
import shlex
import subprocess
import tempfile
import threading
import tkinter as tk
from tkinter import filedialog, messagebox, ttk

from yaw_fine import FineHistory, GAINS, HEADERS, METRICS, stage

CACHE = Path(__file__).resolve().parents[1] / "build" / "yaw_replay"
PLOTS = {
    "世界角速度": ("°/s", "yaw_world_rate_deg_s", "yaw_target_rate_deg_s"),
    "世界角位移": ("°", "yaw_world_deg", "yaw_world_target_deg"),
    "角度误差": ("°", "yaw_error_deg", None),
    "相对角": ("°", "yaw_rel_deg", None),
    "反馈力矩": ("N·m", "yaw_torque", "yaw_tff_nm"),
    "四轮平均速度": ("m/s", "wheel_mean", None),
}
FIELDS = ("t_s ys_fine ys_phase ys_completed ys_score ys_best yf_winner yf_checked yf_accepted "
          "yf_time yaw_target_rate_deg_s yaw_world_rate_deg_s yaw_world_deg yaw_world_target_deg "
          "yaw_error_deg yaw_rel_deg yaw_torque yaw_tff_nm csv_dropped").split()
FIELDS += ["yf_last_"+k for k in GAINS] + ["yf_"+k for k in METRICS]
FIELDS += [f"chassis_meas{i}" for i in range(4)]


def load_log(path):
    history = FineHistory()
    groups = {}
    last = None
    issue = ""
    terminal = False
    local = False
    with Path(path).open(encoding="utf-8-sig", newline="") as src:
        reader = csv.DictReader(src)
        missing = set(FIELDS) - set(reader.fieldnames or ())
        if missing:
            raise ValueError("缺少精调字段 " + ", ".join(sorted(missing)[:4]))
        for raw in reader:
            try:
                d = {k: float(raw[k]) for k in FIELDS}
                if not all(map(math.isfinite, d.values())):
                    raise ValueError()
                if d["ys_fine"] != 1:
                    raise ValueError()
                phase, n = int(d["ys_phase"]), int(d["ys_completed"])
                if (phase not in range(5) or n not in range(21) or phase != d["ys_phase"] or n != d["ys_completed"]
                        or d["yf_checked"] not in (0,1) or d["yf_accepted"] not in (0,1)
                        or d["yf_winner"] not in range(18) or not 0 <= d["yf_time"] <= 7.24):
                    raise ValueError()
            except (ValueError, TypeError, KeyError):
                if not groups:
                    raise ValueError(f"第 {reader.line_num} 行不是有效的精调记录") from None
                issue = f"第 {reader.line_num} 行数据不完整"
                break
            local = raw.get("ys_local") == "1"
            if phase == 0:
                continue
            if d["csv_dropped"] or (last and not 0 < d["t_s"] - last["t_s"] <= .05):
                issue = "有缺帧或时间异常"
            if last and (n < last["ys_completed"] or n > last["ys_completed"]+1):
                issue = "组号不连续"
            d["last_lock_reason"] = raw.get("last_lock_reason") or "未记录原因"
            history.push(d)
            last = d
            if phase in (3, 4):
                # A subsequent normal Ctrl+C can also generate phase 4.
                terminal = True
                break
            if phase != 2:
                continue
            group = n+1 if d["yf_checked"] else 0
            seq = groups.setdefault(group, [])
            if seq and d["yf_time"] < seq[-1]["yf_time"]:
                issue = "组内时间回退"
            d["wheel_mean"] = sum(d[f"chassis_meas{i}"] for i in range(4))/4
            origin = seq[0]["origin"] if seq else d["yaw_world_target_deg"]
            d["origin"] = origin
            for k in ("yaw_world_deg", "yaw_world_target_deg"):
                d[k] = math.remainder(d[k]-origin, 360)
            seq.append(d)
    if not last:
        raise ValueError("没有整定记录，请检查是否完成遥控确认")
    if not terminal:
        history.status = "日志提前结束"
    if last["ys_phase"] == 3:
        if (last["ys_completed"] != 20 or len(history.results) != 20 or
                any(not groups.get(i) or groups[i][0]["yf_time"] > .05 or
                    groups[i][-1]["yf_time"] < (7.15 if i else 3.55) for i in range(21))):
            issue = "未完整记录预检及 20 组"
        if history.recommendation:
            winner = history.winner
            if (not 2 <= winner <= 17 or any(history.results[i][3:10] != history.results[winner][3:10]
                    for i in (19, 20)) or min(history.results[i][2] for i in (19,20)) <=
                    max(history.results[i][2] for i in (1,18))+1):
                issue = "复测记录与推荐不符"
    if issue or not terminal or last["ys_phase"] != 3:
        history.recommendation = None
        if last["ys_phase"] == 3:
            history.status = "记录异常"
        history.status += (" · "+issue if issue else "") + " · 不推荐改参"
    return history, groups, local


# Only read completed files after the control application has exited.
READ_LATEST = r"""
from pathlib import Path
import csv,hashlib,socket,subprocess,sys
root=Path('/home/fish/Desktop/agkd/GKD_Control_bubin/build')
if socket.gethostname()!='fish-NUC' or root.resolve(strict=True)!=root:sys.exit('HOST')
if subprocess.run(['pgrep','-x','infantry_tunnel|bubin'],stdout=subprocess.DEVNULL).returncode!=1:
    print('ACTIVE')
    sys.exit(0)
for p in sorted([*root.glob('infantry_tunnel_robot_*.csv'), *root.glob('bubin_robot_*.csv')],key=lambda path: path.name[-19:],reverse=True):
    if not p.is_file() or p.resolve()!=p:continue
    with p.open(encoding='utf-8-sig') as f:r=next(csv.DictReader(f),{})
    if r.get('ys_fine')!='1':continue
    if p.stat().st_size>64000000:sys.exit('SIZE')
    b=p.read_bytes()
    print(p.name,hashlib.sha256(b).hexdigest(),flush=True)
    sys.stdout.buffer.write(b)
    break
else:print('EMPTY')
"""


def download():
    cmd = ["ssh.exe" if os.name == "nt" else "ssh", "-F", "none", "-T",
           "-o", "StrictHostKeyChecking=yes", "-o", "UpdateHostKeys=no",
           "-o", "ClearAllForwardings=yes", "-o", "ConnectTimeout=8",
           "-o", "NumberOfPasswordPrompts=1", "fish@192.168.1.10",
           shlex.join(["python3", "-c", READ_LATEST])]
    r = subprocess.run(cmd, stdout=subprocess.PIPE, timeout=90)
    if r.returncode:
        raise ValueError("SSH 读取失败，请检查连接或在终端查看登录提示，也可直接打开本地 CSV")
    header, _, data = r.stdout.partition(b"\n")
    if header == b"ACTIVE":
        raise ValueError("NUC 控制程序仍在运行，请在现场安全停机后再读取")
    if header == b"EMPTY":
        raise ValueError("NUC 上还没有精调 CSV")
    name, _, digest = header.decode("ascii").partition(" ")
    if not re.fullmatch(r"(?:infantry_tunnel|bubin)_robot_\d{8}_\d{6}\.csv", name) or hashlib.sha256(data).hexdigest() != digest:
        raise ValueError("下载文件校验失败")
    CACHE.mkdir(parents=True, exist_ok=True)
    path = CACHE / name
    with tempfile.NamedTemporaryFile(dir=CACHE, delete=False) as tmp:
        tmp.write(data)
    os.replace(tmp.name, path)
    return path


INK, MUTED, TEAL, BLUE, RED = "#122942", "#536b83", "#087b72", "#2365bd", "#b74532"
FONT = "Microsoft YaHei UI"


class Replay:
    def __init__(self, root):
        self.root = root
        root.title("GKD  /  ID7 联动精调回放")
        root.geometry("1190x796")
        root.minsize(1000, 680)
        root.configure(bg="#edf2f7")
        self.history = None
        self.groups = {}
        self.jobs = queue.Queue()
        self.plot = tk.StringVar(value=next(iter(PLOTS)))
        self.compare = tk.BooleanVar(value=True)
        self.group = tk.StringVar()
        top = tk.Frame(root, bg=INK, padx=20, pady=13)
        top.pack(fill="x")
        tk.Label(top, text="ID7    /    Yaw 精调回放", fg="white", bg=INK,
                 font=(FONT, -20, "bold")).pack(side="left")
        self.actions = []
        for text, fn in [("读取 NUC 最新精调", lambda: self.load(None)), ("打开 CSV", self.choose),
                         ("导出排名", self.export)]:
            b = tk.Button(top, text=text, command=fn, bg="#42e0c5" if not self.actions else "#2b445e",
                          fg=INK if not self.actions else "white", bd=0, padx=16, pady=7,
                          font=(FONT, -14, "bold"), cursor="hand2")
            b.pack(side="right", padx=4)
            self.actions.append(b)
        self.actions[-1].configure(state="disabled")
        body = tk.Frame(root, bg="white", padx=18, pady=10)
        body.pack(fill="both", expand=True, padx=16, pady=14)
        def label(parent, text, size, color=MUTED):
            return tk.Label(parent, text=text, bg="white", fg=color, anchor="w", font=(FONT, -size))
        self.status = label(body, "打开精调 CSV，或在 NUC 安全停机后读取最近一次试验", 17, INK)
        self.status.pack(fill="x")
        self.source = label(body, "只读回放   ·   不连接控制端口或写入电机参数", 13)
        self.source.pack(fill="x", pady=(2, 9))
        bar = tk.Frame(body, bg="white")
        bar.pack(fill="x")
        self.selector = ttk.Combobox(bar, state="readonly", textvariable=self.group, width=19)
        self.selector.pack(side="left")
        self.selector.bind("<<ComboboxSelected>>", self.redraw)
        for name in PLOTS:
            tk.Radiobutton(bar, text=name, value=name, variable=self.plot, command=self.redraw,
                           indicatoron=False, bg="#edf2f7", selectcolor="#a7ede1", fg=INK,
                           font=(FONT, -13), padx=9, pady=5, bd=0).pack(side="left", padx=(5,0))
        tk.Checkbutton(bar, text="叠加基准", variable=self.compare, command=self.redraw,
                       bg="white", fg=MUTED, font=(FONT, -13)).pack(side="right")
        self.canvas = tk.Canvas(body, highlightthickness=0, bg="white")
        self.canvas.pack(fill="both", expand=True, pady=(5,0))
        self.canvas.bind("<Configure>", self.redraw)
        self.detail = label(body, "选择组别可查看该组曲线，未完成的组不参与排名", 14, INK)
        self.detail.pack(fill="x", pady=(5,7))
        table = tk.Frame(body, bg="white")
        table.pack(fill="x")
        self.table = ttk.Treeview(table, columns=HEADERS, show="headings", height=8, selectmode="browse")
        scroll = ttk.Scrollbar(table, command=self.table.yview)
        self.table.configure(yscrollcommand=scroll.set)
        scroll.pack(side="right", fill="y")
        self.table.pack(fill="x")
        self.table.tag_configure("winner", background="#cefaee")
        for k, width in zip(HEADERS, (32,78,56,43,53,58,62,60,80,58,55,64,60,62,62,58)):
            self.table.column(k, width=width, minwidth=28, anchor="center")
            self.table.heading(k, text=k)
        self.table.bind("<<TreeviewSelect>>", self.select)
        label(body, "按得分从高到低排列   ·   RMS 为匀速误差 °/s   ·   世界角位移以每组起始目标为零点   ·   回放不会应用参数", 12).pack(fill="x", pady=(6,0))

    def choose(self):
        path = filedialog.askopenfilename(filetypes=[("精调数据", "*.csv")])
        if path:
            self.load(Path(path))

    def load(self, path):
        for b in self.actions:
            b.configure(state="disabled")
        self.status.configure(text="正在读取 CSV…" if path else "正在通过 SSH 读取，如需登录请查看启动终端…", fg=BLUE)
        def run():
            try:
                file = path or download()
                self.jobs.put((file, load_log(file)))
            except Exception as e:
                self.jobs.put((None, str(e)))
        threading.Thread(target=run, daemon=True).start()
        self.root.after(50, self.poll)

    def poll(self):
        try:
            file, data = self.jobs.get_nowait()
        except queue.Empty:
            self.root.after(50, self.poll)
            return
        for b in self.actions:
            b.configure(state="normal")
        if not file:
            self.status.configure(text=data, fg=RED)
            self.actions[-1].configure(state="normal" if self.history and self.history.results else "disabled")
            return
        self.history, self.groups, local = data
        h = self.history
        self.status.configure(text=h.status, fg=TEAL if h.recommendation or "完成" in h.status else RED)
        params = "    ".join(f"{k} {v:g}" for k,v in zip(HEADERS[3:10], h.recommendation.values())) if h.recommendation else ""
        self.source.configure(text=f"{file.name}    ·    {'NUC 独立' if local else '在线精调'}    ·    完成 {len(h.results)}/20 组    {params}")
        self.table.delete(*self.table.get_children())
        self.actions[-1].configure(state="normal" if h.results else "disabled")
        for row in h.ranked():
            self.table.insert("", "end", iid=str(row[0]), values=[f"{v:.3f}" if isinstance(v,float) else v for v in row],
                              tags=("winner",) if h.recommendation and row[0]==h.winner else ())
        self.selector["values"] = [f"{i:02}  {stage(i)}" + (" · 未完成" if i and i not in h.results else "") for i in self.groups]
        if self.groups:
            i = h.winner if h.recommendation and h.winner in self.groups else max(self.groups)
            self.selector.current(list(self.groups).index(i))
        else:
            self.group.set("")
        self.redraw()

    def select(self, event):
        selected = self.table.selection()
        if selected and int(selected[0]) in self.groups:
            self.selector.current(list(self.groups).index(int(selected[0])))
            self.redraw()

    def export(self):
        name = filedialog.asksaveasfilename(defaultextension=".csv", initialfile="yaw_ranking.csv")
        if name:
            try:
                with open(name, "w", encoding="utf-8-sig", newline="") as f:
                    out = csv.writer(f)
                    out.writerow(HEADERS)
                    out.writerows(self.history.ranked())
            except OSError as e:
                messagebox.showerror("导出失败", str(e))

    def redraw(self, event=None):
        c = self.canvas
        c.delete("all")
        w, h = c.winfo_width(), c.winfo_height()
        if w < 200 or h < 100:
            return
        if not self.groups or self.selector.current() < 0:
            c.create_text(w/2,h/2,text="暂无运行曲线",font=(FONT,-18),fill=MUTED)
            return
        i = list(self.groups)[self.selector.current()]
        rows = self.groups[i]
        unit, key, ref = PLOTS[self.plot.get()]
        traces = [(rows,key,TEAL,f"{stage(i)} {i:02}   实测")]
        if ref:
            traces.append((rows,ref,BLUE,"前馈指令" if ref=="yaw_tff_nm" else "目标"))
        if self.compare.get() and i>1 and 1 in self.groups:
            traces.append((self.groups[1],key,"#cb7511","第 1 组基准"))
        values = [0.] + [r[k] for seq,k,_,_ in traces for r in seq]
        low, high = min(values), max(values)
        pad = max(.005,(high-low)*.10)
        low -= pad
        high += pad
        span = 7.2 if i else 3.6
        def x(t): return 68+(w-96)*t/span
        def y(v): return 42+(h-76)*(high-v)/(high-low)
        c.create_text(10,17,anchor="w",text=unit,fill=MUTED)
        for j in range(6):
            v = low + (high-low)*j/5
            c.create_line(68,y(v),w-28,y(v),fill="#e2ebf2")
            c.create_text(60,y(v),anchor="e",text=f"{v:.3g}",fill=MUTED)
        for j in range(7):
            t=span*j/6
            c.create_text(x(t),h-14,text=f"{t:.1f} s",fill=MUTED)
        c.create_line(68,y(0),w-28,y(0),fill="#b5c6d5")
        for j,(seq,k,color,title) in enumerate(traces):
            c.create_text(76+j*175,17,anchor="w",text="━  "+title,fill=color,font=(FONT,-14,"bold"))
            if len(seq)>1:
                c.create_line(*[(x(r["yf_time"]),y(r[k])) for r in seq],fill=color,
                              width=2 if not j else 1.5,dash=(6,4) if j else ())
        r = self.history.results.get(i)
        stats = f"得分 {r[2]:.2f}    RMS {r[10]:.2f} °/s    超调 {r[11]:.1f}%    回摆 {r[12]:.2f}°    回稳 {r[13]:.3f} s" if r else ("未完成，未计分" if i else "预检不计分")
        self.detail.configure(text=f"组 {i:02}    {rows[-1]['yf_time']:.2f} s     {stats}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv", nargs="?", type=Path)
    parser.add_argument("--fetch", action="store_true")
    args = parser.parse_args()
    window = tk.Tk()
    app = Replay(window)
    cached = sorted([*CACHE.glob("infantry_tunnel_robot_*.csv"), *CACHE.glob("bubin_robot_*.csv")], key=lambda path: path.name[-19:], reverse=True)
    if args.fetch or args.csv or cached:
        app.load(None if args.fetch else args.csv or cached[0])
    window.mainloop()
