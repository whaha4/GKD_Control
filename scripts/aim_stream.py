"""Read ordinary driving telemetry without opening a control connection."""
import csv
import math
import os
import queue
import re
import shlex
import subprocess
import threading
import time
from pathlib import Path

FIELDS = ("t_s", "mode", "state", "s1", "s2", "yaw_world_control", "yaw_world_deg",
          "yaw_world_target_deg", "yaw_world_rate_deg_s", "yaw_target_rate_deg_s",
          "yaw_error_deg", "pitch_target_deg", "imu_pitch_deg", "yaw_tff_nm", "yaw_torque")
WORLD_ONLY = ("yaw_world_target_deg", "yaw_error_deg", "yaw_target_rate_deg_s")


class Decoder:
    def __init__(self, header):
        names = next(csv.reader([header.lstrip("\ufeff")]))
        missing = [key for key in FIELDS if key not in names]
        if missing:
            raise ValueError("日志缺少字段 " + ", ".join(missing[:3]))
        self.columns = [(key, names.index(key)) for key in FIELDS]
        self.size = len(names)
        self.last = -1

    def parse(self, line):
        values = next(csv.reader([line]))
        if len(values) != self.size:
            return None
        try:
            row = {key: (values[i] if key in ("mode", "state") else float(values[i]))
                   for key, i in self.columns}
        except ValueError:
            return None
        if any(not math.isfinite(v) for v in row.values() if isinstance(v, float)):
            return None
        if row["t_s"] <= self.last:
            return None
        self.last = row["t"] = row["t_s"]
        row["pitch_error_deg"] = row["pitch_target_deg"] - row["imu_pitch_deg"]
        # A-mode yaw targets and errors use the motor frame. Keep the original
        # numbers for export but never plot them against world-frame feedback.
        for key in WORLD_ONLY:
            row["plot_" + key] = row[key] if row["yaw_world_control"] else None
        return row


def export(path, rows):
    with open(path, "w", newline="", encoding="utf-8-sig") as out:
        writer = csv.DictWriter(out, FIELDS + ("pitch_error_deg",), extrasaction="ignore")
        writer.writeheader()
        writer.writerows(rows)


def ssh_command(address):
    if not re.fullmatch(r"(?:[a-zA-Z0-9_][\w.-]*@)?[a-zA-Z0-9][a-zA-Z0-9.-]*", address):
        raise ValueError("请填写 SSH 地址，例如 fish@192.168.1.10")
    source = Path(__file__).with_name("aim_csv_tail.py").read_text(encoding="utf-8")
    return ["ssh", "-T", "-o", "StrictHostKeyChecking=yes", "-o", "UpdateHostKeys=no",
            "-o", "ClearAllForwardings=yes", "-o", "ConnectTimeout=6",
            "-o", "ServerAliveInterval=5", "-o", "ServerAliveCountMax=2",
            address, shlex.join(["python3", "-u", "-c", source])]


class Reader:
    """One queue per connection so old events cannot reach a new session."""
    def __init__(self, *, address=None, path=None):
        self.events = queue.SimpleQueue()
        self.process = None
        self.stopped = threading.Event()
        self.command = ssh_command(address) if path is None else None
        self.path = path
        threading.Thread(target=self.run, daemon=True).start()

    def stop(self):
        self.stopped.set()
        if self.process and self.process.poll() is None:
            self.process.terminate()

    def run(self):
        try:
            if self.path is not None:
                with open(self.path, encoding="utf-8-sig") as stream:
                    self.events.put(("file", str(self.path)))
                    self.read(stream)
                self.events.put(("end", "本地回看"))
                return
            # Leave stdin/stderr attached to the launching console. Only OpenSSH
            # handles authentication. No passwords pass through the GUI.
            with subprocess.Popen(self.command, stdout=subprocess.PIPE, text=True,
                                  encoding="utf-8", errors="replace",
                                  env=dict(os.environ, SSH_ASKPASS_REQUIRE="never")) as proc:
                self.process = proc
                try:
                    if not self.stopped.is_set():
                        self.read(proc.stdout)
                finally:
                    self.stop()
            self.events.put(("end", "SSH 已断开，请查看启动窗口的提示"))
        except (OSError, ValueError, csv.Error) as exc:
            self.events.put(("end", str(exc)))

    def read(self, stream):
        decoder = None
        ready = False
        for line in stream:
            if self.stopped.is_set():
                return
            if line.startswith("#file\t") or line.startswith("#waiting"):
                decoder = None
                ready = False
                self.events.put(("file", line.partition("\t")[2].strip()))
            elif line.startswith("#ready"):
                ready = True
            elif line.startswith("#") or not line.strip():
                continue
            elif decoder is None:
                decoder = Decoder(line)
            else:
                row = decoder.parse(line)
                if row is not None:
                    self.events.put(("row", (row, time.monotonic() if ready else 0)))
