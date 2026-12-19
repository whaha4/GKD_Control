"""Dedicated reader and watchdog for a supervised ID7 test connection."""
import queue
import select
import socket
import threading
import time
from collections import deque


STOP_TEXT = {
    "BUTTON": "点击终止整定", "ESC": "按 Esc 终止", "REPORT": "关闭精调排名窗口",
    "CLOSE": "关闭调试助手", "DISCONNECT": "主动断开连接", "RX": "150 ms 无新遥测",
    "UI": "界面 250 ms 未响应", "LIMIT": "整定总时间超限", "DATA": "遥测解析失败",
    "TCP": "TCP 连接中断", "LOCK": "车端锁定",
    "QUEUE": "遥测队列已满", "REJECT": "车端拒绝指令", "ESTOP": "整机急停",
}


def read_batch(sock, wire, partial):
    chunk = sock.recv(65536)
    if not chunk:
        raise OSError("车端关闭连接")
    received = time.monotonic()
    lines = (partial + chunk).split(b"\n")
    partial = lines.pop()
    if len(partial) > 16384:
        raise ValueError("异常数据长度")
    batch = []
    for raw in lines:
        line = raw.decode("utf8").strip()
        batch.append((line, wire.parse(line)))
    return partial, (received, batch)


class YawLink:
    """Own recv until disconnect. Tk drains batches and never writes around the lock."""

    def __init__(self, sock, wire, partial):
        self.sock, self.wire, self.partial = sock, wire, partial
        if sock.family in (socket.AF_INET, socket.AF_INET6):
            sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.inbox = queue.Queue(maxsize=128)
        self.lock = threading.Lock()
        self.closed = threading.Event()
        self.error = None
        self.detail = False
        self.event = None
        self.reason = ""
        self.active = False
        self.thread = threading.Thread(target=self._run, name="ID7 telemetry", daemon=True)
        self.thread.start()

    def _write(self, line):
        if self.closed.is_set():
            raise OSError(self.error or "连接已关闭")
        self.sock.sendall((line + "\n").encode("ascii"))

    def begin(self, op, live, received, deadline):
        with self.lock:
            now = time.monotonic()
            if self.active or now - received >= .12:
                raise ValueError("上位机遥测过期或整定已开始")
            self.detail = bool(live.get("ys_stop_detail"))
            self.stamp = self.sent = live["t"]
            self.rx = received
            self.ui = now
            self.keep = now + .06
            # The clocks have different origins. Only the change in offset
            # from the fastest observation estimates extra telemetry delay.
            self.min_offset = received - self.stamp
            self.tx_lag = self.peak_lag = self.peak_gap = 0.
            self.pending_keeps = deque(maxlen=8)
            self.peak_rtt = 0.
            self.deadline = deadline
            self.ack = False
            self.reason = ""
            self._write(f"{op} {self.stamp:.4f}")
            self.active = True

    def take_event(self):
        with self.lock:
            event, self.event = self.event, None
            return event

    def _finish(self, reason, detail=""):
        if self.active:
            self.active = False
            self.reason = reason
            now = time.monotonic()
            timing = (f"tx_t={self.sent:.4f}  tx_lag_ms={self.tx_lag*1000:.0f}  "
                      f"peak_lag_ms={self.peak_lag*1000:.0f}  "
                      f"peak_rx_gap_ms={max(self.peak_gap, now-self.rx)*1000:.0f}  "
                      f"peak_ack_ms={self.peak_rtt*1000:.0f}")
            if self.pending_keeps:
                sent_at, stamp, lag = self.pending_keeps[0]
                timing += (f"  pending_t={stamp:.4f}  pending_ms={(now-sent_at)*1000:.0f}"
                           f"  pending_lag_ms={lag*1000:.0f}")
            self.event = (time.time(), self.stamp, now - self.rx, now - self.ui,
                          timing, reason, detail or STOP_TEXT[reason])

    def _stop(self, reason, detail=""):
        self._finish(reason, detail)
        self._write("YSTOP " + reason if self.detail else "YSTOP")

    def send(self, line):
        with self.lock:
            if line.startswith("YSTOP "):
                self._stop(line.split()[1])
            else:
                if line == "ESTOP":
                    self._finish("ESTOP")
                self._write(line)

    def close(self, reason):
        with self.lock:
            try:
                if self.active:
                    self._stop(reason)
            except OSError:
                pass
            self.closed.set()
        self.thread.join(timeout=.1)
        self.sock.close()

    def drain(self):
        with self.lock:
            now = time.monotonic()
            if self.active and now - self.ui >= .25:
                self._stop("UI")
            self.ui = now
        for _ in range(64):
            try:
                yield self.inbox.get_nowait()
            except queue.Empty:
                if self.error:
                    raise OSError(self.error)
                return

    def _watch(self, now, advanced=False):
        if not self.active:
            return
        if now - self.rx >= .15:
            self._stop("RX")
        elif now - self.ui >= .25:
            self._stop("UI")
        elif now >= self.deadline:
            self._stop("LIMIT")
        elif advanced and self.ack and now >= self.keep and self.stamp > self.sent:
            # Never echo a cached frame on a timer tick or while TCP drains
            # a backlog. Wait for the next live frame, without renewing any timeout.
            lag = now - self.stamp - self.min_offset
            if now - self.rx > .020 or lag > .080:
                return
            self._write(f"YKEEP {self.stamp:.4f}")
            self.tx_lag = lag
            self.pending_keeps.append((now, self.stamp, lag))
            self.sent = self.stamp
            self.keep = now + .06

    def _observe(self, received, batch):
        advanced = False
        for line, d in batch:
            if d and d.get("ys_enabled"):
                d["gui_stop_reason"] = STOP_TEXT.get(self.reason, "")
            if not self.active:
                continue
            if line in ("OK YSTART", "OK YFSTART", "OK YFINE"):
                self.ack = True
            elif line == "OK YKEEP" and self.pending_keeps:
                sent_at, _, _ = self.pending_keeps.popleft()
                self.peak_rtt = max(self.peak_rtt, received - sent_at)
            elif line == "ERR yaw inactive" and self.ack:
                # A keepalive can cross the final trial boundary.
                self.keep = float("inf")
            elif line.startswith("ERR "):
                self._stop("REJECT", line)
            elif d and self.ack:
                if d.get("ys_phase") == 4:
                    self._finish("LOCK", d.get("last_lock_reason"))
                elif d.get("ys_phase") == 3:
                    self.active = False
                elif d.get("ys_phase") in (1, 2) and d["t"] > self.stamp:
                    if received - self.rx >= .15:
                        self._stop("RX")
                    else:
                        self.peak_gap = max(self.peak_gap, received - self.rx)
                        offset = received - d["t"]
                        self.min_offset = min(self.min_offset, offset)
                        self.peak_lag = max(self.peak_lag, offset - self.min_offset)
                        self.rx, self.stamp = received, d["t"]
                        advanced = True
        return advanced

    def _run(self):
        try:
            while not self.closed.is_set():
                ready = select.select([self.sock], [], [], .01)[0]
                event = None
                if ready:
                    try:
                        self.partial, event = read_batch(self.sock, self.wire, self.partial)
                    except BlockingIOError:
                        pass
                with self.lock:
                    if self.closed.is_set():
                        return
                    advanced = False
                    if event:
                        advanced = self._observe(*event)
                        self.inbox.put_nowait(event)
                    self._watch(time.monotonic(), advanced)
        except (OSError, ValueError, queue.Full) as exc:
            with self.lock:
                if self.closed.is_set():
                    return
                self.error = "遥测队列已满" if isinstance(exc, queue.Full) else str(exc)
                try:
                    if self.active and not isinstance(exc, OSError):
                        self._stop("QUEUE" if isinstance(exc, queue.Full) else "DATA")
                except OSError:
                    pass
                self._finish("TCP", self.error)
                self.closed.set()
                self.sock.close()
