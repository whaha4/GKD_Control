import socket
import sys
import time
import unittest
from pathlib import Path
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from chassis_scope import REQUIRED
from chassis_scope_gui import Scope, tk
from yaw_fine import FineHistory, GAINS, KEYS, METRICS


def frame(n, phase=2):
    data = dict(t=1., ys_fine=1, ys_enabled=1, ys_follow=1, ys_ready=int(phase==0),
                ys_completed=n, ys_phase=phase, ys_score=65+n*.1, yf_winner=2,
                yf_accepted=1, yf_checked=1, yf_time=.1, ys_best=76,
                s1=3, s2=1, rc_ok=1, yaw_target_rate_deg_s=20, yaw_world_rate_deg_s=19)
    data.update(zip(("yf_last_"+k for k in GAINS), (18,.7,.6,1.6,10,.25,350)))
    data.update({"yf_"+k:1.2 for k in METRICS})
    return data


class ReportTest(unittest.TestCase):
    def test_s2_timeout_and_later_estop(self):
        root=tk.Tk()
        a=Scope(root)
        root.after_cancel(a.timer)
        a.set_module("yaw")
        a.sim=None
        a.clear()
        a.rx=b""
        a.sock, peer=socket.socketpair()
        a.sock.setblocking(False)
        try:
            keys=sorted(REQUIRED)+["ys_enabled","ys_follow","ys_fine","ys_completed","ys_phase",
                                   "s1","s2","rc_ok","lock_count"]
            peer.sendall(("CH "+",".join(keys)+"\n").encode())
            a.sweeping=a.sweep_ack=True
            now=time.monotonic()
            a.sweep_confirm_by=now+10
            for t,phase,seq,reason in [(68.783,1,0,""),(78.774,4,1,"ID7 等待确认超时或姿态变化"),
                                       (84.574,4,2,"GUI 急停")]:
                if reason:
                    peer.sendall(f"LOCK {seq} {reason}\n".encode())
                peer.sendall((f"D {t}"+" 0"*len(REQUIRED)+f" 1 1 1 0 {phase} 3 1 1 {seq}\n").encode())
                a.receive(now)
                a.draw(now)
                if phase==1:
                    self.assertIn("只拨 S2",a.confirmation_prompt(now))
                    self.assertNotIn("只拨 S2",a.confirmation_prompt(now+.2))
                    self.assertEqual(a.s2_banner.winfo_manager(),"place")
                else:
                    self.assertEqual(a.s2_banner.winfo_manager(),"")
                    self.assertIn("未收到 S2 中位",a.fine.status)
                    self.assertIn("未收到 S2 中位",a.sweep_state.cget("text"))
                    self.assertFalse(a.sweeping)
        finally:
            a.close()
            peer.close()

    def test_report_requires_complete_run(self):
        h=FineHistory()
        h.push(frame(20,3))
        self.assertIsNone(h.recommendation)
        for n in range(1,20):
            h.push(frame(n))
        h.push(frame(20,3))
        self.assertEqual(h.recommendation["yaw_pos_kp"],18)
        self.assertEqual(len(h.results),20)
        h.push(frame(20,4))
        self.assertIsNone(h.recommendation)

    @patch("chassis_scope_gui.messagebox.askokcancel", return_value=True)
    def test_protocol_and_report(self, confirm):
        root=tk.Tk()
        a=Scope(root)
        root.after_cancel(a.timer)
        a.set_module("yaw")
        a.sim=None
        a.clear()
        a.rx=b""
        a.sock, peer=socket.socketpair()
        a.sock.setblocking(False)
        peer.settimeout(1)
        try:
            keys=sorted(REQUIRED)+[k for k in frame(0) if k!="t"]
            def send(d):
                peer.sendall(("D 1.0000 "+" ".join(str(d.get(k,0)) for k in keys)+"\n").encode())
            peer.sendall(("CH "+",".join(keys)+"\n").encode())
            a.rows.append(frame(0,0))
            send(frame(0,0))
            a.last_rx=time.monotonic()-1
            a.start_sweep()
            self.assertEqual(peer.recv(100), b"YFINE 1.0000\n")
            self.assertGreater(a.sweep_deadline-time.monotonic(),150)
            peer.sendall(b"OK YFINE\n")
            for n in range(21):
                send(frame(n,3 if n==20 else 2))
            for _ in range(100):
                a.receive(time.monotonic())
                if not a.sweeping:
                    break
                time.sleep(.003)
            self.assertFalse(a.sweeping)
            self.assertEqual(len(a.fine.results),20)
            a.open_fine()
            root.update()
            a.fine.curves[2]=[(0,0,0),(.5,20,19),(2,20,20)]
            a.fine_window.refresh(time.monotonic()+1)
            self.assertEqual(len(a.fine_window.table.get_children()),20)
            self.assertFalse(a.can_fill_fine())
            a.rows.append(dict(ys_enabled=0,bench=0,armed=0))
            a.wire.all_params=dict.fromkeys(KEYS,1)
            a.last_rx=time.monotonic()
            self.assertTrue(a.can_fill_fine())
            a.fill_recommendation()
            self.assertEqual(a.dm_entries["yaw_pos_kp"].get(),"18")
            a.sweeping=True
            a.fine_window.close()
            self.assertEqual(peer.recv(100), b"YSTOP\n")
        finally:
            a.close()
            peer.close()


if __name__=="__main__":
    unittest.main()
