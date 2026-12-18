"""Run from the inner project with python -B tests/test_chassis_scope.py."""
import csv
import socket
import sys
import tempfile
import time
import unittest
from pathlib import Path
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from chassis_scope import DEFAULTS, REQUIRED, TRACES, Protocol, Response
from chassis_scope_gui import Scope, set_text, tk


class AnalysisTest(unittest.TestCase):
    def test_lock_event_and_yaw_snapshot(self):
        p = Protocol()
        keys = sorted(REQUIRED) + ["rearm_blocked", "lock_count", "lock_yaw_velocity_deg_s",
                                   "yaw_error_deg", "yaw_rel_kp"]
        p.parse("CH " + ",".join(keys))
        p.parse("LOCK 1 ID7 speed limit")
        prefix = "D 0.010" + " 0"*12
        first = p.parse(prefix + " 1 1 -225 0 12")
        self.assertEqual(first["last_lock_reason"], "ID7 speed limit")
        self.assertEqual(first["lock_yaw_velocity_deg_s"], -225)
        self.assertEqual(first["yaw_rel_kp"], 12)
        self.assertEqual(p.parse(prefix + " 0 1 -225 1.2 12")["last_lock_reason"], "ID7 speed limit")
        p.parse("LOCK 2 IMU timeout")
        self.assertEqual(p.parse(prefix + " 1 2 0 0 12")["last_lock_reason"], "IMU timeout")

    def test_step(self):
        for sign in [-1, 1]:
            r = Response()
            r.push(0, 0, 0, 0, 1000)
            for i in range(1, 101):
                v = [0, 0.02, 0.2, 0.39, 0.46][i] if i < 5 else 0.4
                r.push(i/100, sign*0.4, sign*v, 0, 1000)
            self.assertEqual(r.result.rise, "10 ms")
            self.assertEqual(r.result.overshoot, "15.0 %")
            self.assertEqual(r.result.settling, "40 ms")
            self.assertEqual(r.result.bias, "+0.000 m/s")
            result = r.result
            r.push(1.01, 0, 0, 0, 1000)
            self.assertIs(r.result, result)

    def test_legacy(self):
        p = Protocol()
        p.parse("CH " + ",".join(sorted(REQUIRED)))
        d = p.parse("D 1" + " 0"*12)
        self.assertNotIn("bench", d)
        self.assertEqual(d["chassis_err3"], 0)
        for bad in ("D 1", "D 1 nan"+" 1"*11, "CH fault"):
            with self.assertRaises(ValueError):
                p.parse(bad)


class GuiTest(unittest.TestCase):
    @patch("chassis_scope_gui.messagebox.askokcancel", return_value=True)
    def test_yaw_sweep(self, confirm):
        a = self.app
        a.set_module("yaw")
        a.sim = None
        a.clear()
        a.rx = b""
        a.sock, peer = socket.socketpair()
        with peer:
            a.sock.setblocking(False)
            peer.settimeout(1)
            a.rows.append(dict(t=.3, ys_enabled=1, ys_ready=1))
            a.last_rx = time.monotonic()
            a.start_sweep()
            self.assertEqual(peer.recv(200), b"YSTART 0.3000\n")
            peer.sendall(b"OK YSTART\n")
            a.receive(a.sweep_keep+.005)
            self.assertEqual(peer.recv(200), b"YKEEP 0.3000\n")
            a.stop()
            self.assertEqual(peer.recv(200), b"YSTOP\n")
            self.assertFalse(a.sweeping)
            a.last_rx = time.monotonic()
            a.rows[-1]["ys_follow"] = 1
            a.start_sweep()
            self.assertEqual(peer.recv(200), b"YFSTART 0.3000\n")
            a.disconnect("test")
            self.assertEqual(peer.recv(200), b"YSTOP\n")

    def test_follow_confirmation_and_stick_trip(self):
        a = self.app
        a.set_module("yaw")
        a.sim = None
        a.clear()
        a.rx = b""
        a.sock, peer = socket.socketpair()
        with peer:
            a.sock.setblocking(False)
            keys = sorted(REQUIRED) + ["ys_enabled", "ys_follow", "ys_phase", "ch0", "s1", "s2", "rc_ok"]
            peer.sendall(("CH " + ",".join(keys) + "\n").encode())
            a.sweeping = a.sweep_ack = True
            a.sweep_confirm_by = a.sweep_keep = a.sweep_deadline = time.monotonic() + 10
            for stamp, phase, ch0 in [(54.291, 1, 0), (54.392, 4, -75), (54.796, 4, 0)]:
                peer.sendall((f"D {stamp}" + " 0"*len(REQUIRED) + f" 1 1 {phase} {ch0} 3 1 1\n").encode())
                a.receive(time.monotonic())
                a.sweep_display(a.rows[-1])
                text = a.sweep_state.cget("text")
                if phase == 1:
                    self.assertIn("只拨 S2", text)
                    self.assertIn("S2 上位", a.sweep_rc.cget("text"))
                else:
                    self.assertIn("-75", text)
                    self.assertFalse(a.sweeping)
                    self.assertEqual(str(a.sweep_begin["state"]), "disabled")

    def test_yaw_controls(self):
        a = self.app
        self.root.geometry("1070x712")
        a.set_module("yaw")
        self.root.update()
        self.assertTrue(a.dm_apply_btn.winfo_ismapped())
        self.assertEqual(a.dm_entries["yaw_rel_kp"].get(), "12")
        self.assertEqual(a.dm_entries["yaw_pos_kp"].get(), "20")
        for key in ("error", "tff", "velocity", "torque"):
            self.assertTrue(a.toggles[key].get())
            self.assertTrue(a.readings[key].winfo_ismapped())
        a.set_module("chassis")
        self.assertTrue(a.toggles["meas"].get())

    def setUp(self):
        self.root = tk.Tk()
        self.app = Scope(self.root)
        self.root.after_cancel(self.app.timer)
        self.root.update()

    def tearDown(self):
        self.app.close()

    def test_demo(self):
        a = self.app
        self.root.geometry("1070x712")
        self.root.update()
        self.assertTrue(a.apply_btn.winfo_ismapped())
        a.select(3)
        for k in TRACES:
            a.toggles[k].set(True)
        a.plot.cursor = 200
        a.draw(time.monotonic())
        self.assertGreater(len(a.plot.find_all()), 30)
        set_text(a.speed, "nan")
        a.start()
        self.assertFalse(a.running)
        set_text(a.speed, "-0.2")
        a.start()
        for _ in range(100):
            a.push(a.sim.sample(3))
        self.assertEqual([a.rows[-1][f"chassis_tgt{i}"] for i in range(4)], [0, 0, 0, -0.2])
        a.pause()
        a.stop()
        a.push(a.sim.sample(3))
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "export.csv"
            with patch("chassis_scope_gui.filedialog.asksaveasfilename", return_value=str(path)):
                a.export()
            with path.open(encoding="utf-8-sig", newline="") as f:
                rows = list(csv.DictReader(f))
            self.assertEqual(len(rows), 120)
            self.assertEqual(float(rows[-1]["chassis_tgt3"]), -0.2)
        a.clear()
        self.assertFalse(a.rows)

    @patch("chassis_scope_gui.messagebox.askokcancel", return_value=True)
    def test_local_tcp(self, confirm):
        a = self.app
        with socket.socket() as server:
            server.bind(("127.0.0.1", 0))
            server.settimeout(3)
            server.listen()
            set_text(a.host, "127.0.0.1")
            set_text(a.port, server.getsockname()[1])
            a.toggle_connection()
            client, _ = server.accept()
            with client:
                client.settimeout(2)
                keys = sorted(REQUIRED)
                channels = "CH " + ",".join(keys) + ",bench,wheel_ready,wheel_index,wheels_ok\n"
                params = "PAR " + ",".join(f"chassis_{k}={v}" for k,v in DEFAULTS.items()) + "\n"
                frame = "D 0.010" + " 0"*12 + " 1 1 -1 1\n"
                client.sendall((channels + params + frame[:-2]).encode())
                def pump(check):
                    for _ in range(100):
                        a.receive(time.monotonic())
                        if check():
                            return
                        time.sleep(.003)
                    self.fail("timeout")
                pump(lambda: a.params)
                self.assertFalse(a.ready())
                client.sendall(frame[-2:].encode())
                pump(a.ready)
                a.select(1)
                set_text(a.speed, "-0.15")
                a.start()
                with client.makefile("rb") as reader:
                    self.assertEqual(reader.readline(), b"WHEEL 0.0100 1 -0.15 3000\n")
                    a.keep = 0
                    a.receive(time.monotonic())
                    self.assertEqual(reader.readline(), b"WKEEP 0.0100\n")
                    a.select(2)
                    self.assertEqual(reader.readline(), b"WSTOP\n")
                    set_text(a.entries["ki"], "25")
                    a.apply()
                    self.assertEqual(reader.readline(), b"SET chassis_ki 25\n")
                    self.assertEqual(reader.readline(), b"GET\n")
                    client.sendall(params.replace("ki=10", "ki=25").encode())
                    pump(lambda: a.params["ki"] == 25)
                    a.estop()
                    self.assertEqual(reader.readline(), b"ESTOP\n")
            pump(lambda: not a.sock)
            self.assertFalse(a.ready())


if __name__ == "__main__":
    unittest.main(verbosity=2)
