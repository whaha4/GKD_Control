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
from chassis_scope import DEFAULTS, DM_MODULES, REQUIRED, TRACES, Protocol, Response, number
from chassis_scope_gui import Scope, set_text, tk


class AnalysisTest(unittest.TestCase):
    def test_neck_tuning_limits(self):
        for name, expected in (("neck_speed_deg_s", 300), ("neck_accel_deg_s2", 400),
                               ("neck_down_speed_deg_s", 300), ("neck_down_accel_deg_s2", 400)):
            text, default, low, high = DM_MODULES["neck"]["params"][name]
            self.assertEqual(default, expected)
            self.assertIsNone(high)
            for value in ("0", "125.5", "6000", "1e6"):
                self.assertEqual(number(value, low, high, text), float(value))
            for bad in ("-1", "nan", "inf", "-inf", "1e40", "x"):
                with self.assertRaises(ValueError):
                    number(bad, low, high, text)
        for name in ("head_jog_speed_deg_s", "head_accel_deg_s2"):
            text, _, low, high = DM_MODULES["head"]["params"][name]
            with self.assertRaises(ValueError):
                number(high + 1, low, high, text)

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
    def test_pitch_scope(self, confirm):
        a = self.app
        self.root.geometry("1070x712")
        a.sim = None
        a.clear()
        a.rx = b""
        a.sock, peer = socket.socketpair()
        with peer:
            a.sock.setblocking(False)
            peer.settimeout(1)
            a.set_module("neck")
            params = {f"chassis_{k}": v for k, v in DEFAULTS.items()}
            for key in ("neck", "head"):
                params.update({k: v[1] for k, v in DM_MODULES[key]["params"].items()})
            def par():
                return "PAR " + ",".join(f"{k}={v}" for k, v in params.items()) + "\n"
            keys = sorted(REQUIRED)
            for key in ("neck", "head"):
                keys.extend(v[3] for v in DM_MODULES[key]["traces"].values())
            data = "CH " + ",".join(keys) + "\n" + par()
            for t in (.01, .02):
                data += f"D {t} " + " ".join(str(j) for j in range(len(keys))) + "\n"
            peer.sendall(data.encode())
            a.receive(time.monotonic())
            for key in ("head", "neck"):
                a.set_module(key)
                self.root.update()
                self.assertTrue(a.dm_apply_btn.winfo_ismapped())
                with patch.object(a.plot, "draw_series", wraps=a.plot.draw_series) as draw:
                    a.draw(time.monotonic())
                series = draw.call_args.args[1]
                self.assertEqual({s[4] for s in series}, {key + "_" + n for n in
                    ("actual_deg", "target_deg", "plan_deg_s", "velocity_deg_s", "tff_nm", "torque")})
                for k, _, unit, _, channel, dashed in series:
                    self.assertEqual(dashed, k in ("target", "plan", "tff"))
                    self.assertEqual(a.readings[k]["text"], a._fmt_dm(keys.index(channel), unit))
                a.toggles["tau_est"].set(True)
                with patch.object(a.plot, "draw_series", wraps=a.plot.draw_series) as draw:
                    a.draw(time.monotonic())
                self.assertIn((key + "_tau_est_nm", True), [(s[4], s[5]) for s in draw.call_args.args[1]])
                self.assertTrue(a.readings["tau_est"].winfo_ismapped())
                self.assertEqual(a.readings["tau_est"]["text"], a._fmt_dm(keys.index(key + "_tau_est_nm"), "N·m"))
            values = dict(neck_head_ff=.75, neck_speed_deg_s=110, neck_accel_deg_s2=5500,
                          neck_down_speed_deg_s=105, neck_down_accel_deg_s2=950,
                          neck_bottom_zone_deg=25, neck_damp_nm_s_per_rad=.25)
            for k, v in values.items():
                self.assertTrue(a.dm_entries[k].winfo_ismapped())
                set_text(a.dm_entries[k], v)
            set_text(a.dm_entries["neck_head_ff"], "-1")
            a.apply()
            confirm.assert_not_called()
            set_text(a.dm_entries["neck_head_ff"], .75)
            a.apply()
            confirm.assert_called_once()
            lines = peer.recv(1024).decode().splitlines()
            self.assertEqual(lines[-1], "GET")
            self.assertCountEqual(lines[:-1], [f"SET {k} {v:g}" for k,v in values.items()])
            def readback():
                peer.sendall((par() + f"D {a.rows[-1]['t'] + .01:.3f}" + " 0" * len(keys) + "\n").encode())
                for _ in range(100):
                    a.receive(time.monotonic())
                    if a.wire.all_params == params:
                        return
                    time.sleep(.003)
                self.fail("parameter readback timeout")

            params.update(values)
            for module in ("head", "neck"):
                a.set_module(module)
                tabs = a.dm_param_box.winfo_children()[0]
                tabs.select(tabs.index("end") - 1)
                self.root.update()
                self.assertEqual(tabs.tab(tabs.select(), "text"), "运动前馈")
                changes = {module + "_gravity_scale": .875, module + "_accel_ff": .0125,
                           module + "_friction_ff": .125, module + "_vel_ff": .625}
                if module == "head":
                    changes["head_neck_accel_ff"] = -.0125
                for name, v in changes.items():
                    self.assertTrue(a.dm_entries[name].winfo_ismapped())
                    set_text(a.dm_entries[name], v)
                confirm.reset_mock()
                set_text(a.dm_entries[module + "_vel_ff"], "1.05")
                a.apply()
                confirm.assert_not_called()
                set_text(a.dm_entries[module + "_vel_ff"], .625)
                set_text(a.dm_entries[module + "_max_torque_nm"], 5.01)
                a.apply()
                confirm.assert_not_called()
                set_text(a.dm_entries[module + "_max_torque_nm"], 5)
                a.apply()
                confirm.assert_called_once()
                lines = peer.recv(1024).decode().splitlines()
                self.assertEqual(lines[-1], "GET")
                self.assertCountEqual(lines[:-1], [f"SET {k} {v:g}" for k,v in changes.items()])
                params.update(changes)
                readback()
                for name, v in changes.items():
                    self.assertEqual(float(a.dm_entries[name].get()), v)
                    del params[name]
                readback()
                for name in changes:
                    self.assertEqual(str(a.dm_entries[name]["state"]), "disabled")
            for k in ("neck_speed_deg_s", "neck_accel_deg_s2"):
                self.assertEqual(float(a.dm_entries[k].get()), values.pop(k))
            for k in values:
                del params[k]
            readback()
            self.assertIn("升降", a.dm_param_rows["neck_speed_deg_s"]["text"])
            for k in values:
                self.assertEqual(str(a.dm_entries[k]["state"]), "disabled")
            a.disconnect("test")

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
            keys = sorted(REQUIRED) + ["ys_enabled", "ys_phase"]
            time.sleep(.065)
            peer.sendall(("OK YSTART\nCH " + ",".join(keys) + "\nD 0.3500" + " 0"*12 + " 1 2\n").encode())
            # No Tk receive or drawing callback during this interval.
            self.assertEqual(peer.recv(200), b"YKEEP 0.3500\n")
            a.stop()
            self.assertEqual(peer.recv(200), b"YSTOP\n")
            self.assertFalse(a.sweeping)
            a.last_rx = time.monotonic()
            a.rows[-1]["ys_follow"] = 1
            a.start_sweep()
            self.assertEqual(peer.recv(200), b"YFSTART 0.3000\n")
            a.disconnect("test")
            self.assertEqual(peer.recv(200), b"YSTOP\n")
            log = a.stop_log.read_text(encoding="utf-8")
            self.assertIn("BUTTON", log)
            self.assertIn("tx_t=0.3500", log)
            self.assertIn("pending_lag_ms=", log)
            self.assertIn("DISCONNECT", log)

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
            a.sweep_confirm_by = time.monotonic() + 10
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

    def test_yaw_cascade(self):
        a = self.app
        self.root.geometry("1070x712")
        a.sim = None
        a.clear()
        a.set_module("yaw")
        a.rx = b""
        a.sock, peer = socket.socketpair()
        a.sock.setblocking(False)
        with peer:
            peer.settimeout(.5)
            data = dict.fromkeys(sorted(REQUIRED), 0)
            data.update(yc_enabled=1, yc_ready=1, yc_active=1, yc_phase=0,
                        yc_goal_deg=179, yaw_world_deg=179, yc_rate_error_deg_s=0,
                        yaw_release_brake=1, yaw_rel_trip_deg_s=300, yaw_over_ms=15, yaw_rate_limit=360)
            peer.sendall(("CH " + ",".join(data) + "\nD .38 " +
                          " ".join(map(str, data.values())) + "\n").encode())
            a.receive(time.monotonic())
            self.assertTrue(a.cascade_connected)
            a.draw(a.last_rx)
            for label in ("松杆减速", "300°/s", "15 / 80 ms", "360°/s"):
                self.assertIn(label, a.dm_hint.cget("text"))
            for k in ("brake", "rel_trip", "over_ms"):
                self.assertIn(k, a.toggles)
            a.display_goal(a.rows[-1], a.last_rx)
            self.root.update()
            tabs = a.yaw_tabs
            self.assertEqual(tabs.tab(tabs.select(), "text"), "目标")
            self.assertTrue(a.goal_hold.winfo_ismapped())
            self.assertLess(a.goal_hold.winfo_rooty()+a.goal_hold.winfo_height(),
                            self.root.winfo_rooty()+self.root.winfo_height())
            for invalid in ("nan", "181", ""):
                set_text(a.goal_angle, invalid)
                a.last_rx = time.monotonic()
                a.request_goal("REL")
            for index, kind, angle in ((0, "ABS", -179), (1, "REL", 30)):
                set_text(a.goal_angle, angle)
                a.last_rx = time.monotonic()
                a.goal_buttons[index].invoke()
                self.assertEqual(peer.recv(100), f"YGO {kind} {angle} 0.3800\n".encode())
            a.last_rx -= .3
            a.request_goal("REL")
            a.clear()
            a.stop("ESC")
            self.assertEqual(peer.recv(100), b"YHOLD\n")
            tabs.select(0)
            self.root.update()
            self.assertTrue(a.dm_entries["yaw_rate_kp"].winfo_ismapped())
            self.assertFalse(a.dm_entries["yaw_pos_kp"].winfo_ismapped())
            a.wire.all_params = {"yaw_rate_limit": 90, "yaw_tau_limit": 2}
            a.fill_dm_params()
            speed, torque = a.dm_entries["yaw_rate_limit"], a.dm_entries["yaw_tau_limit"]
            with patch("chassis_scope_gui.messagebox.askokcancel", return_value=True) as confirm:
                set_text(speed, 361)
                a.apply()
                set_text(speed, 360)
                set_text(torque, 15)
                a.apply()
                confirm.assert_not_called()
                set_text(torque, 2)
                a.apply()
                confirm.assert_called_once()
                self.assertEqual(peer.recv(100), b"SET yaw_rate_limit 360\nGET\n")
            a.wire.all_params["yaw_rate_limit"] = 360
            a.fill_dm_params()
            self.assertEqual(speed.get(), "360")
            a.disconnect("离线")
            self.assertFalse(a.cascade_connected)

    def test_yaw_controls(self):
        a = self.app
        self.root.geometry("1070x712")
        a.set_module("yaw")
        self.root.update()
        self.assertTrue(a.dm_apply_btn.winfo_ismapped())
        self.assertEqual(a.dm_entries["yaw_rel_kp"].get(), "12")
        self.assertEqual(a.dm_entries["yaw_pos_kp"].get(), "20")
        self.assertEqual(a.dm_entries["yaw_rate_ff"].get(), "0.6")
        self.assertEqual(a.dm_entries["follow_rate_ff"].get(), "1")
        for key in ("gyro_raw", "yaw_ff", "follow_ff"):
            self.assertIn(key, a.toggles)
        for key in ("error", "tff", "velocity", "torque"):
            self.assertTrue(a.toggles[key].get())
            self.assertTrue(a.readings[key].winfo_ismapped())
        a.set_module("chassis")
        self.assertTrue(a.toggles["meas"].get())

    def setUp(self):
        self.root = tk.Tk()
        self.app = Scope(self.root)
        logdir = tempfile.TemporaryDirectory()
        self.addCleanup(logdir.cleanup)
        self.app.stop_log = Path(logdir.name) / "yaw_stop.log"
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
