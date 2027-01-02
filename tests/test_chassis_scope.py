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
from chassis_scope import (DEFAULTS, DM_MODULES, PARAMS, REQUIRED, TRACES, Demo, Protocol, Response,
                           number, yaw_cap, yaw_osc_demand)
from chassis_scope_gui import Scope, set_text, tk
from chassis_plot import speed_scale, clipped_paths


class AnalysisTest(unittest.TestCase):
    def test_chassis_gain_ranges(self):
        follow = DM_MODULES["yaw"]["params"]
        wheel_gains = [f"{term}_id{i}" for i in (4, 1, 2, 3) for term in ("kp", "ki")]
        for key in ("kp", "ki", "kd", *wheel_gains, "follow_kp", "follow_ki", "follow_kd"):
            title, _, low, high = (PARAMS if key in PARAMS else follow)[key]
            for value in (0, 100000, 1e20):
                self.assertEqual(number(value, low, high, title), value)
            if key in PARAMS:
                self.assertEqual(number(-1e20, low, high, title), -1e20)
            else:
                with self.assertRaises(ValueError):
                    number(-1, low, high, title)
            for invalid in ("nan", "inf", "1e39", "-1e39"):
                with self.assertRaises(ValueError):
                    number(invalid, low, high, title)

    def test_wheel_demo_derivative(self):
        demo = Demo()
        self.assertEqual(demo.params["kd"], 0)
        demo.params.update(kp_id4=0, ki_id4=0, kd=-10000, ff_id4=0)
        demo.run(0, .2, 1)
        sample = demo.sample(0)
        self.assertAlmostEqual(sample["chassis_cur0"], -50, delta=1)
        demo.stop()
        self.assertEqual(demo.sample(0)["chassis_cur0"], 0)

    def test_s2_preheat_is_not_calibration_hold(self):
        live = dict(yc_continuous=1, yc_active=1, s1=3, s2=1, yc_phase=0)
        self.assertTrue(Scope.static_ready(dict(live, s2_friction_mode=0)))
        self.assertFalse(Scope.static_ready(dict(live, s2_friction_mode=1)))

    def test_yaw_demand_and_ranges(self):
        params = DM_MODULES["yaw"]["params"]
        defaults = {k: spec[1] for k, spec in params.items()}
        self.assertEqual(yaw_cap(defaults), 10)
        self.assertIsNone(yaw_cap(dict(defaults, yc_continuous=1, mode=ord("A"), homing=0)))
        self.assertEqual(yaw_cap(dict(defaults, yc_continuous=1, mode=ord("B"), homing=0)), 10)
        self.assertEqual(yaw_cap(dict(defaults, yaw_max_torque_nm=3)), 3)
        self.assertEqual(yaw_osc_demand(30, .5, defaults),
                         ("需求 377°/s、4737°/s²", ""))
        self.assertEqual(yaw_osc_demand(30, .5, dict(defaults, yaw_rate_limit=360)),
                         ("需求 377°/s、4737°/s²", "超限速"))
        self.assertIn("超起速斜坡", yaw_osc_demand(30, .5, dict(defaults, yaw_accel_deg_s2=350))[1])
        self.assertEqual(yaw_osc_demand(-30, 2, defaults)[1], "")
        self.assertEqual(params["yaw_mode_a_mit_kp"][1:], (4.5, 0, 500))
        self.assertEqual(params["yaw_mode_a_mit_kd"][1:], (1.2, 0, 5))
        for k in ("yaw_tau_limit", "yaw_max_torque_nm", "yaw_rel_limit_nm"):
            title, _, low, high = params[k]
            self.assertEqual(number("10", low, high, title), 10)
            for invalid in (10.0001,12,"nan","inf"):
                with self.assertRaises(ValueError):
                    number(invalid, low, high, title)
        self.assertEqual(params['yaw_rate_limit'][1:], (420,5,2000))
        self.assertEqual(params['yaw_angle_kp'][1], 6.5)
        self.assertEqual(params['yaw_rate_kp'][1], 2.0)
        for key in ("yaw_angle_kp", "yaw_angle_ki", "yaw_angle_kd",
                    "yaw_rate_kp", "yaw_rate_ki", "yaw_rate_kd", "yaw_pos_kp", "yaw_ki", "yaw_rel_kp"):
            title, _, low, high = params[key]
            for value in (10000, -10000, 0, 1e-11, 1e20):
                self.assertEqual(number(value, low, high, title), value)
            for invalid in ("nan", "inf", "-inf", "1e39", "-1e39"):
                with self.assertRaises(ValueError):
                    number(invalid, low, high, title)
        self.assertEqual(params['yaw_accel_deg_s2'][1], 5000)
        self.assertEqual(params['yaw_accel_deg_s2'][3], 5000)
        for k, maximum in (("yaw_accel_deg_s2",5000),("yaw_rate_limit",2000),("yaw_speed_deg_s",2000)):
            title, _, low, high = params[k]
            self.assertEqual(number(maximum, low, high, title), maximum)
            with self.assertRaises(ValueError):
                number(maximum+.01, low, high, title)

    def test_speed_grid_and_clip(self):
        low, high, step = speed_scale(359.8, 360, 145)
        self.assertLessEqual(step, .1)
        self.assertLessEqual(low*step, 359.8)
        self.assertGreaterEqual(high*step, 360)
        self.assertEqual(speed_scale(-360, 360, 144, .5, 360), (717, 723, .5))
        paths = list(clipped_paths([(0, 5), (2, -5), (4, -5), (6, 5)], 0, 10))
        self.assertEqual(paths, [[(0, 5), (1, 0)], [(5, 0), (6, 5)]])
        self.assertEqual(list(clipped_paths([(0, -5), (4, 15)], 0, 10)), [[(1, 0), (3, 10)]])

    def test_neck_tuning_limits(self):
        self.assertEqual(set(DM_MODULES["neck"]["params"]), {
            "neck_pos_kp", "neck_ki", "neck_max_torque_nm", "neck_speed_deg_s", "neck_accel_deg_s2",
            "neck_head_ff", "neck_gravity_scale", "neck_default_gravity_nm"})
        for name, expected in (("neck_speed_deg_s", 120), ("neck_accel_deg_s2", 1400), ("neck_max_torque_nm", 10)):
            text, default, low, high = DM_MODULES["neck"]["params"][name]
            self.assertEqual(default, expected)
            self.assertEqual(high, expected)
            for value in ("0", "5.5", str(expected)):
                self.assertEqual(number(value, low, high, text), float(value))
            for bad in (str(expected+1), "-1", "nan", "inf", "-inf", "1e40", "x"):
                with self.assertRaises(ValueError):
                    number(bad, low, high, text)

    def test_head_tuning_limits(self):
        expected_params = {"head_jog_speed_deg_s": (230, 0, 230),
                           "head_pos_kp": (12, 0, 30),
                           "head_pos_ki": (10, 0, 30),
                           "head_motor_kd": (1.05, 0, 5),
                           "head_gravity_scale": (1.0, 0, 1.2)}
        head = DM_MODULES["head"]
        self.assertEqual(set(head["params"]), set(expected_params))
        self.assertFalse({"head_target_deg", "head_cmd_deg", "head_plan_deg_s"} &
                         {trace[3] for trace in head["traces"].values()})
        for name, expected in expected_params.items():
            text, default, low, high = head["params"][name]
            self.assertEqual((default, low, high), expected)
            for valid in (low, default, high):
                self.assertEqual(number(valid, low, high, text), valid)
            for bad in (low - 1, high + 1, "nan", "inf"):
                with self.assertRaises(ValueError):
                    number(bad, low, high, text)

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
                # Neck and head now share a single IMU Pitch channel.
                keys.extend(v[3] for v in DM_MODULES[key]["traces"].values() if v[3] not in keys)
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
                if key == "head":
                    expected = {"pitch_target_deg", "imu_pitch_deg", "pitch_plan_deg_s",
                                "imu_pitch_rate_deg_s", "head_mit_vel_deg_s", "head_velocity_deg_s",
                                "head_tff_nm", "head_torque"}
                    for metric, channel in zip(a.metrics, ("pitch_plan_deg_s", "imu_pitch_rate_deg_s",
                                                           "head_mit_vel_deg_s", "head_velocity_deg_s")):
                        self.assertEqual(metric["text"], a._fmt_dm(keys.index(channel), "°/s"))
                    self.assertIn(f"{keys.index('pitch_target_deg'):+.2f}°", a.head_move_info["text"])
                    self.assertIn(f"4310 编码器角度  {keys.index('head_actual_deg'):+.2f}°", a.head_move_info["text"])
                    self.assertIn(f"IMU  {keys.index('imu_pitch_deg'):+.2f}°", a.head_move_info["text"])
                    state = a._dm_state({
                        "mode": ord("B"),
                        "pitch_target_deg": keys.index("pitch_target_deg"),
                        "head_actual_deg": keys.index("head_actual_deg"),
                        "imu_pitch_deg": keys.index("imu_pitch_deg"),
                    })
                    self.assertIn("编码器", state)
                    self.assertIn("IMU", state)
                    self.assertNotIn("imu_filt", a.toggles)
                    self.assertEqual(set(a.dm_entries), set(DM_MODULES["head"]["params"]))
                else:
                    expected = {"neck_" + n for n in
                                ("actual_deg", "target_deg", "plan_deg_s", "velocity_deg_s", "tff_nm", "torque")}
                    self.assertEqual(a.dm_param_rows["neck_head_ff"]["text"], "实测颈速联动")
                self.assertEqual({s[4] for s in series}, expected)
                for k, _, unit, _, channel, dashed in series:
                    self.assertEqual(dashed, k in ("target", "plan", "tff", "pitch_plan", "mit_vel"))
                    self.assertEqual(a.readings[k]["text"], a._fmt_dm(keys.index(channel), unit))
                a.toggles["tau_est"].set(True)
                with patch.object(a.plot, "draw_series", wraps=a.plot.draw_series) as draw:
                    a.draw(time.monotonic())
                self.assertIn((key + "_tau_est_nm", True), [(s[4], s[5]) for s in draw.call_args.args[1]])
                self.assertTrue(a.readings["tau_est"].winfo_ismapped())
                self.assertEqual(a.readings["tau_est"]["text"], a._fmt_dm(keys.index(key + "_tau_est_nm"), "N·m"))
            values = dict(neck_head_ff=.75, neck_speed_deg_s=45, neck_accel_deg_s2=550)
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
                if module == "head":
                    self.assertEqual([tabs.tab(tab, "text") for tab in tabs.tabs()], ["俯仰控制", "Yaw 联动"])
                    changes = dict(head_jog_speed_deg_s=210, head_pos_kp=10, head_pos_ki=0,
                                   head_gravity_scale=.875, head_motor_kd=2.5)
                    invalid = ("head_jog_speed_deg_s", 230.01)
                else:
                    tabs.select(1)
                    self.assertEqual(tabs.tab(tabs.select(), "text"), "位置与保持")
                    changes = dict(neck_gravity_scale=.875, neck_pos_kp=45)
                    invalid = ("neck_gravity_scale", 1.3)
                self.root.update()
                for name, v in changes.items():
                    self.assertTrue(a.dm_entries[name].winfo_ismapped())
                    set_text(a.dm_entries[name], v)
                confirm.reset_mock()
                name, bad = invalid
                set_text(a.dm_entries[name], bad)
                a.apply()
                confirm.assert_not_called()
                set_text(a.dm_entries[name], changes[name])
                if module == "neck":
                    set_text(a.dm_entries["neck_max_torque_nm"], 10.01)
                    a.apply()
                    confirm.assert_not_called()
                    set_text(a.dm_entries["neck_max_torque_nm"], 10)
                else:
                    self.assertNotIn("head_max_torque_nm", a.dm_entries)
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

    def test_head_world_angle_fallback(self):
        a = self.app
        a.set_module("head")
        a.draw(time.monotonic())
        self.assertNotEqual(a.readings["target"]["text"], "—")
        # Do not display an encoder target in place of a missing world target.
        a.sim = None
        a.clear()
        a.sock, peer = socket.socketpair()
        with peer:
            a.rows.append(dict(t=.1, head_target_deg=144, head_cmd_deg=143, head_plan_deg_s=45,
                               imu_pitch_deg=2.5, head_tau_est_nm=-.5,
                               pitch_plan_deg_s=45, head_mit_vel_deg_s=-45))
            a.draw(time.monotonic())
            self.assertEqual(a.readings["target"]["text"], "—")
            self.assertNotIn("144", a.head_move_info["text"])
            self.assertIn("旧版车端", a.dm_hint["text"])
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
                        yaw_release_brake=1, yaw_rel_trip_deg_s=300, yaw_over_ms=15, yaw_rate_limit=360,
                        yc_osc_amp=0, yc_osc_period=0, yc_osc_center_deg=0, yc_rel_limited=0,
                        yc_osc_ff_deg_s=0, yaw_tau_limit=7, yaw_max_torque_nm=10,
                        yaw_accel_deg_s2=350, yaw_tff_nm=1.8, yc_saturated=0)
            peer.sendall(("CH " + ",".join(data) + "\nD .38 " +
                          " ".join(map(str, data.values())) + "\n").encode())
            a.receive(time.monotonic())
            self.assertTrue(a.cascade_connected)
            a.draw(a.last_rx)
            self.assertEqual(a.rows[-1]["yc_effective_tau_nm"], 7)
            self.assertIn("有效限矩 7 N·m", a.advice.cget("text"))
            self.assertIn("未饱和", a.advice.cget("text"))
            set_text(a.osc_period, .5)
            a.display_goal(a.rows[-1], a.last_rx)
            self.assertIn("4737", a.osc_hint.cget("text"))
            self.assertIn("超限速", a.osc_hint.cget("text"))
            for label in ("松杆减速", "300°/s", "15 / 80 ms", "360°/s"):
                self.assertIn(label, a.dm_hint.cget("text"))
            a.rows[-1].update(yaw_rel_base_deg_s=260)
            a.draw(a.last_rx)
            self.assertIn("超过 260°/s", a.dm_hint.cget("text"))
            a.rows[-1].update(yaw_rel_base_deg_s=550, yaw_rel_trip_deg_s=600, yaw_rate_limit=420)
            a.draw(a.last_rx)
            for label in ("世界上限 420°/s", "相对速度保护 600°/s", "超过 550°/s"):
                self.assertIn(label, a.dm_hint.cget("text"))
            a.rows[-1].update(yaw_rel_base_deg_s=260, yaw_rate_limit=360)
            a.rows[-1].update(yaw_release_brake=0, yaw_rel_trip_deg_s=260, yaw_over_ms=0)
            a.draw(a.last_rx)
            self.assertNotIn("80 ms", a.dm_hint.cget("text"))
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
            self.assertTrue(a.osc_btn.winfo_ismapped())
            del a.rows[-1]["yc_osc_center_deg"]
            a.display_goal(a.rows[-1], a.last_rx)
            a.rows[-1].update(yc_simple=1, yaw_rate_limit=420, yaw_rel_trip_deg_s=550,
                              yc_rel_limited=0, yaw_release_brake=0)
            a.draw(a.last_rx)
            self.assertIn("简化串级 PID", a.dm_hint.cget("text"))
            self.assertIn("达到 550°/s 锁机", a.dm_hint.cget("text"))
            a.diagnose_id7()
            self.assertFalse(a.toggles["id7_pred"].get())
            self.assertTrue(a.toggles["id7_diff"].get())
            a.fold_yaw_curves()
            self.assertFalse(a.curve_rows["rel_budget"].grid_info())
            self.assertTrue(a.curve_rows["rel_trip"].grid_info())
            a.rows[-1].update(yc_continuous=1, yaw_rel_trip_deg_s=0, s1=3, s2=3)
            a.draw(a.last_rx)
            self.assertIn("1 ms", a.dm_hint.cget("text"))
            self.assertIn("提交即执行", a.goal_status.cget("text"))
            self.assertFalse(a.curve_rows["rel_trip"].grid_info())
            self.assertFalse(a.dm_entries["yaw_accel_deg_s2"].master.winfo_manager())
            self.assertNotIn("超起速斜坡", yaw_osc_demand(30, .5, a.rows[-1])[1])
            a.rows[-1].update(yc_continuous=0, yc_simple=0, yaw_rate_limit=360, yaw_rel_trip_deg_s=260)
            a.draw(a.last_rx)
            self.assertTrue(a.curve_rows["rel_budget"].grid_info())
            self.assertEqual(str(a.osc_btn["state"]), "disabled")
            a.request_osc()
            self.assertIn("旧版 NUC", a.osc_hint.cget("text"))
            a.rows[-1]["yc_osc_center_deg"] = 151.5
            a.display_goal(a.rows[-1], a.last_rx)
            self.assertLess(a.osc_btn.winfo_rooty()+a.osc_btn.winfo_height(),
                            self.root.winfo_rooty()+self.root.winfo_height())
            for angle, period in (("nan", 4), ("181", 4), ("0", 4), ("30", "nan"),
                                  ("30", ".4"), ("30", "121")):
                set_text(a.osc_angle, angle)
                set_text(a.osc_period, period)
                a.last_rx = time.monotonic()
                a.request_osc()
            set_text(a.osc_angle, 30)
            set_text(a.osc_period, 4)
            a.last_rx = time.monotonic()
            a.osc_btn.invoke()
            self.assertEqual(peer.recv(100), b"YOSC 30 4 0.3800\n")
            a.rows[-1].update(yc_phase=6, yc_ready=0, yc_goal_deg=12.5, yc_osc_amp=30, yc_osc_period=4)
            a.display_goal(a.rows[-1], a.last_rx)
            self.assertIn("周期运动", a.goal_status.cget("text"))
            self.assertIn("±30° / 4 s", a.goal_numbers.cget("text"))
            self.assertIn("中心 +151.5°", a.goal_numbers.cget("text"))
            a.rows[-1]["yc_rel_limited"] = 1
            a.draw(a.last_rx)
            self.assertIn("相对速度预限", a.dm_hint.cget("text"))
            self.assertEqual(str(a.osc_btn["state"]), "disabled")
            a.rows[-1].update(yc_phase=0, yc_ready=1, yc_goal_deg=179, yc_osc_amp=0, yc_osc_period=0)
            a.last_rx -= .3
            a.request_goal("REL")
            a.clear()
            a.stop("ESC")
            self.assertEqual(peer.recv(100), b"YHOLD\n")
            tabs.select(0)
            self.root.update()
            self.assertTrue(a.dm_entries["yaw_rate_kp"].winfo_ismapped())
            for key in ("yaw_angle_ki", "yaw_angle_kd", "yaw_rate_kd"):
                self.assertTrue(a.dm_entries[key].winfo_ismapped())
            self.assertFalse(a.dm_entries["yaw_pos_kp"].winfo_ismapped())
            a.wire.all_params = {"yaw_rate_limit": 90, "yaw_tau_limit": 2, "yaw_max_torque_nm": 10,
                                 "yaw_accel_deg_s2": 350}
            a.fill_dm_params()
            def readback(params, error=""):
                values = {f"chassis_{k}": v for k, v in DEFAULTS.items()}
                values.update(params)
                peer.sendall((error + "PAR " + ",".join(f"{k}={v}" for k,v in values.items()) + "\n").encode())
                a.last_rx = time.monotonic()
                a.receive(a.last_rx)
                self.assertFalse(a.yaw_write)
            speed, torque = a.dm_entries["yaw_rate_limit"], a.dm_entries["yaw_tau_limit"]
            with patch("chassis_scope_gui.messagebox.askokcancel", return_value=True) as confirm:
                set_text(speed, 2001)
                a.apply()
                set_text(speed, 2000)
                set_text(a.dm_entries["yaw_accel_deg_s2"], 5001)
                a.apply()
                set_text(a.dm_entries["yaw_accel_deg_s2"], 5000)
                set_text(torque, 15)
                a.apply()
                confirm.assert_not_called()
                set_text(torque, 2)
                a.apply()
                confirm.assert_called_once()
                self.assertIn("绕线", confirm.call_args.args[1])
                self.assertEqual(peer.recv(100), b"SET yaw_rate_limit 2000\nSET yaw_accel_deg_s2 5000\nGET\n")
                readback(dict(a.wire.all_params, yaw_rate_limit=2000, yaw_accel_deg_s2=5000))
                self.assertIn("核对 2 项", a.status["text"])
                set_text(torque, 7)
                a.apply()
                self.assertEqual(peer.recv(100), b"SET yaw_tau_limit 7\nGET\n")
                readback(dict(a.wire.all_params, yaw_tau_limit=7))
                self.assertIn("有效限矩 7 N·m", a.status["text"])
                set_text(torque, 10)
                a.apply()
                self.assertEqual(peer.recv(100), b"SET yaw_tau_limit 10\nGET\n")
                self.assertIn("9.5 N·m", confirm.call_args.args[1])
                readback(a.wire.all_params, "ERR yaw_tau_limit out of range\n")
                self.assertIn("请求 10 / 读回 7", a.status["text"])
                self.assertEqual(torque.get(), "7")
            a.wire.all_params.update(yaw_angle_kp=5, yaw_angle_ki=0, yaw_angle_kd=0,
                                     yaw_rate_kp=1.5, yaw_rate_ki=.6, yaw_rate_kd=0)
            a.fill_dm_params()
            with patch("chassis_scope_gui.messagebox.askokcancel", return_value=True) as confirm:
                set_text(a.dm_entries["yaw_angle_ki"], 2)
                set_text(a.dm_entries["yaw_angle_kd"], 0.5)
                set_text(a.dm_entries["yaw_rate_kd"], 0.25)
                a.apply()
                confirm.assert_called_once()
                self.assertEqual(peer.recv(200),
                                 b"SET yaw_angle_ki 2\nSET yaw_angle_kd 0.5\nSET yaw_rate_kd 0.25\nGET\n")
                readback(dict(a.wire.all_params, yaw_angle_ki=2, yaw_angle_kd=.5, yaw_rate_kd=.25))
                self.assertIn("核对 3 项", a.status["text"])
            with patch("chassis_scope_gui.messagebox.askokcancel", return_value=True) as confirm:
                gains = dict(yaw_angle_kp=10000, yaw_angle_ki=121, yaw_angle_kd=36.1,
                             yaw_rate_kp=10000, yaw_rate_ki=-1, yaw_rate_kd=2.51)
                for key, value in gains.items():
                    a.yaw_range_hint(key)
                    set_text(a.dm_entries[key], value)
                a.apply()
                confirm.assert_called_once()
                expected = "".join(f"SET {k} {v}\n" for k, v in gains.items()) + "GET\n"
                self.assertEqual(peer.recv(512), expected.encode())
                readback(dict(a.wire.all_params, **gains))
                self.assertIn("核对 6 项", a.status["text"])
                self.assertEqual(a.dm_entries["yaw_rate_kp"].get(), "10000")
            a.wire.all_params["yaw_rate_limit"] = 360
            a.fill_dm_params()
            self.assertEqual(speed.get(), "360")
            a.disconnect("离线")
            self.assertFalse(a.cascade_connected)

    def test_yaw_encoder_trip_replay(self):
        a = self.app
        self.root.geometry("1070x712")
        a.sim = None
        a.clear()
        a.set_module("yaw")
        a.rx = b""
        a.sock, peer = socket.socketpair()
        a.sock.setblocking(False)
        with peer:
            data = dict.fromkeys(sorted(REQUIRED), 0)
            data.update(yc_enabled=1, yc_active=1, yc_ready=0, yc_phase=4,
                        yaw_tau_limit=10, yaw_max_torque_nm=10, yc_output_limit_nm=2.5,
                        yaw_world_rate_deg_s=-230, yaw_velocity_deg_s=-118,
                        yc_id7_diff_deg_s=0, yc_id7_diff_valid=0, yc_id7_pred_deg_s=-146,
                        rearm_blocked=0, lock_count=0, lock_yaw_trip_deg_s=0,
                        lock_yaw_world_deg_s=0, lock_yaw_velocity_deg_s=0,
                        lock_yaw_diff_deg_s=0, lock_yaw_diff_valid=0, lock_yaw_pred_deg_s=0)
            peer.sendall(("CH " + ",".join(data) + "\n").encode())
            def sample(t):
                peer.sendall((f"D {t} " + " ".join(map(str, data.values())) + "\n").encode())
                a.receive(time.monotonic())
            sample(2)
            a.id7_btn.invoke()
            self.root.update()
            a.draw(time.monotonic())
            self.assertEqual(a.readings["id7_diff"]["text"], "—")
            self.assertEqual(a.rows[-1]["yc_effective_tau_nm"], 2.5)
            self.assertTrue(a.curves_btn.winfo_ismapped())
            self.assertLessEqual(a.speed_tools.winfo_reqwidth(), a.speed_tools.winfo_width())
            data.update(yc_id7_diff_deg_s=-232, yc_id7_diff_valid=1, yaw_velocity_deg_s=-249.8)
            sample(2.01)
            data.update(rearm_blocked=1, lock_count=1, yc_active=0, yc_phase=0,
                        lock_yaw_trip_deg_s=260, lock_yaw_velocity_deg_s=-285,
                        lock_yaw_world_deg_s=-237.3, lock_yaw_diff_deg_s=-250,
                        lock_yaw_diff_valid=1, lock_yaw_pred_deg_s=-310,
                        yaw_world_rate_deg_s=0, yaw_velocity_deg_s=-15)
            peer.sendall(b"LOCK 1 ID7 speed limit\n")
            sample(2.02)
            sample(3.51)
            a.draw(time.monotonic())
            self.assertEqual(a.rows[-2]["yaw_velocity_deg_s"], -15)
            self.assertEqual(a.yaw_trip_rows[-1]["t"], 2.02)
            self.assertEqual(len(a.plot.find_withtag("id7_trip")), 1)
            self.assertEqual(len(a.plot.find_withtag("id7_threshold")), 2)
            self.assertIn("-285.0", a.advice["text"])
            self.assertIn("-237.3", a.advice["text"])
            self.assertIn("锁机回放", a.title["text"])
            # New firmware keeps the original trip capture, without a prediction trace.
            a.rows[-1]["yc_simple"] = 1
            a.diagnose_id7()
            a.draw(time.monotonic())
            self.assertFalse(a.toggles["id7_pred"].get())
            self.assertEqual(len(a.plot.find_withtag("id7_trip")), 1)
            self.assertEqual(len(a.plot.find_withtag("id7_threshold")), 2)
            a.pause()
            a.draw(time.monotonic())
            self.assertFalse(a.plot.find_withtag("id7_trip"))
            a.pause()
            data.update(rearm_blocked=0)
            sample(3.52)
            self.assertFalse(a.yaw_trip_rows)
            a.clear()
            data.update(rearm_blocked=1)
            sample(5)
            self.assertFalse(a.yaw_trip_rows)

    def test_yaw_speed_view(self):
        a = self.app
        self.root.geometry("1070x712")
        a.set_module("yaw")
        a.rows.clear()
        rows = [dict(t=i*.01, yaw_target_rate_deg_s=360, yaw_world_rate_deg_s=359.8,
                     yaw_velocity_deg_s=130, yc_rate_error_deg_s=.2) for i in range(51)]
        a.rows.extend(r.copy() for r in rows)
        for k, checked in a.toggles.items():
            checked.set(k in ("rate","velocity"))
        a.draw(time.monotonic())
        self.assertIn("含底盘转速", a.analysis_hint.cget("text"))
        a.compare_speed()
        self.root.update()
        a.draw(time.monotonic())
        self.assertEqual({k for k, checked in a.toggles.items() if checked.get()}, {"gyro","rate","rate_err"})
        self.assertGreater(a.plot.winfo_height(), 210)
        self.assertFalse(a.curve_rows["velocity"].winfo_ismapped())
        self.assertEqual(set(a.plot.speed_axes), {"°/s","误差"})
        self.assertLessEqual(a.plot.speed_axes["°/s"][-1], .2)
        a.speed_div["°/s"].set("1")
        a.speed_div["误差"].set("0.5")
        a.draw(time.monotonic())
        top, base, low, high, step = a.plot.speed_axes["°/s"]
        self.assertEqual((low+high)*step/2, 360)
        self.assertEqual(a.plot.speed_axes["误差"][-1], .5)
        a.plot.event_generate("<MouseWheel>", delta=120, x=200, y=int((top+base)/2))
        self.assertEqual(a.speed_div["°/s"].get(), "0.5")
        self.assertEqual(a.speed_div["误差"].get(), "0.5")
        a.fold_yaw_curves()
        self.root.update()
        self.assertTrue(a.curve_rows["velocity"].winfo_ismapped())
        a.toggles["velocity"].set(True)
        a.speed_center.set("跟随 ID7")
        a.draw(time.monotonic())
        _, _, low, high, step = a.plot.speed_axes["°/s"]
        self.assertEqual((low+high)*step/2, 130)
        self.assertTrue(any(a.plot.itemcget(i, "text") == "部分超出显示范围"
                            for i in a.plot.find_all() if a.plot.type(i) == "text"))
        a.reset_speed_view()
        self.assertEqual(a.speed_center.get(), "跟随目标")
        self.assertTrue(all(v.get() == "自动" for v in a.speed_div.values()))
        self.assertEqual(list(a.rows), rows)
        a.rows.clear()
        a.set_module("chassis")
        self.root.update()
        self.assertFalse(a.speed_tools.winfo_ismapped())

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
        # Keep the test window separate from the operator's GUI. Only the local TCP
        # test sets a usable listener port.
        self.root.geometry("+30000+30000")
        self.app = Scope(self.root, host="127.0.0.1", port=0)
        self.root.title("GKD offline GUI test")
        logdir = tempfile.TemporaryDirectory()
        self.addCleanup(logdir.cleanup)
        self.app.stop_log = Path(logdir.name) / "yaw_stop.log"
        self.root.after_cancel(self.app.timer)
        self.root.update()

    def tearDown(self):
        self.app.close()

    @patch("chassis_scope_gui.messagebox.askokcancel", return_value=True)
    def test_mode_a_mit_pd(self, confirm):
        a = self.app
        a.sim = None
        a.clear()
        a.rx = b""
        a.sock, peer = socket.socketpair()
        with peer:
            a.sock.setblocking(False)
            peer.settimeout(1)
            a.cascade_connected = True
            a.set_module("yaw")
            params = {f"chassis_{k}": v for k, v in DEFAULTS.items()}
            params.update({k: spec[1] for k, spec in DM_MODULES["yaw"]["params"].items()
                           if k != "follow_deadband_deg"})
            def readback():
                peer.sendall(("PAR " + ",".join(f"{k}={v}" for k,v in params.items()) + "\n").encode())
                a.last_rx = time.monotonic()
                a.receive(a.last_rx)
            readback()
            a.yaw_tabs.select(1)
            self.root.update()
            gains = dict(yaw_mode_a_mit_kp=6, yaw_mode_a_mit_kd=1.5)
            self.assertEqual({k for k in a.dm_entries if k.startswith("yaw_mode_a_")}, set(gains))
            for k, value in gains.items():
                self.assertTrue(a.dm_entries[k].winfo_ismapped(), k)
                a.yaw_range_hint(k)
                set_text(a.dm_entries[k], value)
            a.apply()
            expected = "".join(f"SET {k} {v}\n" for k,v in gains.items()) + "GET\n"
            self.assertEqual(peer.recv(1024), expected.encode())
            params.update(gains)
            readback()
            self.assertIn("核对 2 项", a.status["text"])
            self.assertEqual(a.dm_entries["yaw_mode_a_mit_kp"].get(), "6")
            self.assertEqual(a.dm_entries["yaw_mode_a_mit_kd"].get(), "1.5")
            self.assertEqual(a.dm_entries["yaw_rate_kp"].get(), "2")

    @patch("chassis_scope_gui.messagebox.askokcancel", return_value=True)
    def test_drive_write_and_readback(self, confirm):
        a = self.app
        a.sim = None
        a.clear()
        a.rx = b""
        a.sock, peer = socket.socketpair()
        with peer:
            a.sock.setblocking(False)
            peer.settimeout(1)
            a.last_rx = time.monotonic()
            params = {f"chassis_{k}": v for k, v in DEFAULTS.items()}
            params.update(chassis_max_wheel_mps=.7, chassis_accel_mps2=3, yaw_angle_kp=4.5,
                          follow_kp=.8, follow_deadband_deg=.5, follow_kd=0)
            def readback():
                peer.sendall(("PAR " + ",".join(f"{k}={v}" for k,v in params.items()) + "\n").encode())
                a.receive(time.monotonic())
                self.assertEqual(a.wire.all_params, params)
            readback()
            set_text(a.entries["max_wheel_mps"], 1.2)
            set_text(a.entries["accel_mps2"], 6)
            a.apply()
            self.assertEqual(peer.recv(1024), b"SET chassis_accel_mps2 6\nSET chassis_max_wheel_mps 1.2\nGET\n")
            params.update(chassis_max_wheel_mps=1.2, chassis_accel_mps2=6)
            readback()
            for motor in (4, 1, 2, 3):
                kp, ki = f"kp_id{motor}", f"ki_id{motor}"
                set_text(a.entries[kp], 15000 + motor)
                set_text(a.entries[ki], -motor)
                a.apply()
                expected = f"SET chassis_{kp} {15000 + motor}\nSET chassis_{ki} {-motor}\nGET\n"
                self.assertEqual(peer.recv(1024), expected.encode())
                params[f"chassis_{kp}"] = 15000 + motor
                params[f"chassis_{ki}"] = -motor
                readback()
                self.assertEqual(a.entries[kp].get(), str(15000 + motor))
                self.assertEqual(a.entries[ki].get(), str(-motor))
            # Older servers only expose the two broadcast settings.
            for motor in (4, 1, 2, 3):
                del params[f"chassis_kp_id{motor}"], params[f"chassis_ki_id{motor}"]
            readback()
            self.assertEqual(str(a.entries["ki_id4"]["state"]), "disabled")
            self.root.update_idletasks()
            self.assertTrue(a.entries["kp"].winfo_ismapped())
            set_text(a.entries["kp"], 100000)
            set_text(a.entries["ki"], 10000)
            a.apply()
            self.assertEqual(peer.recv(1024), b"SET chassis_kp 100000\nSET chassis_ki 10000\nGET\n")
            params.update(chassis_kp=100000, chassis_ki=10000)
            readback()
            self.assertEqual(a.params["kp"], 100000)
            self.assertEqual(a.params["ki"], 10000)
            set_text(a.entries["kd"], -12.5)
            a.apply()
            self.assertEqual(peer.recv(1024), b"SET chassis_kd -12.5\nGET\n")
            params["chassis_kd"] = -12.5
            readback()
            self.assertEqual(a.entries["kd"].get(), "-12.5")
            del params["chassis_kd"]
            readback()
            self.assertEqual(str(a.entries["kd"]["state"]), "disabled")
            self.assertEqual(a.entries["kd"].get(), "未支持")
            for key, value in (("ff_id4", -25000), ("ff_id1", 0), ("ff_id2", 123.25), ("ff_id3", 50000)):
                set_text(a.entries[key], value)
                params["chassis_" + key] = value
            a.apply()
            self.assertEqual(peer.recv(1024), b"SET chassis_ff_id4 -25000\nSET chassis_ff_id1 0\n"
                                              b"SET chassis_ff_id2 123.25\nSET chassis_ff_id3 50000\nGET\n")
            readback()
            self.assertEqual(a.entries["ff_id2"].get(), "123.25")
            del params["chassis_ff_id2"]
            readback()
            self.assertEqual(str(a.entries["ff_id2"]["state"]), "disabled")
            a.cascade_connected = True
            a.set_module("yaw")
            set_text(a.dm_entries["follow_deadband_deg"], .6)
            set_text(a.dm_entries["follow_kp"], .9)
            a.apply()
            self.assertEqual(peer.recv(1024), b"SET follow_kp 0.9\nSET follow_deadband_deg 0.6\nGET\n")
            params.update(follow_kp=.9, follow_deadband_deg=.6)
            readback()
            self.assertFalse(a.yaw_write)
            del params["follow_deadband_deg"]
            params.update(follow_ki=0)
            readback()
            for k in ("follow_kp", "follow_ki", "follow_kd"):
                a.yaw_range_hint(k)
                set_text(a.dm_entries[k], 10000)
            a.apply()
            self.assertEqual(peer.recv(1024), b"SET follow_kp 10000\nSET follow_ki 10000\nSET follow_kd 10000\nGET\n")
            params.update(follow_kp=10000, follow_ki=10000, follow_kd=10000)
            readback()
            self.assertFalse(a.yaw_write)

    def test_infantry_tunnel_drive(self):
        a = self.app
        self.assertEqual(float(a.entries["max_wheel_mps"].get()), .7)
        self.assertEqual(float(a.entries["accel_mps2"].get()), 2.5)
        set_text(a.speed, "0.71")
        a.start()
        self.assertFalse(a.running)
        set_text(a.speed, "0.7")
        set_text(a.duration, "2")
        a.start()
        self.assertTrue(a.running)
        self.assertAlmostEqual(a.sim.sample(a.wheel)[f"chassis_tgt{a.wheel}"], .025)
        for _ in range(66):
            d = a.sim.sample(a.wheel)
        self.assertEqual(d[f"chassis_tgt{a.wheel}"], .7)
        a.stop()
        a.set_module("yaw")
        self.root.update_idletasks()
        a.yaw_tabs.select(2)
        for _ in range(25):
            self.root.update()
            if a.dm_entries["follow_ki"].winfo_ismapped():
                break
            time.sleep(.01)
        for key, expected in (("follow_kp", 2), ("follow_kd", 10), ("follow_ki", 0)):
            self.assertTrue(a.dm_entries[key].winfo_ismapped(), key)
            self.assertEqual(float(a.dm_entries[key].get()), expected)
        for key in ("follow_deadband_deg",):
            self.assertFalse(a.dm_entries[key].winfo_ismapped(), key)

    def test_demo(self):
        a = self.app
        self.root.geometry("1070x712")
        self.root.update()
        self.assertTrue(a.apply_btn.winfo_ismapped())
        self.assertEqual(a.apply_btn.winfo_height(), a.apply_btn.winfo_reqheight())
        self.assertTrue(a.entries["kd"].winfo_ismapped())
        for key in ("kp", "ki"):
            self.assertFalse(a.entries[key].winfo_ismapped())
        for motor in (4, 1, 2, 3):
            for key in ("kp", "ki", "ff"):
                self.assertTrue(a.entries[f"{key}_id{motor}"].winfo_ismapped())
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
                    set_text(a.entries["ki_id2"], "25")
                    a.apply()
                    self.assertEqual(reader.readline(), b"SET chassis_ki_id2 25\n")
                    self.assertEqual(reader.readline(), b"GET\n")
                    client.sendall(params.replace("ki_id2=10", "ki_id2=25").encode())
                    pump(lambda: a.params["ki_id2"] == 25)
                    a.estop()
                    self.assertEqual(reader.readline(), b"ESTOP\n")
            pump(lambda: not a.sock)
            self.assertFalse(a.ready())


if __name__ == "__main__":
    unittest.main(verbosity=2)
