"""Synthetic telemetry for the GUI scheduler and the NUC helper. No sockets."""
import sys
import time
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from yaw_cascade_autotune_gui import CascadeAutoTune, REQUIRED
from yaw_autotune import in_trial
from chassis_scope_gui import Scope


class SimpleTuneTest(unittest.TestCase):
    def setUp(self):
        self.sent = []
        self.rows = [dict(t=0., yc_phase=5, yc_ready=1, yc_active=1, s2=1, lock_count=0)]
        params = dict.fromkeys(REQUIRED, 1.)
        params.update(yaw_rate_limit=360, yaw_accel_deg_s2=350, yaw_rate_kd=.004)
        self.app = SimpleNamespace(rows=self.rows, sock=True, wire=SimpleNamespace(all_params=params),
                                   send=lambda line: self.sent.append(line) is None,
                                   log=lambda *args: None)
        self.auto = CascadeAutoTune(self.app)

    def tick(self, **changes):
        self.rows.append(dict(self.rows[-1], **changes))
        self.app.last_rx = time.monotonic()
        self.auto.tick(self.app.last_rx)

    def complete_group(self, **changes):
        t = self.rows[-1]["t"]
        self.rows.extend(dict(self.rows[-1], t=t+1+i*.01, **changes) for i in range(110))
        self.auto.collect_t = 0
        self.tick()

    def test_cancelled_is_hold_and_wait_for_real_confirmation(self):
        for phase in (0, 5):
            self.assertTrue(in_trial(dict(self.rows[-1], yc_phase=phase), 0))
        self.assertFalse(in_trial(dict(self.rows[-1], s2=3), 0))
        self.auto.candidates = self.auto.candidates[:1]
        self.complete_group(yc_ready=0)
        self.assertEqual(self.auto.phase, "confirm")
        self.assertGreater(self.auto.static_results[0]["samples"], 40)
        self.tick()
        self.assertFalse(self.auto.confirm_sent)
        self.tick(yc_ready=1)
        self.assertIn("YOSC 30 0.5 ", self.sent[-1])
        self.tick(t=5, yc_phase=1, yc_ready=0)
        self.tick(t=5.09)
        self.assertFalse(self.auto.can_confirm)
        self.tick(t=5.11)
        self.assertTrue(self.auto.can_confirm)
        self.tick(t=5.2, s2=3, yc_phase=6)
        self.assertEqual(self.auto.phase, "motion")
        self.assertTrue(in_trial(self.rows[-1], 6))
        self.assertEqual(sum(line.startswith("YOSC ") for line in self.sent), 1)

    def test_continuous_osc_starts_directly_in_middle(self):
        self.rows[-1].update(yc_continuous=1, s1=3, s2=1, yc_ready=0)
        self.assertTrue(Scope.static_ready(self.rows[-1]))
        self.auto = CascadeAutoTune(self.app)
        self.auto.candidates = self.auto.candidates[:1]
        self.complete_group()
        self.tick()
        self.assertFalse(self.auto.confirm_sent)
        self.tick(s2=3, yc_ready=1)
        self.assertTrue(self.auto.confirm_sent)
        self.tick(s2=3, yc_ready=0, yc_phase=6)
        self.assertEqual(self.auto.phase, "motion")
        self.auto.stop()
        self.assertFalse(any("yaw_accel_deg_s2" in line for line in self.sent))

    def test_proportional_follow_only_tunes_kp(self):
        self.app.wire.all_params.update(follow_kp=.8, follow_deadband_deg=.5)
        a = CascadeAutoTune(self.app)
        a._set_follow_candidates()
        self.assertNotIn("follow_kd", a.original)
        self.assertEqual(len(a.candidates), 3)
        self.assertTrue(all(set(c) == {"follow_kp"} for c in a.candidates))

    def test_follow_uses_best_position_and_independent_score(self):
        a = self.auto
        a.phase = "motion"
        a._set_motion_candidates()
        a.candidates = a.candidates[:2]
        self.complete_group(yc_phase=6, s2=3, yc_goal_deg=0)
        self.complete_group(yc_phase=6, s2=3, yc_goal_deg=5)
        self.assertEqual(a.phase, "follow")
        self.assertIn("SET yaw_angle_kp 0.75", self.sent[-4:])
        self.assertEqual(a.best_motion, float("inf"))
        self.complete_group(yc_phase=6, s2=3, yc_goal_deg=10)
        self.assertEqual(a.best_motion, 10)

    def test_interrupts_restore_once(self):
        for changes in (dict(s2=1), dict(yc_phase=5), dict(yc_active=0),
                        dict(fault=1), dict(lock_count=1), dict(rearm_blocked=1)):
            with self.subTest(changes=changes):
                self.setUp()
                self.auto.phase = "motion"
                self.auto.collect_t = 0
                self.rows[-1].update(s2=3, yc_phase=6)
                self.tick(**changes)
                self.auto.stop()
                self.assertTrue(self.auto.stopped)
                self.assertEqual(self.sent.count("YHOLD"), 1)
                self.assertIn("SET yaw_accel_deg_s2 350", self.sent)
                self.assertEqual(self.sent[-1], "GET")

    def test_esc_stops_scheduler(self):
        self.app.cascade_auto = self.auto
        self.app.sweeping = True
        self.app.stop_sweep = lambda reason: Scope.stop_sweep(self.app, reason)
        Scope.stop(self.app, "ESC")
        self.assertTrue(self.auto.stopped)
        self.assertFalse(self.app.sweeping)
        self.assertEqual(self.sent.count("YHOLD"), 1)

    def test_finish_sends_hold_and_requests_readback(self):
        self.auto.phase = "follow"
        self.auto._set_follow_candidates()
        self.auto.candidates = self.auto.candidates[:1]
        with patch.object(Path, "write_text"):
            self.complete_group(yc_phase=6, s2=3)
        self.assertTrue(self.auto.done)
        self.assertEqual(self.sent.count("YHOLD"), 1)
        self.assertEqual(self.sent[-1], "GET")
