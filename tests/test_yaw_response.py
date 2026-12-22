import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from yaw_response import ReleaseMonitor


class ReleaseTest(unittest.TestCase):
    def series(self, sign=1):
        for i in range(51):
            yield dict(t=i*.05, armed=1, yaw_world_control=1, drive=1, s2=3,
                       ch1=0, ch2=0, ch3=0, yaw_pos_kp=20, yaw_ki=0,
                       yaw_damp_nm_s_per_rad=.5, yaw_rel_deg=1.5,
                       yaw_target_rate_deg_s=sign*20 if 1 <= i < 10 else 0,
                       yaw_world_target_deg=(178+sign*min(i, 10)+180) % 360 - 180,
                       yaw_error_deg=sign*(3 if i < 14 else -2 if i < 18 else .25))

    def test_both_directions_crossing_wrap(self):
        for sign in (1, -1):
            m = ReleaseMonitor()
            for r in self.series(sign):
                m.push(r)
            result, = m.results
            self.assertEqual(result.travel, sign*10)
            self.assertEqual(result.error_peak, 3)
            self.assertEqual(result.rebound, 2)
            self.assertAlmostEqual(result.settling, .4)
            self.assertEqual(result.relative_peak, 1.5)

    def test_mixed_input_and_ineligible_modes(self):
        for key, value in (("ch1", 70), ("ch3", -50), ("ys_enabled", 1), ("drive", 0),
                           ("yaw_error_deg", float("nan")), ("yaw_pos_kp", 19), ("s2", 1)):
            m = ReleaseMonitor()
            for i, r in enumerate(self.series()):
                if i == 7:
                    r[key] = value
                m.push(r)
            self.assertFalse(m.results)

    def test_cascade_gains(self):
        rows = list(self.series())
        for r in rows:
            v = r["yaw_target_rate_deg_s"]
            r.update(yc_enabled=1, yc_active=1, yc_phase=4 if v else 0, yc_stick_deg_s=v,
                     yaw_angle_kp=4.5, yaw_angle_ki=.2, yaw_angle_kd=.1, yaw_rate_kp=1.5,
                     yaw_rate_ki=.6, yaw_rate_kd=.004, follow_kp=1.2, follow_ki=.0004, follow_kd=25)
        m = ReleaseMonitor()
        for r in rows:
            m.push(r)
        result, = m.results
        self.assertEqual(result.gains, (4.5,.2,.1,1.5,.6,.004,1.2,.0004,25))
        self.assertIn("跟随 PID  1.2 / 0.0004 / 25", result.summary())
        for key in ("yaw_angle_ki", "yaw_rate_kd", "follow_ki", "yc_phase"):
            m = ReleaseMonitor()
            for i, r in enumerate(rows):
                m.push({**r, key: 6} if i == 7 else r)
            self.assertFalse(m.results)
        m = ReleaseMonitor()
        for r in rows:
            m.push({k: v for k, v in r.items() if k not in ("yaw_angle_ki", "yaw_angle_kd", "yaw_rate_kd")})
        self.assertEqual(m.results[0].gains[:6], (4.5,0,0,1.5,.6,0))

    def test_short_observation(self):
        m = ReleaseMonitor()
        for i, r in enumerate(self.series()):
            if i == 31:
                r["ch2"] = 50
            m.push(r)
        result, = m.results
        self.assertIsNone(result.settling)
        self.assertLess(result.length, 2)


if __name__ == "__main__":
    unittest.main()
