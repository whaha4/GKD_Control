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
        for key, value in (("ch1", 70), ("ch3", -50), ("ys_enabled", 1), ("ym_enabled", 1), ("drive", 0),
                           ("yaw_error_deg", float("nan")), ("yaw_pos_kp", 19), ("s2", 1)):
            m = ReleaseMonitor()
            for i, r in enumerate(self.series()):
                if i == 7:
                    r[key] = value
                m.push(r)
            self.assertFalse(m.results)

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
