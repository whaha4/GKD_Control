"""Offline tests with synthetic DM feedback. No CAN or serial access."""
import math
from pathlib import Path
import struct
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import pitch_calib as c


def rows(neck=-67.4, head=142.3, imu=0., status=0, speed=0.):
    return [(i*.05, c.Motor(0,neck,speed,0,status), c.Motor(0,head,0,0,0), imu)
            for i in range(13)]


class Calibration(unittest.TestCase):
    def test_dm_feedback(self):
        for mid, ident, pmax, deg in [(0x12,2,12.5,-67.4), (0x15,5,18.849,142.3)]:
            raw = round((math.radians(deg)/pmax+1)*65535/2)
            payload = struct.pack(">BH",ident,raw) + bytes.fromhex("8008001a1b")
            address, motor = c.decode(c.FRAME.pack(mid,8,payload))
            self.assertEqual((address,motor.raw,motor.status),(mid,raw,0))
            self.assertAlmostEqual(motor.deg,deg,delta=.017)
            self.assertIsNone(c.decode(c.FRAME.pack(mid,7,payload)))
            self.assertIsNone(c.decode(c.FRAME.pack(mid | 0x80000000,8,payload)))
            self.assertIsNone(c.decode(c.FRAME.pack(mid,8,bytes([ident,0,0x33,21,0,0,0,0]))))
            self.assertEqual(c.FRAME.unpack(c.query_frame(ident)),(0x7ff,8,bytes([ident,0,0xcc,0,0,0,0,0])))
        self.assertIsNone(c.decode(c.FRAME.pack(0x15,8,bytes([2])+bytes(7))))

    def test_quaternion(self):
        a = math.radians(-13)/2
        f = b"\x55\xaa\x01\x04"+struct.pack("<4f",math.cos(a),0,math.sin(a),0)+b"\x00\x00\n"
        buf = bytearray(b"invalid"+f[:12])
        self.assertEqual(list(c.pitches(buf)),[])
        buf.extend(f[12:]+f)
        values = list(c.pitches(buf))
        self.assertEqual(len(values),2)
        self.assertAlmostEqual(values[0],-13.,places=4)

    def test_static_only(self):
        bad = rows()
        bad[3] = rows(head=143)[3]
        for data in ([], rows()[7:], bad, rows(status=1), rows(speed=4),
                     rows(imu=None), rows()[:5]+rows()[8:]):
            with self.assertRaises(ValueError):
                c.capture(data,.61,True)
        with self.assertRaises(ValueError):
            c.capture(rows(),.8,False)
        self.assertIsNone(c.capture(rows(imu=None),.61,False).imu_pitch_deg)

    def test_reference_at_different_neck_heights(self):
        def point(n,h):
            return c.capture(rows(n,h),.61,True)
        marks = [("1",point(-134,75.7)), ("2",point(-67.4,142.3)),
                 ("3",point(-100,129.7)), ("4",point(-67.4,121.3))]
        self.assertIn("缺少 5",c.report(marks))
        marks.extend([("5",point(-67.4,142.3)), ("5",point(-100,109.7))])
        self.assertAlmostEqual(c.zero_of(marks),209.7)
        report = c.report(marks)
        for s in ("颈部跨度 66.600°","下端 -20.000° / 上端 +21.000°","相对跨度 41.000°"):
            self.assertIn(s,report)
        marks.append(("5",point(-110,100.8)))
        self.assertIn("零差相差",c.report(marks))


if __name__ == "__main__":
    unittest.main()
