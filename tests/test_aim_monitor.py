"""Offline tests. No connection to a robot or SSH server is required."""
import csv
import os
import shlex
import sys
import tempfile
import time
import unittest
from pathlib import Path
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import aim_stream
from chassis_plot import angle_spans
from chassis_scope_gui import AimMonitor, tk


HEADER = ",".join(aim_stream.FIELDS) + "\n"


def sample(t, world=1):
    mode = "B" if world else "A"
    return f"{t},{mode},drive,2,1,{int(world)},179,-179,1,2,2,-2.82,-2.92,.175,.178\n"


class DataTest(unittest.TestCase):
    def test_angle_wrap_and_gaps(self):
        angles = [178, 179, -179, -178, None, -177, -179, 179, 178]
        self.assertEqual(list(angle_spans(angles, [(0, 4), (5, 9)])),
                         [(0, 2), (2, 4), (5, 7), (7, 9)])

    def test_frames_and_bad_samples(self):
        with self.assertRaisesRegex(ValueError, "yaw_world_control"):
            aim_stream.Decoder(HEADER.replace("yaw_world_control", "bad"))
        decoder = aim_stream.Decoder(HEADER)
        a = decoder.parse(sample(0, 0))
        self.assertTrue(all(a["plot_" + k] is None for k in aim_stream.WORLD_ONLY))
        self.assertEqual(a["yaw_error_deg"], 2)
        self.assertIsNone(decoder.parse(sample(0)))
        self.assertIsNone(decoder.parse(sample("nan")))
        self.assertIsNone(decoder.parse(sample(.01)[:-10]))
        b = decoder.parse(sample(.01))
        self.assertEqual(b["plot_yaw_error_deg"], 2)
        self.assertAlmostEqual(b["pitch_error_deg"], .1)
        self.assertEqual(b["yaw_world_rate_deg_s"], 1)

    def test_ssh_destination(self):
        for bad in ("-oProxyCommand=invalid", "a b", "", "fish@host;other"):
            with self.assertRaises(ValueError):
                aim_stream.ssh_command(bad)
        args = aim_stream.ssh_command("fish@192.168.1.10")
        self.assertEqual(args[-2], "fish@192.168.1.10")
        self.assertEqual(shlex.split(args[-1])[:3], ["python3", "-u", "-c"])


class MonitorTest(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.home = Path(temp.name)
        self.root = tk.Tk()
        self.root.withdraw()
        self.addCleanup(self.root.destroy)
        self.monitor = AimMonitor(self.root, "192.168.1.10")
        self.addCleanup(self.monitor.close)
        self.root.update()

    def wait_for(self, condition):
        deadline = time.monotonic() + 4
        while time.monotonic() < deadline:
            self.root.update()
            if condition():
                return
            time.sleep(.01)
        self.fail(self.monitor.status["text"])

    def test_stream_pause_partial_and_restart(self):
        # Run the exact remote script as a local child with a fake home directory.
        source = shlex.split(aim_stream.ssh_command("fish@localhost")[-1])[-1]
        cmd = [sys.executable, "-B", "-u", "-c", source]
        m = self.monitor
        with patch.dict(os.environ, HOME=str(self.home), USERPROFILE=str(self.home)), \
                patch.object(aim_stream, "ssh_command", return_value=cmd):
            m.connect()
            self.wait_for(lambda: "生成日志" in m.message)
        proc = m.reader.process
        folder = self.home / "Desktop/agkd/gkd-control-simpal/build"
        folder.mkdir(parents=True)
        first = folder / "infantry_tunnel_robot_20270101_000000.csv"
        first.write_text(HEADER + sample(1) + sample(1.01)[:-3])
        self.wait_for(lambda: len(m.rows) == 1)
        self.assertFalse(m.last_rx)
        with first.open("a") as out:
            out.write(sample(1.01)[-3:])
        self.wait_for(lambda: len(m.rows) == 2)
        self.assertIn("实时接收", m.status["text"])
        m.pause()
        with first.open("a") as out:
            out.write(sample(1.02))
        self.wait_for(lambda: len(m.rows) == 3)
        self.assertEqual(m.visible()[-1]["t"], 1.01)
        self.wait_for(lambda: "停止更新" in m.status["text"])
        second = folder / "linux/x86_64/debug/build/infantry_tunnel_robot_20270101_000001.csv"
        second.parent.mkdir(parents=True)
        second.write_text(HEADER + sample(0, 0))
        self.wait_for(lambda: len(m.rows) == 1 and m.rows[0]["t"] == 0)
        self.assertFalse(m.last_rx)
        self.assertEqual(m.visible()[-1]["t"], 1.01)
        self.assertIn(first.name, m.filename["text"])
        m.pause()
        m.draw()
        self.assertIn(second.name, m.filename["text"])
        self.assertEqual(m.metrics["plot_yaw_error_deg"]["text"], "—")
        m.disconnect()
        proc.wait(timeout=2)

    def test_scrub_zoom_and_export(self):
        original = self.home / "original.csv"
        original.write_text(HEADER + "".join(sample(i/100, i >= 200) for i in range(1401)))
        m = self.monitor
        m.start(path=original)
        self.wait_for(lambda: m.reader is None)
        self.assertEqual(len(m.visible()), 1001)
        self.assertEqual(m.message, "本地回看")
        m.slider.set(6)
        m.plot.event_generate("<MouseWheel>", delta=120)
        m.draw()
        self.assertEqual(m.seconds.get(), 5)
        self.assertEqual(m.visible()[0]["t"], 1)
        self.assertEqual(m.visible()[-1]["t"], 6)
        self.assertEqual(m.metrics["pitch_error_deg"]["text"], "0.100°")
        target = self.home / "export.csv"
        with patch("chassis_scope_gui.filedialog.asksaveasfilename", return_value=str(target)):
            m.save()
        with target.open(encoding="utf-8-sig") as stream:
            saved = list(csv.DictReader(stream))
        self.assertEqual(len(saved), 501)
        self.assertAlmostEqual(float(saved[-1]["pitch_error_deg"]), .1)
        m.start(path=target)
        self.wait_for(lambda: m.reader is None)
        self.assertEqual(m.rows[-1]["t"], 6)
        self.assertEqual(len(m.rows), 501)


if __name__ == "__main__":
    unittest.main(verbosity=2)
