"""Local command-line client checks, using only in-memory telemetry."""
from contextlib import redirect_stdout
import io
from pathlib import Path
import sys
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import yaw_cascade


class LocalPositionTest(unittest.TestCase):
    header = "CH yc_enabled,yc_active,yc_ready,yc_phase,yaw_world_deg,yc_goal_deg\n"
    ready = "D 0.0500 1 1 1 5 179 179\n"

    def run_client(self, lines, kind="rel", angle=1):
        self.sock = Mock()
        self.sock.makefile.return_value = io.StringIO(self.header + lines)
        self.output = io.StringIO()
        with redirect_stdout(self.output):
            yaw_cascade.run(self.sock, kind, angle)

    def test_status_never_sends(self):
        self.run_client(self.ready, "status", None)
        self.sock.sendall.assert_not_called()
        self.assertIn("+179.00", self.output.getvalue())

    def test_one_command_only_after_rearm(self):
        for kind, angle in (("rel", 2), ("abs", -179)):
            with self.subTest(kind=kind):
                self.run_client("LOCK 1 earlier\n" + self.ready * 2 + "OK YGO\n"
                                "D .1 1 1 0 1 179 -179\nD .3 1 1 0 2 180 -179\n"
                                "D .6 1 1 0 3 -179 -179\n", kind, angle)
                self.sock.sendall.assert_called_once_with(
                    f"YGO {kind.upper()} {angle} 0.0500\n".encode())
                self.assertIn("已到位", self.output.getvalue())

    def test_denied_without_ready_telemetry(self):
        for line in ("D .1 0 0 0 0 0 0\n", "D .1 1 1 0 5 179 179\n", "D .1 1 1\n"):
            with self.assertRaises(RuntimeError):
                self.run_client(line)
            self.sock.sendall.assert_not_called()

    def test_cancel_trip_timeout_or_disconnect_never_reports_success(self):
        for line in ("ERR stale yaw telemetry\n", "OK YGO\nLOCK 2 trip\n",
                     "OK YGO\nD .1 1 1 0 5 179 179\n", "OK YGO\n"):
            with self.assertRaises(RuntimeError):
                self.run_client(self.ready + line)
            self.assertNotIn("已到位", self.output.getvalue())
        with patch.object(yaw_cascade.time, "monotonic", side_effect=[0, 4]):
            with self.assertRaisesRegex(RuntimeError, "超时"):
                self.run_client(self.ready)
            self.sock.sendall.assert_not_called()

    def test_keyboard_interrupt_requests_hold(self):
        with patch.object(sys, "argv", ["yaw_cascade.py", "rel", "1"]), \
             patch.object(yaw_cascade.socket, "create_connection") as connect, \
             patch.object(yaw_cascade, "run", side_effect=KeyboardInterrupt):
            with self.assertRaisesRegex(SystemExit, "已请求保持"):
                yaw_cascade.main()
            connect.return_value.__enter__.return_value.sendall.assert_called_once_with(b"YHOLD\n")


if __name__ == "__main__":
    unittest.main()
