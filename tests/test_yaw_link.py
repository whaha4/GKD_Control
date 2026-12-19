"""Exercise the real socket worker without Tk, CAN, or a running NUC."""
import select
import socket
import sys
import time
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from chassis_scope import Protocol, REQUIRED
from yaw_link import YawLink


class LinkTest(unittest.TestCase):
    def start(self, detail=True, timeout=165):
        sock, self.peer = socket.socketpair()
        self.addCleanup(self.peer.close)
        sock.setblocking(False)
        self.peer.settimeout(1)
        wire = Protocol()
        wire.parse("CH " + ",".join(sorted(REQUIRED)) + ",ys_phase")
        self.link = YawLink(sock, wire, b"OK YF")
        self.addCleanup(self.link.close, "CLOSE")
        now = time.monotonic()
        self.link.begin("YFINE", dict(t=1, ys_stop_detail=int(detail)), now, now + timeout)
        self.assertEqual(self.peer.recv(128), b"YFINE 1.0000\n")
        self.peer.sendall(b"INE\n")

    def frame(self, stamp, phase=2):
        self.peer.sendall((f"D {stamp}" + " 0"*len(REQUIRED) + f" {phase}\n").encode())

    def test_duplicate_frame_cannot_renew(self):
        self.start()
        time.sleep(.065)
        self.frame(1.05, 1)
        self.assertEqual(self.peer.recv(128), b"YKEEP 1.0500\n")
        for _ in range(3):
            self.frame(1.05)
            time.sleep(.025)
        self.assertEqual(self.peer.recv(128), b"YSTOP RX\n")
        self.frame(1.4)
        self.assertFalse(select.select([self.peer], [], [], .09)[0])

    def test_waits_for_a_live_frame_after_a_gap(self):
        self.start()
        self.frame(1.001)
        # The 60 ms timer must not echo the last buffered frame.
        self.assertFalse(select.select([self.peer], [], [], .105)[0])
        self.frame(1.01)
        # This packet is new but still about 95 ms behind the live stream.
        self.assertFalse(select.select([self.peer], [], [], .012)[0])
        self.frame(1.117)
        self.assertEqual(self.peer.recv(128), b"YKEEP 1.1170\n")
        self.peer.sendall(b"OK YKEEP\n")
        self.frame(1.128, 4)
        self.assertFalse(select.select([self.peer], [], [], .05)[0])
        timing = self.link.take_event()[4]
        self.assertIn("tx_t=1.1170", timing)
        self.assertNotIn("pending_t=", timing)

    def test_rejected_keep_records_the_unanswered_stamp(self):
        self.start()
        time.sleep(.065)
        self.frame(1.065)
        self.assertEqual(self.peer.recv(128), b"YKEEP 1.0650\n")
        self.peer.sendall(b"ERR stale yaw telemetry\n")
        self.assertEqual(self.peer.recv(128), b"YSTOP REJECT\n")
        event = self.link.take_event()
        self.assertEqual(event[-2:], ("REJECT", "ERR stale yaw telemetry"))
        self.assertIn("pending_t=1.0650", event[4])

    def test_gui_stall_with_fresh_data(self):
        self.start()
        replies = b""
        end = time.monotonic() + 1
        i = 0
        while time.monotonic() < end and b"YSTOP" not in replies:
            i += 1
            self.frame(1 + i * .02)
            if select.select([self.peer], [], [], .02)[0]:
                replies += self.peer.recv(256)
        self.assertGreaterEqual(replies.count(b"YKEEP "), 2)
        self.assertTrue(replies.endswith(b"YSTOP UI\n"), replies)

    def test_lock_reason_survives_disconnect_before_draw(self):
        self.start()
        self.peer.sendall(("CH " + ",".join(sorted(REQUIRED)) + ",ys_phase,lock_count\n"
                           "LOCK 7 底盘反馈超时\nD 1.05" + " 0"*len(REQUIRED) + " 4 7\n").encode())
        self.peer.shutdown(socket.SHUT_WR)
        self.assertTrue(self.link.closed.wait(1))
        self.assertEqual(self.link.take_event()[-2:], ("LOCK", "底盘反馈超时"))
        self.assertIsNone(self.link.take_event())

    def test_emergency_stops_heartbeats(self):
        self.start()
        self.frame(1.01)
        self.link.send("ESTOP")
        self.assertEqual(self.peer.recv(128), b"ESTOP\n")
        self.frame(1.02)
        self.assertFalse(select.select([self.peer], [], [], .18)[0])

    def test_completed(self):
        self.start()
        self.frame(1.01, 3)
        self.assertFalse(select.select([self.peer], [], [], .18)[0])
        self.assertFalse(self.link.active)
        self.assertFalse(self.link.reason)

    def test_bad_data(self):
        self.start()
        self.peer.sendall(b"D 1.12 nan\n")
        self.assertEqual(self.peer.recv(128), b"YSTOP DATA\n")
        self.assertTrue(self.link.closed.wait(1))
        with self.assertRaises(OSError):
            list(self.link.drain())

    def test_peer_disconnected(self):
        self.start()
        self.peer.close()
        self.assertTrue(self.link.closed.wait(1))
        self.assertFalse(self.link.active)
        self.assertTrue(self.link.error)

    def test_stop_tag(self):
        self.start()
        self.link.send("YSTOP REPORT")
        self.assertEqual(self.peer.recv(128), b"YSTOP REPORT\n")
        self.assertFalse(self.link.active)

    def test_legacy_stop(self):
        self.start(detail=False)
        self.link.send("YSTOP ESC")
        self.assertEqual(self.peer.recv(128), b"YSTOP\n")
        self.assertEqual(self.link.reason, "ESC")

    def test_close(self):
        self.start()
        self.link.close("CLOSE")
        self.assertEqual(self.peer.recv(128), b"YSTOP CLOSE\n")
        self.assertFalse(self.link.thread.is_alive())

    def test_deadline(self):
        self.start(timeout=.03)
        self.assertEqual(self.peer.recv(128), b"YSTOP LIMIT\n")


if __name__ == "__main__":
    unittest.main()
