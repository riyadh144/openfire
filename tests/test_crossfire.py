"""Driver tests against the simulated board. Run from the project folder:  python3 -m unittest -v"""

import struct
import time
import unittest

from crossfire import Controller, ControllerError, SimDevice
from crossfire import protocol as P
from crossfire.motion import linear_segments, trapezoid


class ProtocolTests(unittest.TestCase):
    def test_packets_match_capture(self):
        # bytes as Mach3 sent them (seq stamped to 1)
        b = P.control(P.POLL_ESTOP); P.stamp(b, 1)
        self.assertEqual(b.hex(" "), "02 0e 00 01 00 00 00 05 00")
        b = P.control(P.POLL_IDLE, P.TORCH_BIT); P.stamp(b, 0x1234)
        self.assertEqual(b.hex(" "), "02 03 00 34 12 08 00 00 00")
        b = P.config()
        self.assertEqual(len(b), 27)
        self.assertEqual(b[16:18], b"\x64\x05")
        b = P.init({"x": 129380, "y": 40072, "z": 1988, "a": 204})      # Mach3's packet after RESET
        self.assertEqual(b[5:22].hex(" "), "64 f9 01 00 88 9c 00 00 c4 07 00 00 cc 00 00 00 0f")
        b = P.segment((320, -32, 0, 0))
        self.assertEqual(struct.unpack_from("<ii", b, 9), (320, -32))

    def test_status_negative_zero_extended(self):
        raw = bytearray(49)
        raw[0], raw[1], raw[2] = 1, 1, 0x81
        raw[17:25] = bytes.fromhex("80fdffff00000000")        # what the board sent for Y = -640
        raw[9:17] = struct.pack("<q", -5)                      # sign-extended form also works
        s = P.Status.parse(raw)
        self.assertEqual(s.pos["y"], -640)
        self.assertEqual(s.pos["x"], -5)

    def test_seq_reached_wraps(self):
        self.assertTrue(P.seq_reached(5, 0xFFFE))
        self.assertFalse(P.seq_reached(0xFFFE, 5))


class MotionTests(unittest.TestCase):
    def test_trapezoid_ends_exactly(self):
        for dist in (1, 37, 3200, 12800 * 3):
            cum = trapezoid(dist, 4266.7, 128000)
            self.assertEqual(cum[-1], dist)
            self.assertTrue(all(b >= a for a, b in zip(cum, cum[1:])))

    def test_linear_segments_exact_and_bounded(self):
        for delta in ({"x": 3200}, {"x": -3200, "y": 1234}, {"y": -7}, {"x": 12800, "y": 12800}):
            segs = linear_segments(delta, 20 * 12800 / 60, 10 * 12800)
            for i, ax in enumerate(P.AXES):
                self.assertEqual(sum(s[i] for s in segs), delta.get(ax, 0))
            # 20 ipm = 4267 steps/s = 21.3 steps/segment along the path
            self.assertLessEqual(max(max(abs(v) for v in s) for s in segs), 23)

    def test_matches_rnr_test_profile(self):
        # rnr_test.py sent 157 segments for 0.25 in at 20 ipm on hardware (PASS)
        segs = linear_segments({"x": 3200}, 20 * 12800 / 60, 10 * 12800)
        self.assertEqual(len(segs), 157)


class ControllerTests(unittest.TestCase):
    def make(self, **sim_kw):
        self.sim = SimDevice(**sim_kw)
        self.c = Controller(device=self.sim).connect()
        self.addCleanup(self.c.close)
        return self.c

    def test_connect_sends_config_and_estop_polls(self):
        c = self.make()
        time.sleep(0.1)
        cmds = [(d[0], d[1]) for _, d in self.sim.packets]
        self.assertEqual(cmds[0], (3, P.CONFIG))
        self.assertIn((2, P.POLL_ESTOP), cmds)
        self.assertEqual(c.status.state, P.ST_ESTOP)

    def test_sequence_numbers_consecutive(self):
        c = self.make()
        c.enable()
        c.move_rel(60, x=0.05)
        c.wait_idle(3)
        seqs = [struct.unpack_from("<H", d, 3)[0] for _, d in self.sim.packets]
        self.assertEqual(seqs, list(range(1, len(seqs) + 1)))

    def test_enable_keeps_position(self):
        c = self.make(position={"x": 3200, "y": -640, "z": 7})
        s = c.enable()
        self.assertEqual((s.pos["x"], s.pos["y"], s.pos["z"]), (3200, -640, 7))
        self.assertEqual(c.commanded_position["y"], -640)

    def test_enable_zero(self):
        c = self.make(position={"x": 3200})
        self.assertEqual(c.enable("zero").pos["x"], 0)

    def test_move_requires_enable(self):
        c = self.make()
        with self.assertRaises(ControllerError):
            c.move_rel(20, x=0.1)

    def test_diagonal_move_exact(self):
        c = self.make(position={"x": 1000, "y": -2000})
        c.enable()
        c.move_rel(40, x=0.1, y=-0.05)
        s = c.wait_idle(5)
        self.assertEqual((s.pos["x"], s.pos["y"]), (1000 + 1280, -2000 - 640))

    def test_square_returns_to_start(self):
        c = self.make()
        c.enable()
        for m in ({"x": 0.1}, {"y": 0.1}, {"x": -0.1}, {"y": -0.1}):
            c.move_rel(60, **m)
        s = c.wait_idle(5)
        self.assertEqual((s.pos["x"], s.pos["y"]), (0, 0))
        self.assertEqual(self.sim.overflows, 0)

    def test_lead_stays_bounded(self):
        # board buffer of 50: a 200 ms lead (40 segments) must never overflow it
        c = self.make(buffer_limit=50)
        c.enable()
        c.move_rel(60, x=0.3)
        c.wait_idle(5)
        self.assertEqual(self.sim.overflows, 0)
        self.assertLessEqual(self.sim.max_fill, 45)
        self.assertEqual(c.status.pos["x"], round(0.3 * 12800))

    def test_estop_drops_buffer(self):
        c = self.make()
        c.enable()
        c.move_rel(60, x=1.0)
        time.sleep(0.2)
        c.estop()
        self.assertEqual(c.queue_depth, 0)
        self.assertTrue(c.wait_status(lambda s: s.state == P.ST_ESTOP))
        x = c.status.pos["x"]
        time.sleep(0.2)
        self.assertEqual(c.status.pos["x"], x)
        self.assertTrue(0 < x < 12800)
        with self.assertRaises(ControllerError):
            c.move_rel(20, x=0.1)

    def test_stop_keeps_enabled_and_position(self):
        c = self.make()
        c.enable()
        c.move_rel(60, x=1.0)
        time.sleep(0.2)
        s = c.stop()
        self.assertEqual(s.state, P.ST_IDLE)
        x = s.pos["x"]
        self.assertTrue(0 < x < 12800)
        self.assertEqual(c.commanded_position["x"], x)
        c.move_rel(60, x=0.05)                    # moves continue from where it stopped
        self.assertEqual(c.wait_idle(3).pos["x"], x + 640)

    def test_board_estop_is_a_fault(self):
        c = self.make()
        c.enable()
        c.move_rel(60, x=1.0)
        time.sleep(0.1)
        with self.sim._lock:                      # simulate the physical E-stop button
            self.sim.state = P.ST_ESTOP
            self.sim.buffer.clear()
        with self.assertRaises(ControllerError):
            c.wait_idle(3)
        self.assertIn("E-stop", c.fault)
        self.assertEqual(c.queue_depth, 0)
        c.enable()                                # enable clears the fault
        self.assertIsNone(c.fault)

    def test_lost_status_is_a_fault(self):
        c = self.make()
        c.enable()
        c.move_rel(60, x=1.0)
        time.sleep(0.1)
        self.sim.read = lambda timeout_ms: (time.sleep(timeout_ms / 1000), b"")[1]   # board goes silent
        with self.assertRaises(ControllerError):
            c.wait_idle(3)
        self.assertIn("no status", c.fault)

    def test_torch_confirmed_and_cleared_on_estop(self):
        c = self.make()
        c.enable()
        self.assertTrue(c.torch(True))
        c.estop()
        self.assertTrue(c.wait_status(lambda s: not s.torch))

    def test_soft_limits(self):
        c = self.make()
        c.soft_limits = {"x": (0, 0.5)}
        c.enable()
        with self.assertRaises(ControllerError):
            c.move_to(20, x=0.6)
        c.move_to(60, x=0.05)
        self.assertEqual(c.wait_idle(3).pos["x"], 640)


if __name__ == "__main__":
    unittest.main()
