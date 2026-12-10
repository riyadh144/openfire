"""Parser, planner and program-runner tests (simulated board). Run:  python3 -m unittest -v"""

import math
import time
import unittest

from crossfire import Controller, SimDevice
from crossfire import protocol as P
from crossfire.gcode import Arc, Dwell, GCodeError, Line, Pause, Torch, from_line, parse
from crossfire.planner import MachineConfig, Run, RunSampler, plan, simulate
from crossfire.runner import ProgramRunner, RunnerError

SPI = 12800
SQUARE = "G20 G90\nG0 X0 Y0\nM3\nG1 X1 Y0 F40\nG1 X1 Y1\nG1 X0 Y1\nG1 X0 Y0\nM5\nM30\n"


def example(name):
    with open(f"examples/{name}") as f:
        return f.read()


def close(a, b, tol=1e-9):
    return all(abs(x - y) < tol for x, y in zip(a, b))


class ParserTests(unittest.TestCase):
    def test_square(self):
        p = parse(SQUARE)
        kinds = [type(o).__name__ for o in p.ops]
        self.assertEqual(kinds, ["Torch", "Line", "Line", "Line", "Line", "Torch"])   # G0 X0 Y0 from 0,0 dropped
        self.assertEqual(p.ops[1].feed, 40)
        self.assertEqual(p.warnings, [])

    def test_metric_relative_and_modal(self):
        p = parse("G21 G91\nG1 X25.4 F254\nY25.4\nG90 X0 Y0\nM30")
        ends = [o.end for o in p.ops if isinstance(o, Line)]
        self.assertTrue(close(ends[0], (1, 0)) and close(ends[1], (1, 1)) and close(ends[2], (0, 0)))
        self.assertAlmostEqual(p.ops[0].feed, 10.0)

    def test_start_position(self):
        p = parse("G91\nG1 X1 F10\nM30", start=(2, 3))
        self.assertEqual(p.ops[0].start, (2, 3))
        self.assertEqual(p.ops[0].end, (3, 3))

    def test_arcs_ij_r_and_full_circle(self):
        p = parse("G20 G90\nG0 X1 Y0\nG3 X0 Y1 R1 F10\nG2 X1 Y0 I0 J-1\nG2 X1 Y0 I-1 J0\nM30")
        a1, a2, full = [o for o in p.ops if isinstance(o, Arc)]
        self.assertTrue(close(a1.center, (0, 0)) and not a1.cw)
        self.assertAlmostEqual(a1.sweep, math.pi / 2)
        self.assertTrue(close(a2.center, (0, 0)) and a2.cw)
        self.assertAlmostEqual(a2.sweep, -math.pi / 2)
        self.assertAlmostEqual(full.sweep, -2 * math.pi)
        self.assertAlmostEqual(full.length, 2 * math.pi)

    def test_negative_r_takes_long_way(self):
        a = [o for o in parse("G0 X1 Y0\nG3 X0 Y1 R-1 F10\nM30").ops if isinstance(o, Arc)][0]
        self.assertTrue(close(a.center, (1, 1)))
        self.assertAlmostEqual(a.sweep, 1.5 * math.pi)

    def test_bounds_include_arc_extremes(self):
        p = parse("G0 X1 Y0.5\nG2 X1 Y0.5 I-0.5 J0 F40\nM30")
        self.assertTrue(close(p.bounds(), (0, 0, 1, 1)))

    def test_torch_dwell_pause_and_end(self):
        p = parse("G1 X1 F10\nM3\nG4 P0.5\nM0\nM5\nM30\nG1 X5")
        self.assertEqual([type(o) for o in p.ops], [Line, Torch, Dwell, Pause, Torch])
        self.assertEqual(p.ops[2].seconds, 0.5)
        self.assertEqual(parse("G4 P500\nM30", dwell_ms=True).ops[0].seconds, 0.5)

    def test_m30_turns_torch_off(self):
        p = parse("M3\nG1 X1 F10\nM30")
        self.assertEqual(p.ops[-1], Torch(False, 3))

    def test_comments_and_line_numbers(self):
        p = parse("%\nN10 G0 X1 (move (nested) here) ; trailing\n/G0 X9\nO100\nM30\n%")
        self.assertEqual(p.ops[0].end, (1, 0))

    def test_g92(self):
        p = parse("G0 X2 Y2\nG92 X0 Y0\nG1 X1 F10\nM30")
        self.assertEqual(p.ops[1].start, (0, 0))
        self.assertEqual(p.ops[1].end, (1, 0))

    def test_warnings(self):
        p = parse("G0 Z0.5\nG28\nM8\nG1 X1 Y1 Z-0.1 F10 H1\nM30")
        text = " ".join(p.warnings)
        for word in ("Z words", "G28", "M8", "H words"):
            self.assertIn(word, text)

    def test_errors(self):
        for bad in ("G1 X1", "G18", "G2 X1 Y0 I0.3 J0 F10", "G1 X1 X2 F10", "G1 X1 F10 @", "G33 X1",
                    "G2 X2 Y0 R0.5 F10", "X1"):
            with self.assertRaises(GCodeError, msg=bad):
                parse(bad)


class PlannerTests(unittest.TestCase):
    cfg = MachineConfig()

    def run_segments(self, run, **kw):
        s = RunSampler(run, self.cfg)
        for k, v in kw.items():
            setattr(s, k, v)
        out = []
        while (seg := s.next()) is not None:
            out.append(seg)
        return out, s

    def check_limits(self, segs, vmax_ipm):
        a_steps = self.cfg.accel_ips2 * SPI * P.SEGMENT_S ** 2      # 3.2 steps/segment^2 at 10 in/s^2
        speeds = [math.hypot(*s) for s in segs]
        self.assertLessEqual(max(speeds), vmax_ipm / 60 * SPI * P.SEGMENT_S + 2)
        for i in range(1, len(segs)):
            # speed changes at most by the acceleration (+ rounding of the two step counts)
            self.assertLessEqual(abs(speeds[i] - speeds[i - 1]), a_steps + 3)
            # each axis may also jump once at a corner: the direction change at junction speed.
            # With grbl's junction formula that change is at most sqrt(8 * accel * deviation)
            # (0.28 in/s = 18 steps/segment at 10 in/s^2 and 0.001 in)
            corner = math.sqrt(8 * self.cfg.accel_ips2 * self.cfg.junction_deviation_in) * SPI * P.SEGMENT_S
            for ax in (0, 1):
                self.assertLessEqual(abs(segs[i][ax] - segs[i - 1][ax]), corner + a_steps + 3)
        self.assertLessEqual(max(abs(v) for s in segs for v in s), P.MAX_STEPS_PER_SEGMENT)

    def test_runs_end_exactly(self):
        for src in (SQUARE, example("circle_1in.nc"), example("bracket_mm.nc")):
            pos = (0, 0)
            for it in plan(parse(src), self.cfg):
                if isinstance(it, Run):
                    segs, _ = self.run_segments(it)
                    start = (round(it.start[0] * SPI), round(it.start[1] * SPI))
                    self.assertEqual(start, pos)
                    pos = (pos[0] + sum(s[0] for s in segs), pos[1] + sum(s[1] for s in segs))
                    self.assertEqual(pos, (round(it.end[0] * SPI), round(it.end[1] * SPI)))
                    self.check_limits(segs, 200)

    def test_corners_slow_down_but_straight_joins_do_not(self):
        run = plan(parse(SQUARE))[1]
        self.assertTrue(all(v < 0.2 for v in run.v_end[:-1]))       # 90 degree corners: ~9 ipm
        run = plan(parse("G1 X1 F40\nG1 X2\nM30"))[0]
        self.assertAlmostEqual(run.v_end[0] * 60, 40)

    def test_arc_speed_limited_by_radius(self):
        run = plan(parse("G0 X0.05 Y0\nG2 X0.05 Y0 I-0.05 J0 F200\nM30"))[0]
        self.assertAlmostEqual(run.moves[1].vmax, math.sqrt(10 * 0.05))
        segs, _ = self.run_segments(run)
        self.check_limits(segs, 200)

    def test_arc_points_on_circle(self):
        run = plan(parse("G0 X1 Y0.5\nM3\nG2 X1 Y0.5 I-0.5 J0 F40\nM30"))[2]
        s = RunSampler(run, self.cfg)
        x, y = round(1 * SPI), round(0.5 * SPI)
        while (seg := s.next()) is not None:
            x, y = x + seg[0], y + seg[1]
            self.assertAlmostEqual(math.hypot(x / SPI - 0.5, y / SPI - 0.5), 0.5, delta=1.5 / SPI)

    def test_square_time(self):
        _, t = simulate(plan(parse(SQUARE)))
        self.assertTrue(6.0 < t < 6.6, t)                           # 4 in at 40 ipm = 6 s plus corners

    def test_hold_stops_on_path_and_resumes_exactly(self):
        run = plan(parse("G1 X2 F60\nG1 Y1\nM30"))[0]
        s = RunSampler(run, self.cfg)
        segs = [s.next() for _ in range(100)]
        s.hold = True
        while (seg := s.next()) is not None:
            segs.append(seg)
        self.assertTrue(s.held and not s.done)
        stopped_at = s.position
        self.assertTrue(0 < stopped_at[0] < 2 and stopped_at[1] == 0)
        s.hold = False
        while (seg := s.next()) is not None:
            segs.append(seg)
        self.assertTrue(s.done)
        self.assertEqual((sum(g[0] for g in segs), sum(g[1] for g in segs)), (2 * SPI, SPI))
        self.check_limits(segs, 60)

    def test_override_slows_feed(self):
        run = plan(parse("G1 X2 F60\nM30"))[0]
        full, _ = self.run_segments(run)
        half, _ = self.run_segments(run, override=0.5)
        self.assertGreater(len(half), 1.8 * len(full))


class TorchWatchSim(SimDevice):
    """Records any torch change while the board still has motion to run."""

    def __init__(self, **kw):
        super().__init__(**kw)
        self.torch_while_moving = 0
        self.torch_changes = []

    def _handle(self, d, now):
        before = self.outputs
        super()._handle(d, now)
        if self.outputs != before:
            self.torch_changes.append((now, self.outputs))
            if self.buffer or now < self.busy_until:
                self.torch_while_moving += 1


class RunnerTests(unittest.TestCase):
    def setUp(self):
        self.sim = TorchWatchSim(position={"x": 6400, "y": -1280})
        self.c = Controller(device=self.sim).connect()
        self.addCleanup(self.c.close)
        self.c.enable()
        self.origin = (0.5, -0.1)                                   # program zero = current position

    def runner(self, src, **kw):
        return ProgramRunner(self.c, parse(src), origin=self.origin, **kw)

    def test_square_program(self):
        events = []
        r = self.runner(SQUARE, pierce_delay_s=0.1, on_event=lambda k, i: events.append((k, i))).start()
        self.assertEqual(r.wait(15), "done")
        s = self.c.status
        self.assertEqual((s.pos["x"], s.pos["y"]), (6400, -1280))
        self.assertFalse(s.torch)
        self.assertEqual(self.sim.torch_while_moving, 0)
        self.assertEqual([i for k, i in events if k == "torch"], [True, False])
        self.assertEqual(self.sim.overflows, 0)

    def test_bracket_metric_program_with_dwells(self):
        r = self.runner(example("bracket_mm.nc")).start()
        self.assertEqual(r.wait(30), "done")
        self.assertEqual(self.c.status.pos["x"], 6400)
        self.assertEqual(self.sim.torch_while_moving, 0)
        self.assertEqual(len(self.sim.torch_changes), 4)

    def test_feed_hold_torch_off_and_resume(self):
        r = self.runner("M3\nG1 X1 F60\nM5\nM30").start()
        time.sleep(0.6)
        r.hold()
        deadline = time.time() + 3
        while r.state != "held" and time.time() < deadline:
            time.sleep(0.02)
        self.assertEqual(r.state, "held")
        x_held = self.c.status.pos["x"]
        self.assertTrue(6400 < x_held < 6400 + 12800)
        self.assertFalse(self.c.status.torch)                       # torch off while held
        time.sleep(0.3)
        self.assertEqual(self.c.status.pos["x"], x_held)            # really stopped
        r.resume()
        self.assertEqual(r.wait(10), "done")
        self.assertEqual(self.c.status.pos["x"], 6400 + 12800)
        self.assertEqual(self.sim.torch_while_moving, 0)
        self.assertEqual([o for _, o in self.sim.torch_changes], [8, 0, 8, 0])

    def test_abort_stops_and_stays_enabled(self):
        r = self.runner("M3\nG1 X1 F60\nM5\nM30").start()
        time.sleep(0.5)
        r.abort()
        self.assertEqual(r.state, "aborted")
        s = self.c.status
        self.assertTrue(self.c.enabled)
        self.assertFalse(s.torch)
        self.assertTrue(6400 < self.c.commanded_position["x"] < 6400 + 12800)

    def test_pause_m0(self):
        r = self.runner("G1 X0.1 F60\nM0\nG1 X0 F60\nM30").start()
        deadline = time.time() + 3
        while r.state != "paused" and time.time() < deadline:
            time.sleep(0.02)
        self.assertEqual(r.state, "paused")
        self.assertEqual(self.c.status.pos["x"], 6400 + 1280)
        r.resume()
        self.assertEqual(r.wait(5), "done")
        self.assertEqual(self.c.status.pos["x"], 6400)

    def test_preflight(self):
        self.c.soft_limits = {"x": (0, 1.0)}
        with self.assertRaises(RunnerError):
            self.runner("G1 X0.6 F10\nM30").start()                # 0.5 + 0.6 > 1.0
        self.c.soft_limits = {}
        with self.assertRaises(RunnerError):                        # program parsed from the wrong start
            ProgramRunner(self.c, parse("G1 X1 F10\nM30", start=(3, 3)), origin=self.origin).start()

    def test_board_estop_mid_program_is_error(self):
        r = self.runner("M3\nG1 X1 F60\nM5\nM30").start()
        time.sleep(0.5)
        with self.sim._lock:
            self.sim.state = P.ST_ESTOP
            self.sim.buffer.clear()
        with self.assertRaises(RunnerError):
            r.wait(5)
        self.assertEqual(r.state, "error")
        self.assertFalse(self.c.enabled)


TWO_PARTS = """G20 G90
G0 X1 Y1
M3
G1 X2 Y1 F50
G1 X2 Y2
G1 X1 Y2
G1 X1 Y1
M5
G0 X4 Y1
M3
G1 X5 Y1
G1 X5 Y2
M5
M30
"""


class FromLineTests(unittest.TestCase):
    def setUp(self):
        self.prog = parse(TWO_PARTS)

    def test_mid_contour_backs_up_to_its_pierce(self):
        p, info = from_line(self.prog, 12, start=(0.5, 0.5))          # G1 X5 Y2, second contour
        self.assertTrue(info["snapped_to_pierce"])
        self.assertEqual(info["start_line"], 10)                       # its M3
        self.assertEqual(p.ops[0], Line(start=(0.5, 0.5), end=(4.0, 1.0), feed=None, line=10))
        self.assertEqual(p.ops[1], Torch(on=True, line=10))
        self.assertFalse(any(isinstance(o, Line) and o.end == (2.0, 1.0) for o in p.ops))   # first part skipped

    def test_exact_start_lights_torch_on_the_spot(self):
        p, info = from_line(self.prog, 12, start=(0.5, 0.5), snap_to_pierce=False)
        self.assertFalse(info["snapped_to_pierce"])
        self.assertTrue(info["pierce_on_the_spot"])
        self.assertEqual(p.ops[0].end, (5.0, 1.0))                     # where line 12 begins
        self.assertIsInstance(p.ops[1], Torch)
        self.assertEqual(p.ops[2].line, 12)

    def test_start_on_a_rapid_keeps_torch_off(self):
        p, info = from_line(self.prog, 9, start=(0, 0))                # the G0 between the parts
        self.assertFalse(info["pierce_on_the_spot"])
        self.assertFalse(any(isinstance(o, Torch) and o.line < 10 for o in p.ops))
        self.assertEqual(sum(1 for o in p.ops if isinstance(o, Torch) and o.on), 1)

    def test_past_the_end_is_an_error(self):
        with self.assertRaises(GCodeError):
            from_line(self.prog, 99, start=(0, 0))

    def test_runs_on_the_simulator(self):
        sim = SimDevice(position={"x": 0, "y": 0})
        c = Controller(device=sim).connect()
        self.addCleanup(c.close)
        c.enable()
        prog, _ = from_line(parse(TWO_PARTS, start=(0, 0)), 11, start=(0, 0))
        torch = []
        r = ProgramRunner(c, prog, origin=(0, 0), on_event=lambda k, i: torch.append(i) if k == "torch" else None).start()
        self.assertEqual(r.wait(20), "done")
        self.assertEqual(torch, [True, False])                         # one pierce: the second part
        self.assertEqual((c.status.pos["x"], c.status.pos["y"]), (5 * c.steps_per_inch, 2 * c.steps_per_inch))


if __name__ == "__main__":
    unittest.main()
