"""Trajectory planner: G-code operations -> 5 ms step segments.

The board does no planning, so this is where acceleration, cornering and arcs happen.

1. plan(program) groups consecutive moves into Runs (everything between torch/dwell/pause operations;
   each Run starts and ends at rest) and keeps the other operations in between.
2. For each Run, a look-ahead pass computes the highest speed allowed at the end of every move:
   - corner speed from the angle between moves (junction deviation, as in grbl)
   - arc speed from centripetal acceleration (v^2 / r <= accel)
   - a backward pass so the machine can always brake in time for later corners and the Run's end.
3. RunSampler walks the path in 5 ms steps. Each step it accelerates towards the move's feed, never faster
   than it could still brake for the next speed limit. Positions are sampled exactly on the lines and arcs
   and rounded to absolute steps, so rounding never accumulates and every move ends exactly.

Because speed is decided step by step, feed hold (decelerate to a stop on the path, resume later)
and feed override are just changes to the target speed.
"""

import math
from dataclasses import dataclass

from .gcode import Arc, Line
from .protocol import SEGMENT_S, STEPS_PER_INCH


@dataclass
class MachineConfig:
    steps_per_inch: float = STEPS_PER_INCH
    accel_ips2: float = 10.0            # path acceleration, in/s^2 (10 is proven on hardware; Mach3's value unknown)
    rapid_ipm: float = 200.0            # G0 speed (Mach3 rapids peaked at 300 ipm)
    max_feed_ipm: float = 300.0
    junction_deviation_in: float = 0.001


class Move:
    """A Line or Arc with what the sampler needs: length, point at distance u, tangents, speed limit."""

    def __init__(self, op, cfg):
        self.op = op
        self.line = op.line
        self.rapid = op.feed is None
        feed = cfg.rapid_ipm if self.rapid else min(op.feed, cfg.max_feed_ipm)
        self.vmax = feed / 60.0
        if isinstance(op, Line):
            self.length = math.dist(op.start, op.end)
            dx, dy = op.end[0] - op.start[0], op.end[1] - op.start[1]
            self.t0 = self.t1 = (dx / self.length, dy / self.length)
            self.arc = False
        else:
            self.arc = True
            self.r = op.radius
            self.c = op.center
            self.a0 = math.atan2(op.start[1] - self.c[1], op.start[0] - self.c[0])
            self.sweep = op.sweep
            self.length = abs(self.sweep) * self.r
            self.vmax = min(self.vmax, math.sqrt(cfg.accel_ips2 * self.r))
            self.t0 = self._tangent(self.a0)
            self.t1 = self._tangent(self.a0 + self.sweep)

    def _tangent(self, a):
        s = 1 if self.sweep > 0 else -1
        return (-math.sin(a) * s, math.cos(a) * s)

    def point(self, u):
        if not self.arc:
            f = u / self.length
            (x0, y0), (x1, y1) = self.op.start, self.op.end
            return (x0 + (x1 - x0) * f, y0 + (y1 - y0) * f)
        if u >= self.length:
            return self.op.end
        a = self.a0 + self.sweep * (u / self.length)
        return (self.c[0] + self.r * math.cos(a), self.c[1] + self.r * math.sin(a))


@dataclass
class Run:
    moves: list
    v_end: list           # max speed (in/s) at the end of each move, after look-ahead; last is 0

    @property
    def start(self):
        return self.moves[0].op.start

    @property
    def end(self):
        return self.moves[-1].op.end


def junction_speed(t_in, t_out, cfg):
    cos_theta = -(t_in[0] * t_out[0] + t_in[1] * t_out[1])      # theta = angle between the two paths
    if cos_theta < -0.999999:                                   # straight on
        return math.inf
    if cos_theta > 0.999999:                                    # full reversal
        return 0.0
    sin_half = math.sqrt(0.5 * (1.0 - cos_theta))
    return math.sqrt(cfg.accel_ips2 * cfg.junction_deviation_in * sin_half / (1.0 - sin_half))


def make_run(ops, cfg):
    moves = [Move(op, cfg) for op in ops if (op.length if isinstance(op, Arc) else math.dist(op.start, op.end)) > 1e-9]
    if not moves:
        return None
    a = cfg.accel_ips2
    n = len(moves)
    v_end = [0.0] * n
    for k in range(n - 2, -1, -1):
        m, nxt = moves[k], moves[k + 1]
        v = min(m.vmax, nxt.vmax, junction_speed(m.t1, nxt.t0, cfg))
        v_end[k] = min(v, math.sqrt(v_end[k + 1] ** 2 + 2 * a * nxt.length))
    return Run(moves, v_end)


def plan(program, cfg=None):
    """Program -> list of Run and non-motion operations (Torch, Dwell, Pause), in order."""
    cfg = cfg or MachineConfig()
    out, pending = [], []
    for op in program.ops:
        if isinstance(op, (Line, Arc)):
            pending.append(op)
            continue
        if pending:
            run = make_run(pending, cfg)
            if run:
                out.append(run)
            pending = []
        out.append(op)
    if pending:
        run = make_run(pending, cfg)
        if run:
            out.append(run)
    return out


class RunSampler:
    """Walks one Run in 5 ms steps. Call next() for each segment; set .hold / .override at any time.

    next() returns (dx_steps, dy_steps) for the next segment, or None when the run is finished or the
    machine has come to a stop in a hold. origin: machine position (inches) of program zero.
    start_steps: absolute machine steps at the run's start (defaults to the exact start point)."""

    def __init__(self, run, cfg=None, origin=(0.0, 0.0)):
        self.run = run
        self.cfg = cfg or MachineConfig()
        self.origin = origin
        self.k = 0
        self.u = 0.0
        self.v = 0.0
        self.hold = False
        self.override = 1.0            # feed override, applied to cutting moves only
        self.done = False
        self.last = self._steps(run.start)

    @property
    def line(self):
        return self.run.moves[min(self.k, len(self.run.moves) - 1)].line

    @property
    def held(self):
        return self.hold and self.v == 0.0

    @property
    def position(self):
        return self.run.moves[self.k].point(self.u)

    def _steps(self, p):
        spi = self.cfg.steps_per_inch
        return (round((self.origin[0] + p[0]) * spi), round((self.origin[1] + p[1]) * spi))

    def next(self):
        if self.done:
            return None
        dt, a = SEGMENT_S, self.cfg.accel_ips2
        moves = self.run.moves
        m = moves[self.k]
        rem = m.length - self.u
        v = self.v
        # speed we may still have at the end of this move and still brake for everything after it
        v_brake = math.sqrt(self.run.v_end[self.k] ** 2 + 2 * a * max(rem - v * dt, 0.0))
        if self.hold:
            if v == 0.0:
                return None
            v_new = min(max(v - a * dt, 0.0), v_brake)
        else:
            cap = m.vmax if m.rapid else min(m.vmax * self.override, self.cfg.max_feed_ipm / 60.0)
            v_new = min(v + a * dt, max(v - a * dt, cap), v_brake)
            v_new = max(v_new, 0.5 * a * dt)          # always creep forward so the run can finish
        dist = 0.5 * (v + v_new) * dt
        self.v = v_new
        self.u += dist
        while self.u >= moves[self.k].length and self.k < len(moves) - 1:
            self.u -= moves[self.k].length
            self.k += 1
        if self.k == len(moves) - 1 and self.u >= moves[-1].length - 1e-12:
            self.u = moves[-1].length
            self.done = True
            self.v = 0.0
        cur = self._steps(self.run.end if self.done else self.position)
        seg = (cur[0] - self.last[0], cur[1] - self.last[1])
        self.last = cur
        return seg


def simulate(items, cfg=None, origin=(0.0, 0.0)):
    """Run every Run through the sampler offline. Returns (segments, seconds of motion)."""
    cfg = cfg or MachineConfig()
    segs = []
    for it in items:
        if isinstance(it, Run):
            s = RunSampler(it, cfg, origin)
            while True:
                seg = s.next()
                if seg is None:
                    break
                segs.append(seg)
    return segs, len(segs) * SEGMENT_S


class JogSampler:
    """Continuous jog as planned segments: accelerate along a direction until stop(), then brake.

    Uses ordinary 03 04 segments (proven on hardware) rather than the jog packets (02 0a / 03 05 / 02 10),
    which are decoded but untested. max_dist_in: soft-limit distance along the direction; the jog brakes
    so it stops before it."""

    def __init__(self, direction, speed_ipm, cfg=None, max_dist_in=math.inf):
        self.cfg = cfg or MachineConfig()
        n = math.hypot(*direction)
        if n == 0:
            raise ValueError("jog direction is zero")
        self.dir = (direction[0] / n, direction[1] / n)
        self.vmax = speed_ipm / 60.0
        self.max_dist = max(0.0, max_dist_in)
        self.s = 0.0
        self.v = 0.0
        self.stopping = False
        self.done = False
        self.last = (0, 0)

    def stop(self):
        self.stopping = True

    def next(self):
        if self.done:
            return None
        dt, a = SEGMENT_S, self.cfg.accel_ips2
        v = self.v
        v_brake = math.sqrt(2 * a * max(self.max_dist - self.s - v * dt, 0.0))
        target = 0.0 if self.stopping else self.vmax
        v_new = min(v + a * dt, max(v - a * dt, target), v_brake)
        if v_new < 1e-6:
            v_new = 0.0
        self.s = min(self.s + 0.5 * (v + v_new) * dt, self.max_dist)
        self.v = v_new
        if v_new == 0.0 and (self.stopping or self.max_dist - self.s < 1e-4 or v == 0.0):
            self.done = True
        spi = self.cfg.steps_per_inch
        # truncate toward the start so a jog never ends past a soft limit
        cur = (math.trunc(self.s * self.dir[0] * spi), math.trunc(self.s * self.dir[1] * spi))
        seg = (cur[0] - self.last[0], cur[1] - self.last[1])
        self.last = cur
        if self.done and seg == (0, 0):
            return None
        return seg
