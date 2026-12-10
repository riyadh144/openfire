"""Controller: the driver for the RnR ECO Motion 2.0 board.

Two background threads:
  reader    reads status reports and keeps .status current
  streamer  owns timing: sends queued 5 ms segments no more than lead_s ahead of the board,
            sends the keep-alive poll every 30 ms, and watches for faults

Flow control: the board's buffer depth is not decoded yet, so we never let the board's backlog
exceed lead_s (default 200 ms = 40 segments). _busy_until is the time the board will finish the
last segment we sent; it restarts from 'now' whenever the queue ran dry.

Safety: any fault (status reports stop during motion, the board drops to E-stop by itself, USB error)
sends E-stop and blocks motion until enable() is called again. close() always sends E-stop.
"""

import threading
import time
from collections import deque

from . import protocol as P
from .motion import linear_segments
from .transport import open_device

DEFAULT_ACCEL_IPS2 = 10.0
MAX_FEED_IPM = 300.0


class ControllerError(RuntimeError):
    pass


class Controller:
    POLL_S = 0.030
    STATUS_TIMEOUT_S = 0.5

    def __init__(self, device=None, backend="auto", lead_s=0.2, steps_per_inch=P.STEPS_PER_INCH,
                 soft_limits=None, packet_log=None):
        """soft_limits: optional {"x": (min_in, max_in), ...} in board coordinates.
        packet_log: optional callable, gets every OUT packet (bytes) after it is sent."""
        self.dev = device
        self.backend = backend
        self.lead_s = lead_s
        self.steps_per_inch = steps_per_inch
        self.soft_limits = soft_limits or {}
        self.packet_log = packet_log

        self._io = threading.RLock()       # serialises every OUT packet and queue/enable changes
        self._seq = 0
        self._outputs = 0
        self._queue = deque()              # (jog, x, y, z, a)
        self._busy_until = 0.0
        self._enabled = False              # we think the board is enabled (drives poll type)
        self._enable_confirmed = False     # board confirmed it; a later E-stop state is a fault
        self._cmd_pos = {ax: 0 for ax in P.AXES}   # position at the end of everything queued

        self._cond = threading.Condition()
        self.status = None
        self.status_count = 0
        self._listeners = []
        self.fault = None
        self._running = False
        self._threads = []

    # ------------------------------------------------------------------ lifecycle
    def connect(self, timeout=2.0):
        if self.dev is None:
            self.dev = open_device(self.backend)
        self._running = True
        self._start(self._reader, "rnr-reader")
        self._send(P.config())                       # Mach3 sends this once at connect
        self._start(self._streamer, "rnr-streamer")
        if not self._wait(lambda s: s is not None, timeout):
            self.close()
            raise ControllerError("no status reports from the controller")
        return self

    def close(self):
        if self.dev is None:
            return
        self.estop()
        time.sleep(0.1)                              # let a poll go out after the E-stop
        self._running = False
        for t in self._threads:
            t.join(1.0)
        try:
            self.dev.close()
        except Exception:
            pass
        self.dev = None

    def __enter__(self):
        return self.connect() if not self._running else self

    def __exit__(self, *exc):
        self.close()

    def add_listener(self, fn):
        """fn(status) is called from the reader thread for every status report. Keep it quick."""
        self._listeners.append(fn)

    # ------------------------------------------------------------------ state
    @property
    def enabled(self):
        return self._enabled

    @property
    def queue_depth(self):
        """Segments waiting on the PC side (not yet sent)."""
        return len(self._queue)

    @property
    def motion_active(self):
        s = self.status
        return bool(self._queue) or time.monotonic() < self._busy_until or bool(s and s.state in P.MOTION_STATES)

    @property
    def commanded_position(self):
        """Steps per axis at the end of everything queued so far."""
        return dict(self._cmd_pos)

    # ------------------------------------------------------------------ commands
    def estop(self):
        """Never raises. Drops our queue and the board's buffer, torch off. Returns the E-stop packet seq."""
        seq = None
        with self._io:
            self._enabled = self._enable_confirmed = False
            self._queue.clear()
            self._busy_until = 0.0
            self._outputs = 0
            if self.dev is not None:
                try:
                    seq = self._send(P.control(P.ESTOP))
                except Exception:
                    pass
        with self._cond:
            self._cond.notify_all()
        return seq

    def enable(self, position="keep", timeout=2.0):
        """Mach3's RESET sequence: 02 07, 02 02, 03 09 (position), 03 0f.

        position: "keep" (default) restores the position the board reports now, so coordinates survive
        an E-stop; "zero" sets 0; or a dict of steps per axis."""
        s = self.status
        if s is None:
            raise ControllerError("not connected")
        if position == "keep":
            pos = {ax: s.pos[ax] for ax in ("x", "y", "z")}
            if s.pos["a"]:
                pos["a"] = s.pos["a"]
        elif position == "zero":
            pos = {}
        else:
            pos = {ax: int(v) for ax, v in position.items()}
            bad = set(pos) - set(P.AXES)
            if bad:
                raise ValueError(f"unknown axes {bad}")
        self.fault = None
        with self._io:
            self._queue.clear()
            self._busy_until = 0.0
            self._outputs = 0                      # an enable never inherits a torch-on
            self._send(P.control(P.ENABLE_A))
            self._send(P.control(P.ENABLE_B))
            self._send(P.init(pos))
            seq = self._send(P.config())
            self._enabled = True
        ok = self._wait(lambda st: st is not None and P.seq_reached(st.echo_seq, seq) and st.state == P.ST_IDLE,
                        timeout)
        if not ok:
            self.estop()
            raise ControllerError(f"controller did not enable. Last status: {self.status}")
        s = self.status
        wrong = {ax: (v, s.pos[ax]) for ax, v in pos.items() if s.pos[ax] != v}
        if wrong:
            self.estop()
            raise ControllerError(f"position not set as requested (sent, reported): {wrong}")
        with self._io:
            self._cmd_pos = dict(s.pos)
            self._enable_confirmed = True
        return s

    def stop(self, timeout=2.0):
        """Abort all motion now and stay enabled at wherever the board stopped.

        Uses only confirmed behaviour: E-stop (drops the board's buffer, abrupt stop) then enable at the
        reported position. Not a feed hold: there is no deceleration."""
        seq = self.estop()
        if seq is not None:
            self._wait(lambda st: st is not None and P.seq_reached(st.echo_seq, seq) and st.state == P.ST_ESTOP,
                       timeout)
        return self.enable("keep", timeout)

    @property
    def torch_commanded(self):
        return bool(self._outputs & P.TORCH_BIT)

    def torch(self, on, confirm_timeout=1.0, allowed=None):
        """Switch the torch relay output. Returns True once the board's echo confirms it.

        allowed: for torch ON, a callable checked under the I/O lock (so a concurrent stop can't be
        overtaken): if it returns False the torch stays off and ControllerError is raised."""
        t0 = time.monotonic()
        with self._io:
            if on:
                self._require_enabled()
                if allowed is not None and not allowed():
                    raise ControllerError("torch on refused: the program was stopped")
            self._outputs = (self._outputs | P.TORCH_BIT) if on else (self._outputs & ~P.TORCH_BIT)
        if not confirm_timeout:
            return None
        return self._wait(lambda st: st is not None and st.t > t0 and st.torch == bool(on), confirm_timeout)

    def queue_segments(self, segments, jog=False):
        """Queue raw 5 ms segments: iterables of steps in (x, y, z, a) order."""
        items = []
        for seg in segments:
            seg = tuple(int(v) for v in seg) + (0,) * (4 - len(seg))
            if len(seg) != 4 or any(abs(v) > P.MAX_STEPS_PER_SEGMENT for v in seg):
                raise ValueError(f"bad segment {seg} (max {P.MAX_STEPS_PER_SEGMENT} steps per axis)")
            items.append((jog,) + seg)
        with self._io:
            self._require_enabled()
            self._queue.extend(items)
            for it in items:
                for ax, n in zip(P.AXES, it[1:]):
                    self._cmd_pos[ax] += n
        return len(items)

    def move_to(self, feed_ipm, accel_ips2=DEFAULT_ACCEL_IPS2, **target_in):
        """Queue a straight move to absolute board coordinates in inches, e.g. move_to(20, x=1.0, y=0.5)."""
        target = dict(self._cmd_pos)
        for ax, v in target_in.items():
            if ax not in P.AXES:
                raise ValueError(f"unknown axis {ax}")
            target[ax] = round(v * self.steps_per_inch)
        return self._move_steps(target, feed_ipm, accel_ips2)

    def move_rel(self, feed_ipm, accel_ips2=DEFAULT_ACCEL_IPS2, **delta_in):
        """Queue a straight relative move in inches, e.g. move_rel(20, x=0.25)."""
        target = dict(self._cmd_pos)
        for ax, v in delta_in.items():
            if ax not in P.AXES:
                raise ValueError(f"unknown axis {ax}")
            target[ax] += round(v * self.steps_per_inch)
        return self._move_steps(target, feed_ipm, accel_ips2)

    def wait_idle(self, timeout=None):
        """Block until everything queued has run and the board reports idle."""
        def done(st):
            if self.fault or not self._enabled:
                return True
            return (not self._queue and time.monotonic() > self._busy_until and st is not None
                    and st.t > self._busy_until and st.state == P.ST_IDLE)
        ok = self._wait(done, timeout)
        if self.fault:
            raise ControllerError(self.fault)
        if not self._enabled:
            raise ControllerError("stopped (E-stop) while waiting for motion to finish")
        if not ok:
            raise ControllerError("timed out waiting for motion to finish")
        return self.status

    def wait_status(self, cond=None, timeout=1.0):
        """Wait for a fresh status report (optionally one where cond(status) is true)."""
        t0 = time.monotonic()
        return self._wait(lambda st: st is not None and st.t > t0 and (cond is None or cond(st)), timeout)

    # ------------------------------------------------------------------ internals
    def _move_steps(self, target, feed_ipm, accel_ips2):
        if not 0 < feed_ipm <= MAX_FEED_IPM:
            raise ValueError(f"feed must be in (0, {MAX_FEED_IPM}] ipm")
        if accel_ips2 <= 0:
            raise ValueError("accel must be positive")
        for ax, (lo, hi) in self.soft_limits.items():
            v = target[ax] / self.steps_per_inch
            if not lo <= v <= hi:
                raise ControllerError(f"soft limit: {ax.upper()}={v:.4f} in is outside [{lo}, {hi}]")
        delta = {ax: target[ax] - self._cmd_pos[ax] for ax in P.AXES}
        spi = self.steps_per_inch
        segs = linear_segments(delta, feed_ipm * spi / 60.0, accel_ips2 * spi)
        return self.queue_segments(segs)

    def _require_enabled(self):
        if self.fault:
            raise ControllerError(f"fault: {self.fault} (call enable() to clear)")
        if not self._enabled:
            raise ControllerError("controller is not enabled")

    def _start(self, fn, name):
        t = threading.Thread(target=fn, name=name, daemon=True)
        t.start()
        self._threads.append(t)

    def _send(self, buf):
        with self._io:
            self._seq = (self._seq + 1) & 0xFFFF
            P.stamp(buf, self._seq)
            data = bytes(buf)
            n = self.dev.write(data)
            seq = self._seq
        if n is not None and n < 0:
            raise OSError("HID write failed")
        if self.packet_log:
            self.packet_log(data)
        return seq

    def _wait(self, pred, timeout):
        end = None if timeout is None else time.monotonic() + timeout
        with self._cond:
            while not pred(self.status):
                left = 0.05 if end is None else min(0.05, end - time.monotonic())
                if left <= 0:
                    return pred(self.status)
                self._cond.wait(left)
        return True

    def _set_fault(self, msg):
        if self.fault is None:
            self.fault = msg
        self.estop()

    def _reader(self):
        while self._running:
            try:
                data = self.dev.read(100)
            except OSError as e:
                if self._running:
                    self._set_fault(f"device read failed: {e}")
                break
            if not data:
                continue
            s = P.Status.parse(data)
            if s is None:
                continue
            with self._cond:
                self.status = s
                self.status_count += 1
                self._cond.notify_all()
            for fn in list(self._listeners):
                try:
                    fn(s)
                except Exception:
                    pass

    def _streamer(self):
        last_poll = 0.0
        while self._running:
            now = time.monotonic()
            try:
                sent = 0
                while sent < 10:
                    with self._io:
                        if not (self._enabled and self._queue and self._busy_until - now < self.lead_s):
                            break
                        seg = self._queue.popleft()
                        self._send(P.segment(seg[1:], jog=seg[0]))
                        self._busy_until = max(self._busy_until, now) + P.SEGMENT_S
                    sent += 1
                if now - last_poll >= self.POLL_S:
                    last_poll = now
                    with self._io:
                        if not self._enabled:
                            self._send(P.control(P.POLL_ESTOP, self._outputs))
                            self._send(P.control(P.POLL_IDLE, self._outputs))
                        elif self.motion_active:
                            self._send(P.control(P.POLL_MOVING, self._outputs))
                        else:
                            self._send(P.control(P.POLL_IDLE, self._outputs))
                self._check_health(now)
            except OSError as e:
                if self._running:
                    self._set_fault(f"device write failed: {e}")
                time.sleep(0.05)
            time.sleep(0.001)

    def _check_health(self, now):
        s = self.status
        if s is None:
            return
        if self._enable_confirmed and s.state == P.ST_ESTOP:
            self._set_fault("the controller went to E-stop by itself")
        elif self._enabled and self.motion_active and now - s.t > self.STATUS_TIMEOUT_S:
            self._set_fault(f"no status report for {now - s.t:.2f} s during motion")
