"""Program execution: feeds planned runs to the Controller and handles the torch, dwells and pauses.

Plasma rules:
- The torch only switches while the machine is stopped: every run is waited out before an M3/M5.
- M3: torch on, wait for the controller's echo, then the pierce delay, then the next move.
  (No arc-OK input is mapped on this machine yet, so the pierce delay is time-based.)
- Feed hold decelerates on the path. With torch_off_on_hold (default) the torch goes off once stopped,
  and resume switches it back on with a fresh pierce delay before moving.
- abort(): abrupt stop (E-stop, then re-enable at the reported position), torch off.

The runner keeps only a few segments queued on the PC side, so hold and override take effect within
about the controller's lead (200 ms) plus ~100 ms.
"""

import threading
import time

from .controller import ControllerError
from .gcode import Dwell, Pause, Torch
from .planner import MachineConfig, Run, RunSampler, plan
from . import protocol as P
from .protocol import SEGMENT_S

PC_QUEUE_SEGMENTS = 20


class RunnerError(RuntimeError):
    pass


class ProgramRunner:
    def __init__(self, controller, program, origin=(0.0, 0.0), cfg=None, pierce_delay_s=0.0,
                 torch_off_on_hold=True, on_event=None):
        """origin: machine position (inches) of program zero. on_event(kind, info) is called from the runner
        thread for: state, line, torch, warning, done, error."""
        self.c = controller
        self.program = program
        self.origin = tuple(origin)
        self.cfg = cfg or MachineConfig(steps_per_inch=controller.steps_per_inch)
        self.items = plan(program, self.cfg)
        self.pierce_delay_s = pierce_delay_s
        self.torch_off_on_hold = torch_off_on_hold
        self.on_event = on_event
        self.state = "ready"
        self.line = 0
        self.error = None
        self._hold = threading.Event()
        self._resume = threading.Event()
        self._abort = threading.Event()
        self._override = 1.0
        self._sampler = None
        self._torch_on = False
        self._thread = None

    # ------------------------------------------------------------------ control (any thread)
    def start(self):
        self._preflight()
        self._thread = threading.Thread(target=self._run, name="program-runner", daemon=True)
        self._thread.start()
        return self

    def hold(self):
        self._resume.clear()
        self._hold.set()
        if self._sampler:
            self._sampler.hold = True

    def resume(self):
        self._hold.clear()
        self._resume.set()

    def abort(self):
        """Torch off and motion stopped FIRST, then wait for the runner thread. Torch-on is refused
        once _abort is set (checked under the controller's I/O lock), so the thread can't relight it."""
        self._abort.set()
        self._resume.set()
        was_enabled = self.c.enabled
        self.c.torch(False, confirm_timeout=0)
        seq = self.c.estop()                       # torch bit 0 + board buffer dropped, immediately
        if self._thread and self._thread is not threading.current_thread():
            self._thread.join(2.0)                 # it can't queue motion or relight while disabled
        self.c.torch(False, confirm_timeout=0)
        if was_enabled:
            try:                                   # stay enabled where the board stopped (as Controller.stop)
                if seq is not None:
                    self.c.wait_status(lambda st: P.seq_reached(st.echo_seq, seq) and st.state == P.ST_ESTOP, 2.0)
                self.c.enable("keep")
            except ControllerError:
                self.c.estop()
        self._set_state("aborted")

    def cancel(self):
        """Stop the runner thread without touching the controller (the caller already E-stopped)."""
        self._abort.set()
        self._resume.set()
        self.c.torch(False, confirm_timeout=0)
        if self._thread and self._thread is not threading.current_thread():
            self._thread.join(2.0)
        self._set_state("aborted")

    def set_override(self, factor):
        self._override = max(0.1, min(1.5, float(factor)))
        if self._sampler:
            self._sampler.override = self._override

    def wait(self, timeout=None):
        if self._thread:
            self._thread.join(timeout)
        if self.error:
            raise RunnerError(self.error)
        return self.state

    @property
    def running(self):
        return self._thread is not None and self._thread.is_alive()

    # ------------------------------------------------------------------ internals
    def _emit(self, kind, info=None):
        if self.on_event:
            try:
                self.on_event(kind, info)
            except Exception:
                pass

    def _set_state(self, st):
        if self.state != st:
            self.state = st
            self._emit("state", st)

    def _set_line(self, n):
        if n != self.line:
            self.line = n
            self._emit("line", n)

    def _preflight(self):
        if not self.c.enabled:
            raise RunnerError("controller is not enabled")
        b = self.program.bounds()
        if b and self.c.soft_limits:
            spi = self.cfg.steps_per_inch
            for ax, lo_p, hi_p, o in (("x", b[0], b[2], self.origin[0]), ("y", b[1], b[3], self.origin[1])):
                if ax in self.c.soft_limits:
                    lo, hi = self.c.soft_limits[ax]
                    if lo_p + o < lo or hi_p + o > hi:
                        raise RunnerError(f"program {ax.upper()} range {lo_p + o:.3f}..{hi_p + o:.3f} in "
                                          f"(machine) is outside the soft limits [{lo}, {hi}]")
        first = next((it for it in self.items if isinstance(it, Run)), None)
        if first:
            spi = self.cfg.steps_per_inch
            want = (round((self.origin[0] + first.start[0]) * spi), round((self.origin[1] + first.start[1]) * spi))
            have = self.c.commanded_position
            if (have["x"], have["y"]) != want:
                raise RunnerError(f"program starts at machine steps {want} but the machine is at "
                                  f"({have['x']}, {have['y']}); parse with start= the current position")

    def _run(self):
        self._set_state("running")
        try:
            for it in self.items:
                if self._abort.is_set():
                    return
                if isinstance(it, Run):
                    self._do_run(it)
                elif isinstance(it, Torch):
                    self._set_line(it.line)
                    self._torch(it.on)
                elif isinstance(it, Dwell):
                    self._set_line(it.line)
                    self._sleep(it.seconds)
                elif isinstance(it, Pause):
                    self._set_line(it.line)
                    self._pause()
                if self._hold.is_set() and not isinstance(it, Run):
                    self._pause()                      # hold outside a move: stop after this operation
            if not self._abort.is_set():
                self._torch(False)
                self._set_state("done")
                self._emit("done")
        except Exception as e:
            if self._abort.is_set():
                return
            self.error = str(e)
            self.c.estop()
            self._set_state("error")
            self._emit("error", self.error)
        finally:
            self.c.torch(False, confirm_timeout=0)    # whatever happened, the runner never leaves the torch on
            if self._torch_on:
                self._torch_on = False
                self._emit("torch", False)

    def _do_run(self, run):
        s = RunSampler(run, self.cfg, self.origin)
        s.override = self._override
        s.hold = self._hold.is_set()
        self._sampler = s
        try:
            while not self._abort.is_set():
                if self.c.fault:
                    raise RunnerError(self.c.fault)
                if self.c.queue_depth >= PC_QUEUE_SEGMENTS:
                    time.sleep(0.002)
                    continue
                seg = s.next()
                if seg is not None:
                    self.c.queue_segments([seg])
                    self._set_line(s.line)
                    continue
                if s.done:
                    break
                # stopped in a feed hold
                self._held()
                s.hold = False
            if not self._abort.is_set():
                self.c.wait_idle(timeout=5.0)
        finally:
            self._sampler = None

    def _held(self):
        self.c.wait_idle(timeout=5.0)
        relight = self._torch_on and self.torch_off_on_hold
        if relight:
            self._torch(False)
        self._set_state("held")
        while not self._resume.wait(0.05):
            if self._abort.is_set():
                return
        if self._abort.is_set():
            return
        self._set_state("running")
        if relight:
            self._torch(True)

    def _pause(self):
        self._resume.clear()
        self._set_state("paused")
        while not self._resume.wait(0.05):
            if self._abort.is_set():
                return
        self._hold.clear()
        self._set_state("running")

    def _torch(self, on):
        if on == self._torch_on:
            return
        self.c.wait_idle(timeout=5.0)
        if on and self._abort.is_set():
            return
        ok = self.c.torch(on, allowed=(lambda: not self._abort.is_set()) if on else None)
        if not ok:
            raise RunnerError(f"controller did not confirm torch {'ON' if on else 'OFF'}")
        self._torch_on = on
        self._emit("torch", on)
        if on:
            self._sleep(self.pierce_delay_s)

    def _sleep(self, seconds):
        end = time.monotonic() + seconds
        while not self._abort.is_set():
            left = end - time.monotonic()
            if left <= 0:
                return
            time.sleep(min(left, 0.02))


def estimate_seconds(items, cfg=None, pierce_delay_s=0.0):
    """Program time: motion (sampled exactly) + dwells + pierce delays."""
    from .planner import simulate
    _, t = simulate(items, cfg)
    for it in items:
        if isinstance(it, Dwell):
            t += it.seconds
        elif isinstance(it, Torch) and it.on:
            t += pierce_delay_s
    return t


__all__ = ["ProgramRunner", "RunnerError", "estimate_seconds", "SEGMENT_S"]
