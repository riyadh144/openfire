"""Stop must switch the torch off at once and nothing may switch it back on (incident 2026-12-06: the arc
stayed on in one place after Stop)."""

import os
import tempfile
import threading
import time
import unittest

from crossfire import Controller, SimDevice
from crossfire import protocol as P
from crossfire.app import Machine
from crossfire.controller import ControllerError
from crossfire.gcode import parse
from crossfire.runner import ProgramRunner

PROG = "G20 G90\nG0 X0.5 Y0.5\nM3\nG1 X2 F60\nG1 Y2\nM5\nG0 X3 Y0.5\nM3\nG1 X4 F60\nM5\nM30\n"


class RunnerAbortTests(unittest.TestCase):
    def setUp(self):
        self.sim = SimDevice()
        self.c = Controller(device=self.sim).connect()
        self.addCleanup(self.c.close)
        self.c.enable()

    def torch_out(self):
        return bool(self.sim.outputs & P.TORCH_BIT)

    def wait_torch(self, on, timeout=2.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if self.torch_out() == on:
                return True
            time.sleep(0.01)
        return False

    def test_abort_turns_torch_off_before_waiting_for_the_thread(self):
        r = ProgramRunner(self.c, parse(PROG), origin=(0, 0), pierce_delay_s=0.0).start()
        self.assertTrue(self.wait_torch(True, 5))
        real_wait = self.c.wait_idle
        self.c.wait_idle = lambda timeout=None: (time.sleep(1.5), real_wait(timeout))[1]   # a stuck runner thread
        t = threading.Thread(target=r.abort)
        t.start()
        self.assertTrue(self.wait_torch(False, 0.3), "torch still on 0.3 s after Stop")
        t.join(5)
        self.c.wait_idle = real_wait
        time.sleep(0.3)
        self.assertFalse(self.torch_out())
        self.assertFalse(self.c.torch_commanded)
        self.assertEqual(r.state, "aborted")

    def test_torch_on_refused_once_stopped(self):
        with self.assertRaises(ControllerError):
            self.c.torch(True, allowed=lambda: False)
        self.assertFalse(self.c.torch_commanded)

    def test_enable_never_inherits_torch(self):
        self.c.torch(True)
        self.c.enable()
        self.assertFalse(self.c.torch_commanded)
        self.assertTrue(self.wait_torch(False))

    def test_abort_at_every_phase_leaves_torch_off(self):
        for delay in (0.05, 0.2, 0.5, 0.9, 1.4, 2.0, 2.6, 3.3):
            r = ProgramRunner(self.c, parse(PROG), origin=(0, 0), pierce_delay_s=0.3).start()
            time.sleep(delay)
            r.abort()
            time.sleep(0.15)
            self.assertFalse(self.torch_out(), f"torch on after abort at {delay} s")
            self.assertFalse(r.running)
            self.assertTrue(self.c.enabled)
            self.c.move_to(feed_ipm=200, x=0, y=0)
            self.c.wait_idle(10)


class WatchdogTests(unittest.TestCase):
    def test_torch_on_without_program_is_switched_off(self):
        d = tempfile.TemporaryDirectory()
        self.addCleanup(d.cleanup)
        m = Machine(SimDevice, settings_path=os.path.join(d.name, "s.json")).start()
        self.addCleanup(m.shutdown)
        self.assertTrue(m.wait_connected())
        m.enable()
        m.ctrl.torch(True)                                  # nothing should ever do this outside a program
        end = time.monotonic() + 1.0
        while m.ctrl.torch_commanded and time.monotonic() < end:
            time.sleep(0.02)
        self.assertFalse(m.ctrl.torch_commanded)
        self.assertTrue(any("no program running" in e["msg"] for e in m.logs))


if __name__ == "__main__":
    unittest.main()
