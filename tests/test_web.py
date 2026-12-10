"""Web UI backend tests: Machine + WebServer + a tiny WebSocket client, against the simulated board."""

import base64
import io
import json
import os
import socket
import struct
import tempfile
import threading
import time
import unittest

try:
    import ezdxf
    import pyclipper  # noqa: F401
    HAVE_CAM = True
except ImportError:
    HAVE_CAM = False

from crossfire.app import Machine
from crossfire.sim import SimDevice
from crossfire.web import WebServer

SPI = 12800


class WSClient:
    def __init__(self, port, origin=None):
        self.sock = socket.create_connection(("127.0.0.1", port), timeout=5)
        key = base64.b64encode(os.urandom(16)).decode()
        origin = origin or f"http://127.0.0.1:{port}"
        self.sock.sendall((f"GET /ws HTTP/1.1\r\nHost: 127.0.0.1:{port}\r\nUpgrade: websocket\r\n"
                           f"Connection: Upgrade\r\nSec-WebSocket-Key: {key}\r\nSec-WebSocket-Version: 13\r\n"
                           f"Origin: {origin}\r\n\r\n").encode())
        resp = b""
        while b"\r\n\r\n" not in resp:
            chunk = self.sock.recv(1)
            if not chunk:
                break
            resp += chunk
        self.status_line = resp.split(b"\r\n")[0].decode()
        self.msgs = []
        self.status = None
        self.cond = threading.Condition()
        self.next_id = 1
        if "101" in self.status_line:
            threading.Thread(target=self._reader, daemon=True).start()

    def _read(self, n):
        buf = b""
        while len(buf) < n:
            c = self.sock.recv(n - len(buf))
            if not c:
                raise ConnectionError
            buf += c
        return buf

    def _reader(self):
        try:
            while True:
                b0, b1 = self._read(2)
                n = b1 & 0x7F
                if n == 126:
                    n = struct.unpack("!H", self._read(2))[0]
                elif n == 127:
                    n = struct.unpack("!Q", self._read(8))[0]
                data = self._read(n)
                if b0 & 0x0F == 0x8:
                    return
                m = json.loads(data)
                with self.cond:
                    if m["type"] == "status":
                        self.status = m
                    else:
                        self.msgs.append(m)
                    self.cond.notify_all()
        except (ConnectionError, OSError):
            pass

    def send_raw(self, obj):
        data = json.dumps(obj).encode()
        mask = os.urandom(4)
        n = len(data)
        hdr = struct.pack("!BB", 0x81, 0x80 | n) if n < 126 else (
            struct.pack("!BBH", 0x81, 0x80 | 126, n) if n < 65536 else struct.pack("!BBQ", 0x81, 0x80 | 127, n))
        self.sock.sendall(hdr + mask + bytes(b ^ mask[i & 3] for i, b in enumerate(data)))

    def call(self, cmd, timeout=5, **args):
        mid = self.next_id
        self.next_id += 1
        self.send_raw({"id": mid, "cmd": cmd, "args": args})
        end = time.time() + timeout
        with self.cond:
            while True:
                for m in self.msgs:
                    if m.get("type") == "reply" and m.get("id") == mid:
                        if not m["ok"]:
                            raise RuntimeError(m["error"])
                        return m["result"]
                left = end - time.time()
                if left <= 0:
                    raise TimeoutError(cmd)
                self.cond.wait(left)

    def wait_status(self, pred, timeout=5):
        end = time.time() + timeout
        with self.cond:
            while not (self.status and pred(self.status)):
                left = end - time.time()
                if left <= 0:
                    return False
                self.cond.wait(left)
        return True

    def close(self):
        self.sock.close()


class WebTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.sims = []

        def factory():
            sim = SimDevice(position={"x": 2 * SPI, "y": 3 * SPI})
            self.sims.append(sim)
            return sim

        self.m = Machine(factory, settings_path=os.path.join(self.tmp.name, "s.json")).start()
        self.addCleanup(self.m.shutdown)
        self.assertTrue(self.m.wait_connected())
        self.server = WebServer(self.m, "127.0.0.1", 0).start_background()
        self.addCleanup(self.server.shutdown)
        self.port = self.server.address[1]
        self.ws = WSClient(self.port)
        self.addCleanup(self.ws.close)
        self.assertIn("101", self.ws.status_line)
        self.assertTrue(self.ws.wait_status(lambda s: s["connected"]))

    def pos(self):
        return self.m.ctrl.status.pos["x"], self.m.ctrl.status.pos["y"]

    def idle(self, timeout=5):
        self.assertTrue(self.ws.wait_status(lambda s: s["enabled"] and not s["moving"] and not s["jogging"]
                                            and not s["running"], timeout))

    def test_foreign_origin_rejected(self):
        bad = WSClient(self.port, origin="http://evil.example")
        self.assertIn("403", bad.status_line)
        bad.close()

    def test_initial_messages(self):
        types = {m["type"] for m in self.ws.msgs}
        self.assertIn("settings", types)
        self.assertEqual(self.ws.status["machine"], [2.0, 3.0])

    def test_enable_and_errors(self):
        with self.assertRaises(RuntimeError):
            self.ws.call("jog_step", dx=1, dy=0, dist=0.1)          # not enabled
        self.ws.call("enable")
        self.assertTrue(self.ws.wait_status(lambda s: s["enabled"]))
        with self.assertRaises(RuntimeError):
            self.ws.call("no_such_command")

    def test_step_jog_exact(self):
        self.ws.call("enable")
        self.ws.call("jog_step", dx=-1, dy=0, dist=0.1, fast=True)
        time.sleep(0.1)
        self.idle()
        self.assertEqual(self.pos(), (2 * SPI - 1280, 3 * SPI))

    def test_goto_clicked_point(self):
        with self.assertRaises(RuntimeError):
            self.ws.call("goto", x=1, y=1)                          # not enabled
        self.ws.call("enable")
        self.ws.call("zero", axes="xy")                             # work zero = machine (2, 3)
        self.ws.call("goto", x=0.5, y=-0.25)
        time.sleep(0.1)
        self.idle(10)
        self.assertEqual(self.pos(), (round(2.5 * SPI), round(2.75 * SPI)))
        with self.assertRaises(RuntimeError):
            self.ws.call("goto", x=float("nan"), y=0)

    def test_continuous_jog_with_keepalive(self):
        self.ws.call("enable")
        self.ws.call("jog_start", dx=0, dy=1, fast=False)
        for _ in range(8):                                          # held for 0.8 s
            time.sleep(0.1)
            self.ws.send_raw({"cmd": "jog_keepalive"})
        self.ws.call("jog_stop")
        self.idle()
        moved = self.pos()[1] - 3 * SPI
        # 10 ipm for ~0.8 s = ~0.13 in; generous bounds for timing
        self.assertTrue(0.08 * SPI < moved < 0.2 * SPI, moved)
        self.assertEqual(self.pos()[0], 2 * SPI)

    def test_jog_dead_man_without_keepalive(self):
        self.ws.call("enable")
        self.ws.call("jog_start", dx=1, dy=0, fast=True)
        t0 = time.time()
        time.sleep(0.2)
        self.assertTrue(self.ws.wait_status(lambda s: not s["jogging"], 3))
        self.assertLess(time.time() - t0, 1.5)
        x = self.pos()[0]
        time.sleep(0.3)
        self.assertEqual(self.pos()[0], x)

    def test_jog_stops_when_browser_disconnects(self):
        self.ws.call("enable")
        other = WSClient(self.port)
        other.call("jog_start", dx=1, dy=0, fast=True)
        stop = threading.Event()

        def keepalive():
            while not stop.is_set():
                try:
                    other.send_raw({"cmd": "jog_keepalive"})
                except OSError:
                    return
                time.sleep(0.05)
        threading.Thread(target=keepalive, daemon=True).start()
        time.sleep(0.3)
        stop.set()
        other.close()
        t0 = time.time()
        self.assertTrue(self.ws.wait_status(lambda s: not s["jogging"], 3))
        self.assertLess(time.time() - t0, 1.0)

    def test_soft_limit_stops_jog(self):
        self.ws.call("settings", values={"soft_limits_enabled": True, "soft_x": [0, 2.25], "soft_y": [0, 24]})
        self.ws.call("enable")
        self.ws.call("jog_start", dx=1, dy=0, fast=True)
        for _ in range(20):
            time.sleep(0.1)
            self.ws.send_raw({"cmd": "jog_keepalive"})
            if not self.ws.status["jogging"]:
                break
        self.ws.call("jog_stop")
        self.idle()
        self.assertLessEqual(self.pos()[0], round(2.25 * SPI))
        self.assertGreater(self.pos()[0], round(2.2 * SPI))
        with self.assertRaises(RuntimeError):
            self.ws.call("jog_step", dx=1, dy=0, dist=0.5)

    def test_zero_load_run_program(self):
        self.ws.call("enable")
        self.ws.call("zero", axes="xy")
        self.assertTrue(self.ws.wait_status(lambda s: s["work"] == [0.0, 0.0]))
        with open("examples/square_1in.nc") as f:
            info = self.ws.call("load", name="square_1in.nc", text=f.read())
        self.assertEqual(info["pierces"], 1)
        prog = [m for m in self.ws.msgs if m["type"] == "program"][-1]
        self.assertEqual(prog["preview"][0][0], "cut")
        self.ws.call("start")
        self.assertTrue(self.ws.wait_status(lambda s: s["running"], 2))
        self.assertTrue(self.ws.wait_status(lambda s: s["torch"], 3))
        self.assertTrue(self.ws.wait_status(lambda s: s["run"] == "done", 15))
        self.assertEqual(self.pos(), (2 * SPI, 3 * SPI))
        self.assertFalse(self.ws.status["torch"])

    def test_hold_resume_and_estop(self):
        self.ws.call("enable")
        self.ws.call("zero")
        self.ws.call("load", name="line.nc", text="M3\nG1 X1 F60\nG1 X0\nM5\nM30")
        self.ws.call("start")
        time.sleep(0.6)
        self.ws.call("hold")
        self.assertTrue(self.ws.wait_status(lambda s: s["run"] == "held" and not s["torch"], 3))
        self.ws.call("resume")
        self.assertTrue(self.ws.wait_status(lambda s: s["run"] == "running" and s["torch"], 3))
        time.sleep(0.3)
        self.ws.call("estop")
        self.assertTrue(self.ws.wait_status(lambda s: not s["enabled"] and not s["running"], 3))
        self.assertFalse(self.ws.status["torch"])

    @unittest.skipUnless(HAVE_CAM, "needs ezdxf and pyclipper (.venv)")
    def test_dxf_load_regenerate_and_run(self):
        doc = ezdxf.new("R2010")
        doc.header["$INSUNITS"] = 1
        msp = doc.modelspace()
        msp.add_lwpolyline([(0, 0), (1, 0), (1, 0.5), (0, 0.5)], close=True)
        msp.add_circle((0.5, 0.25), 0.1)
        buf = io.StringIO()
        doc.write(buf)
        data = "base64:" + base64.b64encode(buf.getvalue().encode()).decode()
        r = self.ws.call("load", name="tiny.dxf", text=data, cam={"kerf_in": 0.05, "feed_ipm": 120})
        self.assertEqual((r["outlines"], r["holes"]), (1, 1))
        prog = [m for m in self.ws.msgs if m["type"] == "program"][-1]
        self.assertEqual(prog["name"], "tiny-cam.ngc")
        self.assertEqual(prog["cam"]["settings"]["kerf_in"], 0.05)
        r = self.ws.call("cam", settings={"kerf_in": 0.08, "feed_ipm": 120, "lead_in_in": 0.05})
        self.assertEqual(r["settings"]["kerf_in"], 0.08)
        with open(os.path.join(self.tmp.name, "s.json")) as f:
            self.assertEqual(json.load(f)["cam"]["kerf_in"], 0.08)          # remembered for next time
        self.ws.call("enable")
        self.ws.call("zero")
        self.ws.call("start")
        self.assertTrue(self.ws.wait_status(lambda s: s["run"] == "done", 20))
        with self.assertRaises(RuntimeError):
            self.ws.call("load", name="bad.dxf", text="base64:" + base64.b64encode(b"junk").decode())

    def test_cut_setup_kerf_calibration_and_test_square(self):
        charts = [m for m in self.ws.msgs if m["type"] == "charts"][-1]["charts"]
        self.assertIn("razorweld45", [c["id"] for c in charts])
        r = self.ws.call("cut_setup", chart="razorweld45", material="Mild steel", row="10 Ga @ 40 A",
                         nozzle="1.0 mm", torch_height_in=0.06)
        self.assertEqual((r["amps"], r["speed_ipm"]), (40, 98.0))
        self.assertEqual(self.m.settings["pierce_delay_s"], 0.5)
        self.assertEqual(self.m.settings["cam"]["feed_ipm"], 98.0)
        self.ws.call("test_square")
        self.assertEqual(self.m.program["name"], "kerf-test-square.ngc")
        r = self.ws.call("kerf_measured", measured=0.948)
        self.assertEqual((r["kerf_in"], r["kerf_source"]), (0.052, "measured"))
        self.assertEqual(self.m.settings["cam"]["kerf_in"], 0.052)
        with open(os.path.join(self.tmp.name, "s.json")) as f:
            saved = json.load(f)
        self.assertEqual(list(saved["cut"]["kerf_cal"].values()), [0.052])
        msg = [m for m in self.ws.msgs if m["type"] == "settings"][-1]
        self.assertEqual(msg["cut"]["kerf_in"], 0.052)
        with self.assertRaises(RuntimeError):
            self.ws.call("kerf_measured", measured=1.3)

    def test_bad_gcode_reports_line(self):
        with self.assertRaises(RuntimeError) as cm:
            self.ws.call("load", name="bad.nc", text="G20\nG1 X1 F10\nG33 X2\n")
        self.assertIn("line 3", str(cm.exception))

    def test_settings_validation_and_persistence(self):
        with self.assertRaises(RuntimeError):
            self.ws.call("settings", values={"accel_ips2": 1000})
        self.ws.call("settings", values={"pierce_delay_s": 0.7})
        with open(os.path.join(self.tmp.name, "s.json")) as f:
            self.assertEqual(json.load(f)["pierce_delay_s"], 0.7)

    def test_set_machine_home_keeps_work_position(self):
        self.ws.call("enable")
        self.ws.call("jog_step", dx=1, dy=0, dist=0.5, fast=True)
        time.sleep(0.1)
        self.idle()
        self.ws.call("zero")
        self.ws.call("jog_step", dx=1, dy=1, dist=0.25, fast=True)
        time.sleep(0.1)
        self.idle()
        before = self.ws.status["work"]
        self.ws.call("set_home")
        self.assertTrue(self.ws.wait_status(lambda s: s["machine"] == [0.0, 0.0] and s["enabled"], 3))
        self.assertEqual(self.ws.status["work"], before)


if __name__ == "__main__":
    unittest.main()
