"""Application layer behind the web UI: one Machine object owns the controller, settings, work offset,
jogging and program runs. The web server only translates messages into these method calls.

Coordinates: 'machine' = the board's position counters (inches); 'work' = machine - origin, where origin is
set by the Zero buttons. The board keeps its counters across E-stop and reconnects (not across power
cycles), and the origin is saved in the settings file, so the work zero survives restarts while the
controller stays powered.
"""

import base64
import json
import math
import os
import threading
import time
from collections import deque
from pathlib import Path

from . import protocol as P
from . import cutchart
from .controller import Controller, ControllerError
from .gcode import Arc, GCodeError, Line, Torch, from_line, parse
from .planner import JogSampler, MachineConfig, plan
from .runner import ProgramRunner, RunnerError, estimate_seconds

SETTINGS_PATH = Path(os.environ.get("XDG_CONFIG_HOME", Path.home() / ".config")) / "crossfire" / "settings.json"
MAX_PROGRAM_BYTES = 20 * 1024 * 1024
JOG_KEEPALIVE_S = 0.35        # a jog stops if the browser goes quiet for this long (dead-man)
JOG_LEAD_S = 0.05             # smaller lead while jogging so it stops promptly

DEFAULTS = {
    "accel_ips2": 10.0,
    "rapid_ipm": 200.0,
    "junction_deviation_in": 0.001,
    "jog_slow_ipm": 10.0,
    "jog_fast_ipm": 100.0,
    "pierce_delay_s": 0.0,
    "torch_off_on_hold": True,
    "soft_limits_enabled": False,
    "soft_x": [0.0, 24.0],
    "soft_y": [0.0, 24.0],
    "origin": [0.0, 0.0],
    "cam": {"kerf_in": 0.06, "feed_ipm": 60.0, "small_hole_in": 1.0, "small_hole_feed_pct": 60.0,
            "lead_in_in": 0.15, "overcut_in": 0.02, "units": "auto", "margin_in": 0.25, "reverse": False,
            "order": "nearest", "bend_mode": "perforate", "bend_layer_pattern": "bend|fold", "bend_slot_in": 1.0,
            "bend_tab_in": 0.25, "bend_end_in": 0.25, "k_factor": 0.44, "bend_radius_mm": 0.0},
    "cut": {"chart": None, "material": None, "row": None, "nozzle": "", "torch_height_in": 0.06, "kerf_cal": {}},
}
CAM_PERSIST = ("kerf_in", "feed_ipm", "small_hole_in", "small_hole_feed_pct", "lead_in_in", "overcut_in",
               "margin_in", "reverse", "order", "bend_mode", "bend_layer_pattern", "bend_slot_in", "bend_tab_in",
               "bend_end_in")
NUMERIC_LIMITS = {
    "accel_ips2": (0.5, 100.0), "rapid_ipm": (1.0, 300.0), "junction_deviation_in": (0.0001, 0.05),
    "jog_slow_ipm": (0.5, 300.0), "jog_fast_ipm": (0.5, 300.0), "pierce_delay_s": (0.0, 10.0),
}


class MachineError(RuntimeError):
    pass


class Machine:
    def __init__(self, device_factory, settings_path=SETTINGS_PATH, lead_s=0.2):
        """device_factory() returns an open device (transport.open_device or a SimDevice) or raises OSError."""
        self.device_factory = device_factory
        self.settings_path = Path(settings_path) if settings_path else None
        self.lead_s = lead_s
        self.settings = self._load_settings()
        self.charts = cutchart.load_charts()
        self.ctrl = None
        self.runner = None
        self.program = None            # {"name", "text", "preview", "info", "cam"}
        self.dxf = None                # {"name", "data"} of the last DXF, for regenerating
        self.step = None               # {"name", "data", "k_factor", "info"} when that DXF was unfolded from a STEP
        self.override = 1.0
        self.logs = deque(maxlen=200)
        self.on_log = None             # callables set by the server
        self.on_program = None
        self.on_settings = None
        self._lock = threading.RLock()
        self._jog = None
        self._jog_pending = None
        self._jog_seen = 0.0
        self._jog_thread = None
        self._last_fault = None
        self._last_conn_error = None
        self._shutdown = threading.Event()
        self._torch_echo_since = None
        self._conn_thread = threading.Thread(target=self._connection_loop, name="connection", daemon=True)

    # ------------------------------------------------------------------ lifecycle
    def start(self):
        self._conn_thread.start()
        return self

    def shutdown(self):
        self._shutdown.set()
        self._drop_controller("shutting down")
        self._conn_thread.join(3.0)

    def wait_connected(self, timeout=5.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if self.ctrl is not None:
                return True
            time.sleep(0.02)
        return False

    def _connection_loop(self):
        while not self._shutdown.is_set():
            c = self.ctrl
            if c is None:
                try:
                    c = Controller(device=self.device_factory(), lead_s=self.lead_s)
                    c.connect()
                except (OSError, ControllerError) as e:
                    if str(e) != self._last_conn_error:
                        self._last_conn_error = str(e)
                        self.log("warn", f"Controller not available: {e}")
                    self._shutdown.wait(2.0)
                    continue
                self._last_conn_error = None
                with self._lock:
                    self.ctrl = c
                    self._apply_settings()
                self.log("info", f"Connected to {c.dev.name}. Machine is in E-stop: press Enable.")
            else:
                if c.fault and c.fault != self._last_fault:
                    self.log("error", f"Fault: {c.fault}")
                self._last_fault = c.fault
                if c.fault and c.fault.startswith("device"):
                    self._drop_controller("USB connection lost")
                else:
                    self._torch_watchdog(c)
            self._shutdown.wait(0.1)

    def _torch_watchdog(self, c):
        """Only a running program may have the torch on. Anything else is a bug: switch it off, and if the
        board still reports it on after we stopped commanding it, E-stop."""
        r = self.runner
        running = bool(r and r.running)
        st = c.status
        if c.torch_commanded and not running:
            c.torch(False, confirm_timeout=0)
            self.log("error", "Torch was on with no program running: switched off.")
            self._torch_echo_since = None
            return
        if st is not None and st.torch and not c.torch_commanded:
            now = time.monotonic()
            if self._torch_echo_since is None:
                self._torch_echo_since = now
            elif now - self._torch_echo_since > 0.5:
                self._torch_echo_since = None
                c.estop()
                if r and r.running:
                    r.cancel()
                self.log("error", "Board kept reporting the torch on after it was switched off: E-STOP. "
                                  "Switch the plasma cutter off and check the torch output.")
        else:
            self._torch_echo_since = None

    def _drop_controller(self, why):
        with self._lock:
            c, self.ctrl = self.ctrl, None
            r, self.runner = self.runner, None
            self._jog = self._jog_pending = None
        if r and r.running:
            r.cancel()
        if c:
            c.close()
            self.log("warn", f"Disconnected: {why}")

    # ------------------------------------------------------------------ settings
    def _load_settings(self):
        s = json.loads(json.dumps(DEFAULTS))
        if self.settings_path and self.settings_path.exists():
            try:
                saved = json.loads(self.settings_path.read_text())
                s.update({k: v for k, v in saved.items() if k in DEFAULTS and k != "cam"})
                for group in ("cam", "cut"):
                    if isinstance(saved.get(group), dict):
                        s[group].update({k: v for k, v in saved[group].items() if k in s[group]})
            except (OSError, ValueError):
                pass
        return s

    def _save_settings(self):
        if not self.settings_path:
            return
        try:
            self.settings_path.parent.mkdir(parents=True, exist_ok=True)
            tmp = self.settings_path.with_suffix(".tmp")
            tmp.write_text(json.dumps(self.settings, indent=2))
            tmp.replace(self.settings_path)
        except OSError as e:
            self.log("warn", f"Could not save settings: {e}")

    def _apply_settings(self):
        c = self.ctrl
        if c:
            s = self.settings
            c.soft_limits = {"x": tuple(s["soft_x"]), "y": tuple(s["soft_y"])} if s["soft_limits_enabled"] else {}
        if self.on_settings:
            self.on_settings(self.settings)

    def update_settings(self, values):
        new = dict(self.settings)
        for k, v in values.items():
            if k not in DEFAULTS or k in ("origin", "cam", "cut"):
                raise MachineError(f"unknown setting {k}")
            if k in NUMERIC_LIMITS:
                lo, hi = NUMERIC_LIMITS[k]
                v = float(v)
                if not lo <= v <= hi:
                    raise MachineError(f"{k} must be between {lo} and {hi}")
            elif k in ("soft_x", "soft_y"):
                v = [float(v[0]), float(v[1])]
                if v[0] >= v[1]:
                    raise MachineError(f"{k}: minimum must be below maximum")
            else:
                v = bool(v)
            new[k] = v
        with self._lock:
            self.settings = new
            self._save_settings()
            self._apply_settings()
        self.log("info", "Settings saved.")

    def cfg(self):
        s = self.settings
        return MachineConfig(accel_ips2=s["accel_ips2"], rapid_ipm=s["rapid_ipm"],
                             junction_deviation_in=s["junction_deviation_in"])

    # ------------------------------------------------------------------ helpers
    def log(self, level, msg):
        entry = {"t": time.time(), "level": level, "msg": msg}
        self.logs.append(entry)
        if self.on_log:
            self.on_log(entry)

    def _controller(self):
        c = self.ctrl
        if c is None:
            raise MachineError("controller not connected")
        return c

    def _ready(self, allow_motion=False):
        c = self._controller()
        if c.fault:
            raise MachineError(f"fault: {c.fault}. Press Enable to clear.")
        if not c.enabled:
            raise MachineError("machine is in E-stop: press Enable first")
        if self.runner and self.runner.running:
            raise MachineError("a program is running")
        if not allow_motion and (self._jog or c.motion_active):
            raise MachineError("machine is moving")
        return c

    def machine_pos(self):
        c = self.ctrl
        if c is None or c.status is None:
            return None
        spi = c.steps_per_inch
        return (c.status.pos["x"] / spi, c.status.pos["y"] / spi)

    def work_pos(self):
        m = self.machine_pos()
        if m is None:
            return None
        o = self.settings["origin"]
        return (m[0] - o[0], m[1] - o[1])

    # ------------------------------------------------------------------ machine commands
    def enable(self):
        c = self._controller()
        if self.runner and self.runner.running:
            raise MachineError("a program is running")
        if c.enabled:
            c.stop()          # E-stop then enable: re-sending enable while enabled is untested on hardware
        else:
            c.enable("keep")
        self._last_fault = None
        self._apply_settings()
        self.log("info", "Enabled.")

    def estop(self):
        with self._lock:
            r = self.runner
            self._jog = self._jog_pending = None
        c = self.ctrl
        if c:
            c.estop()
        if r and r.running:
            r.cancel()
        self.log("warn", "E-STOP.")

    def stop(self):
        """Abort whatever is moving, abruptly, and stay enabled."""
        r = self.runner
        if r and r.running:
            r.abort()
            self.log("warn", "Program aborted.")
            return
        with self._lock:
            self._jog = self._jog_pending = None
        c = self._controller()
        if c.enabled:
            c.stop()
            self.log("info", "Stopped.")

    # ------------------------------------------------------------------ jogging
    def _limit_distance(self, direction):
        """Distance (inches) along direction to the soft limits, inf if they are off."""
        s = self.settings
        if not s["soft_limits_enabled"]:
            return math.inf
        m = self.machine_pos()
        best = math.inf
        for i, (lo, hi) in enumerate((s["soft_x"], s["soft_y"])):
            d = direction[i]
            if abs(d) < 1e-12:
                continue
            best = min(best, ((hi if d > 0 else lo) - m[i]) / d)
        return max(best, 0.0)

    def jog_start(self, dx, dy, fast=False):
        c = self._ready(allow_motion=True)
        if not (dx or dy):
            raise MachineError("no jog direction")
        n = math.hypot(dx, dy)
        direction = (dx / n, dy / n)
        speed = self.settings["jog_fast_ipm" if fast else "jog_slow_ipm"]
        with self._lock:
            self._jog_seen = time.monotonic()
            cur = self._jog
            if cur and not cur.stopping and cur.dir == direction and cur.vmax == speed / 60.0:
                return                                   # repeat of the jog in progress: keepalive
            if cur:
                cur.stop()
                self._jog_pending = (direction, speed)
                return
            if c.motion_active:
                raise MachineError("machine is moving")
            self._jog = JogSampler(direction, speed, self.cfg(), self._limit_distance(direction))
            if self._jog_thread is None or not self._jog_thread.is_alive():
                self._jog_thread = threading.Thread(target=self._jog_loop, args=(c,), name="jog", daemon=True)
                self._jog_thread.start()

    def jog_keepalive(self):
        self._jog_seen = time.monotonic()

    def jog_stop(self):
        with self._lock:
            self._jog_pending = None
            if self._jog:
                self._jog.stop()

    @property
    def jogging(self):
        return self._jog is not None

    def _jog_loop(self, c):
        c.lead_s = JOG_LEAD_S
        try:
            while True:
                with self._lock:
                    s = self._jog
                if s is None or c is not self.ctrl or c.fault or not c.enabled:
                    break
                if time.monotonic() - self._jog_seen > JOG_KEEPALIVE_S:
                    s.stop()
                if c.queue_depth >= 3:
                    time.sleep(0.002)
                    continue
                seg = s.next()
                if seg is not None:
                    c.queue_segments([seg])
                    continue
                c.wait_idle(timeout=3.0)
                with self._lock:
                    pend, self._jog_pending = self._jog_pending, None
                    if self._jog is not s:
                        break
                    if pend and time.monotonic() - self._jog_seen <= JOG_KEEPALIVE_S:
                        self._jog = JogSampler(pend[0], pend[1], self.cfg(), self._limit_distance(pend[0]))
                    else:
                        self._jog = None
                        break
        except ControllerError as e:
            self.log("error", f"Jog stopped: {e}")
        finally:
            with self._lock:
                self._jog = self._jog_pending = None
            c.lead_s = self.lead_s

    def jog_step(self, dx, dy, dist_in, fast=False):
        c = self._ready(allow_motion=True)
        if self._jog:
            raise MachineError("machine is jogging")
        if not 0 < dist_in <= 12:
            raise MachineError("step must be between 0 and 12 in")
        speed = self.settings["jog_fast_ipm" if fast else "jog_slow_ipm"]
        try:
            c.move_rel(speed, self.settings["accel_ips2"], x=dx * dist_in, y=dy * dist_in)
        except ControllerError as e:
            raise MachineError(str(e))

    # ------------------------------------------------------------------ coordinates
    def zero(self, axes="xy"):
        self._controller()
        m = self.machine_pos()
        if m is None:
            raise MachineError("no position yet")
        with self._lock:
            o = list(self.settings["origin"])
            if "x" in axes:
                o[0] = m[0]
            if "y" in axes:
                o[1] = m[1]
            self.settings["origin"] = o
            self._save_settings()
        self.log("info", f"Work zero set ({axes.upper()}).")
        self._refresh_program()

    def goto_zero(self):
        c = self._ready()
        o = self.settings["origin"]
        try:
            c.move_to(self.settings["rapid_ipm"], self.settings["accel_ips2"], x=o[0], y=o[1])
        except ControllerError as e:
            raise MachineError(str(e))

    def goto_work(self, x, y):
        """Rapid (torch off) to work coordinates (x, y) in inches, e.g. a point clicked on the preview."""
        x, y = float(x), float(y)
        if not (math.isfinite(x) and math.isfinite(y)):
            raise MachineError("bad position")
        c = self._ready()
        o = self.settings["origin"]
        try:
            c.move_to(self.settings["rapid_ipm"], self.settings["accel_ips2"], x=o[0] + x, y=o[1] + y)
        except (ControllerError, ValueError) as e:
            raise MachineError(str(e))
        self.log("info", f"Moving to X {x:.3f} Y {y:.3f}.")

    def set_machine_home(self):
        """Declare the current position machine 0,0 (e.g. the table's front-left corner), keeping work zero in place."""
        c = self._ready()
        m = self.machine_pos()
        seq = c.estop()
        c.wait_status(lambda st: P.seq_reached(st.echo_seq, seq) and st.state == P.ST_ESTOP, 1.0)
        c.enable({"x": 0, "y": 0, "z": 0})
        with self._lock:
            o = self.settings["origin"]
            self.settings["origin"] = [o[0] - m[0], o[1] - m[1]]
            self._save_settings()
            self._apply_settings()
        self.log("info", "Machine home set here (0, 0).")

    # ------------------------------------------------------------------ programs
    def load_program(self, name, text, cam=None):
        if self.runner and self.runner.running:
            raise MachineError("a program is running")
        if len(text.encode()) > MAX_PROGRAM_BYTES:
            raise MachineError("file too large")
        start = self.work_pos() or (0.0, 0.0)
        try:
            prog = parse(text, start=start)
        except GCodeError as e:
            raise MachineError(f"G-code error, {e}")
        self.program = {"name": name, "text": text, "cam": cam}
        if cam is None:
            self.dxf = self.step = None
        self._describe(prog)
        self.log("info", f"Loaded {name}: {len(prog.ops)} operations, {len(prog.warnings)} warnings.")
        for w in prog.warnings:
            self.log("warn", w)
        return self.program["info"]

    def load_dxf(self, name, data, cam=None):
        """Run our CAM on a DXF (text or 'base64:...') and load the result as the program."""
        if self.runner and self.runner.running:
            raise MachineError("a program is running")
        from .cam import CamError, dxf_to_gcode
        settings = dict(self.settings["cam"])
        settings.update(cam or {})
        try:
            gcode, report = dxf_to_gcode(data, settings, name)
        except CamError as e:
            raise MachineError(f"DXF: {e}")
        with self._lock:
            self.settings["cam"].update({k: report["settings"][k] for k in CAM_PERSIST})
            self.settings["cam"]["units"] = settings.get("units", "auto")
            self._save_settings()
        self.dxf = {"name": name, "data": data}
        stem = name.rsplit(".", 1)[0]
        self.log("info", f"CAM {name}: {report['outlines']} outlines, {report['holes']} holes, "
                         + (f"{report['bend_lines']} bend line(s) as {report['bend_slots']} slots, "
                            if report.get("bend_slots") else "")
                         + f"units {report['units']}, kerf {report['settings']['kerf_in']} in.")
        for w in report["warnings"]:
            self.log("warn", w)
        self.load_program(f"{stem}-cam.ngc", gcode, cam=report)
        self.dxf = {"name": name, "data": data}
        self.step = None
        return report

    def load_step(self, name, data, cam=None):
        """Unfold a sheet-metal STEP with FreeCAD, then run the CAM on the flat pattern (bend lines perforated)."""
        if self.runner and self.runner.running:
            raise MachineError("a program is running")
        from . import unfold
        cam = dict(cam or {})
        k = float(cam.get("k_factor", self.settings["cam"].get("k_factor", unfold.DEFAULT_K_FACTOR)))
        rad = float(cam.get("bend_radius_mm", self.settings["cam"].get("bend_radius_mm", 0.0)) or 0.0)
        if not 0 <= rad <= 100:
            raise MachineError("bend radius must be between 0 and 100 mm")
        self.log("info", f"Unfolding {name} with FreeCAD (K-factor {k:g}); this takes a few seconds...")
        try:
            dxf, info = unfold.step_to_dxf(data, k, name=name, radius_mm=rad)
        except unfold.UnfoldError as e:
            raise MachineError(f"STEP: {e}")
        with self._lock:
            self.settings["cam"]["k_factor"] = k
            self.settings["cam"]["bend_radius_mm"] = rad
        cv = info.get("converted")
        if cv:
            self.log("warn", f"{name} has sharp corners (not modelled as sheet metal): converted with inside bend radius "
                             f"{cv['radius_mm']:g} mm, {cv['rips']} corner(s) ripped. Check the flat pattern.")
        bends = info["bends"]
        self.log("info", f"Flat pattern {info['flat_mm'][0]:g} x {info['flat_mm'][1]:g} mm, thickness "
                         f"{info['thickness_mm']:g} mm, {len(bends)} bend(s)"
                         + (": " + ", ".join(f"{b['angle_deg']:g} deg R{b['radius_mm']:g}" for b in bends) if bends else "")
                         + ".")
        if info["solids"] > 1:
            self.log("warn", f"{name} has {info['solids']} solids: only the largest was unfolded.")
        stem = name.rsplit(".", 1)[0]
        report = self.load_dxf(f"{stem}-flat.dxf", "base64:" + base64.b64encode(dxf).decode(), cam)
        self.step = {"name": name, "data": data, "k_factor": k, "bend_radius_mm": rad, "info": info}
        self._attach_unfold(report)
        return report

    def _attach_unfold(self, report):
        report["unfold"] = self.step["info"]
        report["settings"]["k_factor"] = self.step["k_factor"]
        report["settings"]["bend_radius_mm"] = self.step["bend_radius_mm"]
        self.program["cam"] = report
        if self.on_program:
            self.on_program(self.program)

    # ------------------------------------------------------------------ cut chart / material setup
    def cut_recommendation(self):
        c = self.settings["cut"]
        if not (c["chart"] and c["material"] and c["row"]):
            return None
        try:
            return cutchart.recommend(self.charts, c["chart"], c["material"], c["row"], c["nozzle"],
                                      c["torch_height_in"], c["kerf_cal"])
        except cutchart.ChartError:
            return None

    def set_cut_setup(self, chart, material, row, nozzle="", torch_height_in=None):
        if self.runner and self.runner.running:
            raise MachineError("a program is running")
        th = self.settings["cut"]["torch_height_in"] if torch_height_in is None else float(torch_height_in)
        if not 0.01 <= th <= 0.5:
            raise MachineError("torch height must be between 0.01 and 0.5 in")
        try:
            rec = cutchart.recommend(self.charts, chart, material, row, nozzle, th, self.settings["cut"]["kerf_cal"])
        except cutchart.ChartError as e:
            raise MachineError(str(e))
        with self._lock:
            self.settings["cut"].update({"chart": chart, "material": material, "row": row,
                                         "nozzle": str(nozzle or ""), "torch_height_in": th})
        self._apply_cut(rec)
        self.log("info", f"Setup: {rec['material']} {rec['label']}: set the cutter to {rec['amps']} A, torch height "
                         f"{rec['torch_height_in']:g} in. Cutting at {rec['speed_ipm']:g} ipm.")
        return rec

    def _apply_cut(self, rec):
        with self._lock:
            self.settings["pierce_delay_s"] = float(rec["pierce_delay_s"] or 0.0)
            self.settings["cam"]["feed_ipm"] = rec["speed_ipm"]
            if rec["kerf_in"] is not None:
                self.settings["cam"]["kerf_in"] = rec["kerf_in"]
            self._save_settings()
            self._apply_settings()
        if self.dxf:
            self.regenerate({})
        elif self.program:
            self._refresh_program()

    def calibrate_kerf(self, measured_in):
        rec = self.cut_recommendation()
        if not rec:
            raise MachineError("choose the cutter, material and thickness first")
        try:
            kerf = cutchart.kerf_from_measurement(measured_in)
        except cutchart.ChartError as e:
            raise MachineError(str(e))
        with self._lock:
            self.settings["cut"]["kerf_cal"][rec["kerf_key"]] = kerf
        rec = self.cut_recommendation()
        self._apply_cut(rec)
        self.log("info", f"Kerf {kerf:.4f} in saved for {rec['material']} {rec['label']}, {rec['amps']} A, "
                         f"nozzle {rec['nozzle'] or '(not set)'}.")
        return rec

    def load_test_square(self):
        rec = self.cut_recommendation()
        if not rec:
            raise MachineError("choose the cutter, material and thickness first")
        self.load_program("kerf-test-square.ngc", cutchart.test_square_gcode(rec))
        return rec

    def regenerate(self, cam):
        if self.step and cam and (
                ("k_factor" in cam and float(cam["k_factor"]) != self.step["k_factor"])
                or ("bend_radius_mm" in cam and float(cam["bend_radius_mm"] or 0) != self.step["bend_radius_mm"])):
            return self.load_step(self.step["name"], self.step["data"], cam)    # unfold settings changed: again
        if not self.dxf:
            raise MachineError("no DXF loaded")
        step = self.step
        report = self.load_dxf(self.dxf["name"], self.dxf["data"], cam)
        if step:
            self.step = step
            self._attach_unfold(report)
        return report

    def _refresh_program(self):
        if self.program:
            try:
                self._describe(parse(self.program["text"], start=self.work_pos() or (0.0, 0.0)))
            except GCodeError:
                pass

    def _describe(self, prog):
        cfg = self.cfg()
        b = prog.bounds()
        st = prog.stats()
        info = {"name": self.program["name"], "bounds": b, "warnings": prog.warnings, "ops": len(prog.ops),
                "seconds": estimate_seconds(plan(prog, cfg), cfg, self.settings["pierce_delay_s"]), **st}
        s = self.settings
        if b:
            tw, th = s["soft_x"][1] - s["soft_x"][0], s["soft_y"][1] - s["soft_y"][0]
            if b[2] - b[0] > tw or b[3] - b[1] > th:
                info["too_big"] = True
                self.log("warn", f"Program is {b[2] - b[0]:.2f} x {b[3] - b[1]:.2f} in: larger than the table "
                                 f"({tw:g} x {th:g} in, from the soft-limit settings).")
        if b and s["soft_limits_enabled"]:
            o = s["origin"]
            info["fits"] = (b[0] + o[0] >= s["soft_x"][0] and b[2] + o[0] <= s["soft_x"][1]
                            and b[1] + o[1] >= s["soft_y"][0] and b[3] + o[1] <= s["soft_y"][1])
        self.program["info"] = info
        self.program["preview"] = preview_paths(prog)
        if self.on_program:
            self.on_program(self.program)

    def start_program(self, start_line=None, snap_to_pierce=True):
        """start_line: resume from that source line (see gcode.from_line); the machine rapids there first."""
        c = self._ready()
        if not self.program:
            raise MachineError("no program loaded")
        try:
            prog = parse(self.program["text"], start=self.work_pos())
            resume = None
            if start_line not in (None, "", 0):
                prog, resume = from_line(prog, int(start_line), self.work_pos(), bool(snap_to_pierce))
        except GCodeError as e:
            raise MachineError(f"G-code error, {e}")
        except (TypeError, ValueError):
            raise MachineError(f"bad start line {start_line!r}")
        s = self.settings
        r = ProgramRunner(c, prog, origin=tuple(s["origin"]), cfg=self.cfg(), pierce_delay_s=s["pierce_delay_s"],
                          torch_off_on_hold=s["torch_off_on_hold"], on_event=self._runner_event)
        r.set_override(self.override)
        try:
            r.start()
        except RunnerError as e:
            raise MachineError(str(e))
        self.runner = r
        if resume:
            how = ("backed up to the pierce at line {start_line}" if resume["snapped_to_pierce"]
                   else "lighting the torch on the spot" if resume["pierce_on_the_spot"] else "torch off there")
            self.log("info", f"Cycle start: {self.program['name']} from line {resume['requested_line']} "
                             f"({how.format(**resume)}); {resume['skipped_ops']} operation(s) skipped.")
        else:
            self.log("info", f"Cycle start: {self.program['name']}")

    def _runner_event(self, kind, info):
        if kind == "state" and info in ("held", "paused"):
            self.log("info", f"Program {info}.")
        elif kind == "done":
            self.log("info", "Program finished.")
        elif kind == "error":
            self.log("error", f"Program stopped: {info}")

    def hold(self):
        r = self.runner
        if not (r and r.running):
            raise MachineError("no program running")
        r.hold()

    def resume(self):
        r = self.runner
        if not (r and r.running):
            raise MachineError("no program running")
        r.resume()

    def set_override(self, value):
        self.override = max(0.1, min(1.5, float(value)))
        if self.runner:
            self.runner.set_override(self.override)

    # ------------------------------------------------------------------ status for the UI
    def snapshot(self):
        c = self.ctrl
        s = c.status if c else None
        r = self.runner
        snap = {
            "connected": c is not None,
            "enabled": bool(c and c.enabled),
            "fault": c.fault if c else None,
            "board": s.state_name if s else None,
            "machine": self.machine_pos(),
            "work": self.work_pos(),
            "torch": bool(s and s.torch),
            "moving": bool(c and c.motion_active),
            "jogging": self._jog is not None,
            "run": r.state if r else "idle",
            "running": bool(r and r.running),
            "line": r.line if r else 0,
            "override": self.override,
            "program": self.program["name"] if self.program else None,
        }
        return snap


def preview_paths(prog, arc_step_in=0.01):
    """Toolpath for drawing: list of [kind, line, [x0, y0, x1, y1, ...]] with kind rapid | feed | cut."""
    out, torch = [], False
    for op in prog.ops:
        if isinstance(op, Torch):
            torch = op.on
            continue
        if isinstance(op, Line):
            pts = [op.start, op.end]
        elif isinstance(op, Arc):
            n = max(4, min(720, math.ceil(op.length / arc_step_in)))
            cx, cy = op.center
            r = op.radius
            a0 = math.atan2(op.start[1] - cy, op.start[0] - cx)
            sw = op.sweep
            pts = [(cx + r * math.cos(a0 + sw * k / n), cy + r * math.sin(a0 + sw * k / n)) for k in range(n)] + [op.end]
        else:
            continue
        kind = "rapid" if op.feed is None else ("cut" if torch else "feed")
        out.append([kind, op.line, [round(v, 5) for p in pts for v in p]])
    return out
