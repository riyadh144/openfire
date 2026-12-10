"""Command-line hardware checks for the driver.

  python3 -m crossfire status                     read-only (sends the connect config packet, never enables)
  python3 -m crossfire enable [--zero]            enable for a few seconds, keeping the position unless --zero
  python3 -m crossfire move --dx 0.25 [--dy 0] [--ipm 20]
  python3 -m crossfire square --size 0.5 [--ipm 20]   four queued moves streamed back to back, returns to start
  python3 -m crossfire stop-test                  starts a 1 in move, aborts after 0.3 s, checks it stays enabled
  python3 -m crossfire torch [--seconds 1]        PLASMA CUTTER OFF
  python3 -m crossfire serve [--port 8080]        web interface: open http://localhost:8080
  python3 -m crossfire cam FILE.dxf [-o OUT.ngc] [--kerf 0.06 --feed 60]   DXF -> plasma G-code (needs ezdxf, pyclipper)
  python3 -m crossfire plan FILE.nc               parse + plan only: bounds, warnings, run time (no machine)
  python3 -m crossfire run FILE.nc [--pierce 0.5] run a program; program zero = where the torch is now
                                                  (Ctrl+C = feed hold, then r=resume / a=abort)

Add --sim to any command to run against the simulated board. Ctrl+C sends E-stop.
SAFETY: moves are capped at 2 in and 60 ipm. Keep a hand near the controller power switch.
"""

import argparse
import sys
import time

from .controller import Controller, ControllerError
from .protocol import STEPS_PER_INCH

MAX_DIST_IN, MAX_IPM = 2.0, 60.0


def confirm(args, msg):
    if args.sim or args.yes:
        return
    print("\n" + msg)
    if input("Type YES to continue: ").strip().upper() != "YES":
        sys.exit("Cancelled.")


def check_move_args(args, *dists):
    if not 0 < args.ipm <= MAX_IPM:
        sys.exit(f"--ipm must be in (0, {MAX_IPM}]")
    if any(abs(d) > MAX_DIST_IN for d in dists) or not any(dists):
        sys.exit(f"distances must be non-zero and at most {MAX_DIST_IN} in")


def verdict(ok):
    return "PASS" if ok else "FAIL"


def main():
    ap = argparse.ArgumentParser(prog="python3 -m crossfire", description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--sim", action="store_true", help="use the simulated board")
    ap.add_argument("--backend", default="auto", choices=["auto", "hidraw", "hidapi"])
    ap.add_argument("-v", "--verbose", action="store_true", help="print every OUT packet")
    ap.add_argument("--yes", action="store_true", help="skip the confirmation prompt")
    sub = ap.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("status")
    p.add_argument("--seconds", type=float, default=3)
    p = sub.add_parser("enable")
    p.add_argument("--zero", action="store_true", help="set the position to 0 instead of keeping it")
    p.add_argument("--seconds", type=float, default=2)
    p = sub.add_parser("move")
    p.add_argument("--dx", type=float, default=0.0)
    p.add_argument("--dy", type=float, default=0.0)
    p.add_argument("--ipm", type=float, default=20.0)
    p = sub.add_parser("square")
    p.add_argument("--size", type=float, default=0.5)
    p.add_argument("--ipm", type=float, default=20.0)
    p = sub.add_parser("stop-test")
    p.add_argument("--ipm", type=float, default=20.0)
    p = sub.add_parser("torch")
    p.add_argument("--seconds", type=float, default=1.0)
    for name in ("plan", "run"):
        p = sub.add_parser(name)
        p.add_argument("file")
        p.add_argument("--pierce", type=float, default=0.0, help="pierce delay after M3, seconds")
        p.add_argument("--accel", type=float, default=10.0, help="path acceleration, in/s^2")
        p.add_argument("--rapid", type=float, default=200.0, help="G0 speed, ipm")
        p.add_argument("--dwell-ms", action="store_true", help="read G4 P as milliseconds")
    p = sub.add_parser("cam")
    p.add_argument("file")
    p.add_argument("-o", "--output", help="output G-code file (default: next to the DXF, NAME-cam.ngc)")
    p.add_argument("--kerf", type=float, default=0.06, help="kerf width, inches")
    p.add_argument("--feed", type=float, default=60.0, help="cut feed, ipm")
    p.add_argument("--lead-in", type=float, default=0.15, help="lead-in length, inches")
    p.add_argument("--overcut", type=float, default=0.02, help="overcut, inches")
    p.add_argument("--small-hole", type=float, default=1.0, help="holes up to this diameter (in) are cut slower")
    p.add_argument("--small-hole-pct", type=float, default=60.0, help="feed %% for small holes")
    p.add_argument("--units", default="auto", choices=["auto", "in", "mm", "cm", "ft", "m"])
    p.add_argument("--margin", type=float, default=0.25, help="distance of the cut extents from program zero, inches")
    p.add_argument("--layers", help="comma-separated layers to cut (default: all except sheet/dimension/text-like)")
    p.add_argument("--reverse", action="store_true", help="reverse cut directions")
    p.add_argument("--order", default="nearest", choices=["nearest", "spread"],
                   help="nearest = shortest travel; spread = spread heat over the sheet (less warping, more travel)")
    p.add_argument("--drawing-origin", action="store_true", help="keep the drawing's coordinates instead of lower-left + margin")
    p.add_argument("--bend", default="perforate", choices=["perforate", "ignore"],
                   help="bend lines (layer named bend/fold, or dashed edge-to-edge lines): slots or nothing")
    p.add_argument("--slot", type=float, default=1.0, help="bend perforation slot length, inches")
    p.add_argument("--tab", type=float, default=0.25, help="metal tab between bend slots, inches")
    p.add_argument("--slot-end", type=float, default=0.25, help="metal between the end slots and the part edge, inches")
    p = sub.add_parser("unfold", help="sheet-metal STEP -> flat-pattern DXF (needs FreeCAD + SheetMetal add-on)")
    p.add_argument("file")
    p.add_argument("-o", "--output", help="output DXF (default: next to the STEP, NAME-flat.dxf)")
    p.add_argument("--k-factor", type=float, default=0.44, help="bend K-factor (ANSI); calibrate from a test bend")
    p.add_argument("--face", type=int, help="1-based face to keep flat (default: largest flat face)")
    p.add_argument("--radius", type=float, default=0.0,
                   help="inside bend radius, mm, for parts drawn with sharp corners (default: the thickness)")
    p = sub.add_parser("serve")
    p.add_argument("--host", default="127.0.0.1", help="127.0.0.1 = this computer only; 0.0.0.0 = whole network (no login!)")
    p.add_argument("--port", type=int, default=8080)
    args = ap.parse_args()

    if args.cmd == "serve":
        return serve_cmd(args)
    if args.cmd == "cam":
        return cam_cmd(args)
    if args.cmd == "unfold":
        return unfold_cmd(args)
    if args.cmd in ("plan", "run"):
        return program_cmd(args)

    if args.cmd == "move":
        check_move_args(args, args.dx, args.dy)
        confirm(args, f"Gantry will move dX={args.dx:+.3f} dY={args.dy:+.3f} in at {args.ipm:g} ipm. Plasma cutter OFF?")
    elif args.cmd == "square":
        check_move_args(args, args.size)
        confirm(args, f"Gantry will run a {args.size:g} in square (+X, +Y, -X, -Y) at {args.ipm:g} ipm. Plasma cutter OFF?")
    elif args.cmd == "stop-test":
        check_move_args(args, 1.0)
        confirm(args, f"Gantry will start a +1 in X move at {args.ipm:g} ipm and abort it after 0.3 s. Plasma cutter OFF?")
    elif args.cmd == "torch":
        confirm(args, "The torch relay output will switch ON. PLASMA CUTTER MUST BE OFF.")

    device = None
    if args.sim:
        from .sim import SimDevice
        device = SimDevice()
    log = (lambda b: print("  OUT", b.hex(" "))) if args.verbose else None
    c = Controller(device=device, backend=args.backend, packet_log=log)
    ok = True
    try:
        c.connect()
        print(f"Connected: {c.dev.name} ({c.dev.path})")
        print("Status:", c.status)
        if args.cmd == "status":
            n0, t_end = c.status_count, time.time() + args.seconds
            while time.time() < t_end:
                time.sleep(1)
                print("Status:", c.status)
            print(f"{c.status_count - n0} status reports in {args.seconds:g} s (never enabled).")
            return

        before = dict(c.status.pos)
        zero = getattr(args, "zero", False)
        s = c.enable("zero" if zero else "keep")
        kept = zero or all(s.pos[ax] == before[ax] for ax in ("x", "y", "z"))
        print("Enabled:", s)
        print(f"Position {'set to 0' if zero else 'kept through enable'}: {verdict(kept)}")
        ok &= kept

        if args.cmd == "enable":
            time.sleep(args.seconds)
            print("Status:", c.status)

        elif args.cmd in ("move", "square"):
            start = dict(c.status.pos)
            t0 = time.monotonic()
            if args.cmd == "move":
                n = c.move_rel(args.ipm, x=args.dx, y=args.dy)
                want = {"x": start["x"] + round(args.dx * STEPS_PER_INCH), "y": start["y"] + round(args.dy * STEPS_PER_INCH)}
            else:
                d = args.size
                n = sum(c.move_rel(args.ipm, **m) for m in ({"x": d}, {"y": d}, {"x": -d}, {"y": -d}))
                want = {"x": start["x"], "y": start["y"]}
            print(f"Queued {n} segments ({n * 0.005:.2f} s of motion).")
            peak_lead = 0.0
            while c.motion_active:
                peak_lead = max(peak_lead, c._busy_until - time.monotonic())
                time.sleep(0.01)
            s = c.wait_idle(timeout=5)
            print(f"Done in {time.monotonic() - t0:.2f} s, peak lead {peak_lead * 1000:.0f} ms.")
            print("Status:", s)
            hit = all(s.pos[ax] == v for ax, v in want.items())
            print(f"Expected X={want['x']} Y={want['y']}, got X={s.pos['x']} Y={s.pos['y']}: {verdict(hit)}")
            ok &= hit

        elif args.cmd == "stop-test":
            start = s.pos["x"]
            c.move_rel(args.ipm, x=1.0)
            time.sleep(0.3)
            s = c.stop()
            moved = s.pos["x"] - start
            print(f"Stopped after {moved} steps ({moved / STEPS_PER_INCH:.4f} in) of 12800. Status: {s}")
            time.sleep(0.3)
            still = c.status.pos["x"] == s.pos["x"] and c.status.state == 1
            print(f"Enabled and not moving after stop: {verdict(still)}")
            ok &= still and 0 < moved < 12800

        elif args.cmd == "torch":
            on = c.torch(True)
            print(f"Torch ON confirmed by controller: {verdict(on)}")
            time.sleep(args.seconds)
            off = c.torch(False)
            print(f"Torch OFF confirmed by controller: {verdict(off)}")
            ok &= bool(on and off)
    except KeyboardInterrupt:
        print("\nCtrl+C: E-stop")
        ok = False
    except (ControllerError, OSError, ValueError) as e:
        print(f"\nERROR: {e}")
        ok = False
    finally:
        c.close()
        print("E-stop sent, device closed.")
    sys.exit(0 if ok else 1)


def unfold_cmd(args):
    from .unfold import UnfoldError, step_to_dxf
    with open(args.file, "rb") as f:
        data = f.read()
    try:
        dxf, info = step_to_dxf(data, args.k_factor, args.face, args.file.rsplit("/", 1)[-1], args.radius)
    except UnfoldError as e:
        sys.exit(f"Error: {e}")
    out = args.output or args.file.rsplit(".", 1)[0] + "-flat.dxf"
    with open(out, "wb") as f:
        f.write(dxf)
    print(f"Wrote {out}: flat {info['flat_mm'][0]:g} x {info['flat_mm'][1]:g} mm, thickness {info['thickness_mm']:g} mm, "
          f"K-factor {info['k_factor']:g}, face {info['root_face']} kept flat.")
    cv = info.get("converted")
    if cv:
        print(f"  The model has sharp corners (not sheet metal): converted with inside bend radius {cv['radius_mm']:g} mm, "
              f"{cv['bends']} bends, {cv['rips']} corners ripped, {cv['holes']} holes cut back. "
              f"Outside size kept to within {cv['size_error_mm']:g} mm.")
    for i, b in enumerate(info["bends"], 1):
        print(f"  bend {i}: {b['angle_deg']:g} deg, bend face radius {b['radius_mm']:g} mm")
    print("Bend lines are on layer BEND; `cam` (or the web UI) turns them into perforation slots.")


def cam_cmd(args):
    from .cam import CamError, dxf_to_gcode
    settings = {"kerf_in": args.kerf, "feed_ipm": args.feed, "lead_in_in": args.lead_in, "overcut_in": args.overcut,
                "small_hole_in": args.small_hole, "small_hole_feed_pct": args.small_hole_pct, "units": args.units,
                "margin_in": args.margin, "reverse": args.reverse, "order": args.order,
                "origin": "drawing" if args.drawing_origin else "lower_left", "bend_mode": args.bend,
                "bend_slot_in": args.slot, "bend_tab_in": args.tab, "bend_end_in": args.slot_end}
    if args.layers:
        settings["layers"] = [x.strip() for x in args.layers.split(",")]
    with open(args.file, "rb") as f:
        data = f.read()
    try:
        gcode, r = dxf_to_gcode(data, settings, args.file.rsplit("/", 1)[-1])
    except CamError as e:
        sys.exit(f"CAM error: {e}")
    out = args.output or args.file.rsplit(".", 1)[0] + "-cam.ngc"
    with open(out, "w") as f:
        f.write(gcode)
    x0, y0, x1, y1 = r["extent_in"]
    print(f"{args.file}: units {r['units']}, layers {r['layers_used']} (in file: {r['layers']})")
    print(f"  {r['outlines']} outlines, {r['holes']} holes ({r['small_holes']} small), extent "
          f"X {x0:.3f}..{x1:.3f} Y {y0:.3f}..{y1:.3f} in")
    if r.get("bend_slots"):
        print(f"  {r['bend_lines']} bend line(s) perforated: {r['bend_slots']} slots")
    for w in r["warnings"]:
        print("  warning:", w)
    print(f"Wrote {out}. Check it with: python3 -m crossfire plan {out}")


def serve_cmd(args):
    from .app import SETTINGS_PATH, Machine
    from .transport import open_device
    from .web import WebServer

    if args.sim:
        from .sim import SimDevice
        factory, settings = SimDevice, SETTINGS_PATH.with_name("settings-sim.json")
    else:
        factory, settings = (lambda: open_device(args.backend)), SETTINGS_PATH
    machine = Machine(factory, settings_path=settings).start()
    server = WebServer(machine, args.host, args.port)
    host = "localhost" if args.host in ("127.0.0.1", "localhost") else args.host
    print(f"CrossFire Control{' (SIMULATED board)' if args.sim else ''}: http://{host}:{server.address[1]}/")
    if args.host not in ("127.0.0.1", "localhost", "::1"):
        print("WARNING: reachable from the network with NO login. Anyone who can reach this port can move the machine.")
    try:
        import ezdxf  # noqa: F401
        import pyclipper  # noqa: F401
        print("DXF import: available.")
    except ImportError:
        print("DXF import: NOT available with this Python (no ezdxf/pyclipper). "
              "Start with .venv/bin/python -m crossfire serve to open DXF files.")
    print(f"Settings: {settings}. Ctrl+C to quit (sends E-stop).")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\nShutting down: E-stop.")
    finally:
        server.shutdown()
        machine.shutdown()


def program_cmd(args):
    from .gcode import GCodeError, parse
    from .planner import MachineConfig, plan
    from .runner import ProgramRunner, RunnerError, estimate_seconds

    cfg = MachineConfig(accel_ips2=args.accel, rapid_ipm=args.rapid)
    with open(args.file) as f:
        text = f.read()
    try:
        prog = parse(text, dwell_ms=args.dwell_ms)
    except GCodeError as e:
        sys.exit(f"G-code error, {e}")
    b, st = prog.bounds(), prog.stats()
    print(f"{args.file}: {prog.source_lines} lines, {len(prog.ops)} operations")
    for w in prog.warnings:
        print("  warning:", w)
    if b:
        print(f"  extent X {b[0]:+.3f} .. {b[2]:+.3f} in, Y {b[1]:+.3f} .. {b[3]:+.3f} in "
              f"({b[2] - b[0]:.3f} x {b[3] - b[1]:.3f} in), relative to program zero")
    print(f"  cut {st['cut_in']:.2f} in, rapid {st['rapid_in']:.2f} in, {st['pierces']} pierces, "
          f"about {estimate_seconds(plan(prog, cfg), cfg, args.pierce):.1f} s")
    if args.cmd == "plan":
        return

    confirm(args, "The program will run with program zero at the CURRENT torch position. There are no limit "
                  "switches: check the extent above fits the table from here. Plasma cutter as intended?")
    device = None
    if args.sim:
        from .sim import SimDevice
        device = SimDevice()
    c = Controller(device=device, backend=args.backend)
    ok = False
    try:
        c.connect()
        s = c.enable("keep")
        spi = c.steps_per_inch
        origin = (s.pos["x"] / spi, s.pos["y"] / spi)
        prog = parse(text, start=(0.0, 0.0), dwell_ms=args.dwell_ms)

        def event(kind, info):
            if kind in ("state", "torch", "error"):
                print(f"  [{kind}] {info}")

        r = ProgramRunner(c, prog, origin=origin, cfg=cfg, pierce_delay_s=args.pierce, on_event=event).start()
        t0 = time.monotonic()
        while r.running:
            try:
                while r.running:
                    time.sleep(0.2)
            except KeyboardInterrupt:
                r.hold()
                print("\nFeed hold. Type r + Enter to resume, a + Enter to abort.")
                while True:
                    try:
                        ans = input().strip().lower()
                    except KeyboardInterrupt:
                        ans = "a"
                    if ans in ("r", "a"):
                        break
                if ans == "r":
                    r.resume()
                else:
                    r.abort()
        r.wait()
        print(f"Finished: {r.state} in {time.monotonic() - t0:.1f} s. Status: {c.status}")
        ok = r.state == "done"
    except (RunnerError, ControllerError, OSError) as e:
        print(f"\nERROR: {e}")
    finally:
        c.close()
        print("E-stop sent, device closed.")
    sys.exit(0 if ok else 1)


if __name__ == "__main__":
    main()
