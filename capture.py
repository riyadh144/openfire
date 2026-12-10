#!/usr/bin/env python3
"""
capture.py - guided USB capture of the Langmuir CrossFire Gen 1 (Mach3) motion controller.

Runs on the Windows PC that drives the CrossFire with Mach3.

Needs:
  * USBPcap  (https://desowin.org/usbpcap/ - also offered as an option in the Wireshark installer)
  * Python 3.8+  (standard library only, nothing to pip install)
  * An Administrator terminal (USBPcap needs admin rights)

Commands:
  python capture.py identify   find the controller's USB VID/PID (unplug / replug test)
  python capture.py run        guided capture session: you do each action in Mach3,
                               the script records USB traffic and timestamps every step
  python capture.py gcode      just write the small test G-code programs

Output goes to  captures/<date_time>/ :
  hub_USBPcapN.pcap   raw USB traffic per root hub (opens in Wireshark too)
  markers.jsonl       start/end time + notes for every step
  session.json        session info (target VID/PID, steps, files)
  mach3_files/        copies of the CrossFire Mach3 plugin DLL and profile (for later study)
  gcode/              the test programs used during the session
"""

import argparse
import ctypes
import datetime as dt
import glob
import hashlib
import json
import os
import re
import shutil
import signal
import subprocess
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
CAPTURES = HERE / "captures"
TARGET_FILE = CAPTURES / "target.json"

USBPCAP_CANDIDATES = [
    r"C:\Program Files\USBPcap\USBPcapCMD.exe",
    r"C:\Program Files (x86)\USBPcap\USBPcapCMD.exe",
]
MACH3_DIRS = [r"C:\Mach3", r"C:\Program Files\Mach3", r"C:\Program Files (x86)\Mach3"]

# --------------------------------------------------------------------------------------
# The test plan. Each step = one clearly separated action, so the analyzer can line up
# "what you did" with "what went over the wire". Order matters a little: early steps
# capture connection / init, later ones motion and I/O.
# --------------------------------------------------------------------------------------
STEPS = [
    ("plug_in",          "Unplug the CrossFire USB cable, wait 3 s, plug it back in. Wait 5 s."),
    ("mach3_start",      "Start Mach3 with the CrossFire profile. Wait until it is fully loaded."),
    ("idle_estop",       "Leave Mach3 in E-stop / RESET-blinking state. Touch nothing for 10 s."),
    ("reset_enable",     "Click RESET once so the machine is enabled. Wait 5 s."),
    ("idle_enabled",     "Touch nothing for 10 s (captures the idle 'heartbeat')."),
    ("jog_xp_slow",      "Set jog rate to ~10 %. HOLD jog X+ for about 2 s, release, wait 2 s."),
    ("jog_xm_slow",      "Same jog rate. HOLD jog X- for about 2 s, release, wait 2 s."),
    ("jog_yp_slow",      "HOLD jog Y+ for about 2 s, release, wait 2 s."),
    ("jog_ym_slow",      "HOLD jog Y- for about 2 s, release, wait 2 s."),
    ("jog_xp_fast",      "Set jog rate to 100 %. HOLD jog X+ for about 1 s, release, wait 2 s."),
    ("jog_xm_fast",      "Jog rate 100 %. HOLD jog X- for about 1 s, release, wait 2 s."),
    ("step_xp_1in",      "Switch jog mode to STEP, increment 1.0 in (or 25 mm). Press X+ ONCE. Wait for it to stop. Note the units you used."),
    ("step_xp_0p1in",    "Step increment 0.1 in (or 2.5 mm). Press X+ ONCE. Wait 2 s."),
    ("step_yp_1in",      "Step increment 1.0 in (or 25 mm). Press Y+ ONCE. Wait for it to stop."),
    ("dro_zero",         "Click Zero X, then Zero Y on the DRO. Wait 2 s."),
    ("torch_on",         "PLASMA CUTTER MUST BE SWITCHED OFF. In MDI type  M3  and press Enter. Wait 3 s. (Listen for the relay click.)"),
    ("torch_off",        "In MDI type  M5  and press Enter. Wait 3 s."),
    ("mdi_rapid",        "In MDI type  G20 G90 G0 X1 Y1  and press Enter. Wait until the move ends + 2 s."),
    ("mdi_feed",         "In MDI type  G1 X2 Y1 F30  and press Enter. Wait until the move ends + 2 s."),
    ("mdi_home_xy",      "In MDI type  G0 X0 Y0  and press Enter. Wait until the move ends + 2 s."),
    ("run_square",       "Load gcode/square_1in.nc (plasma OFF). Press Cycle Start. Wait until it finishes + 2 s."),
    ("run_circle",       "Load gcode/circle_1in.nc. Press Cycle Start. Wait until it finishes + 2 s."),
    ("feed_hold",        "Load gcode/long_lines.nc. Cycle Start, after ~3 s press FEED HOLD, wait 3 s, press Cycle Start, let it finish."),
    ("stop_midprogram",  "Load gcode/long_lines.nc. Cycle Start, after ~3 s press STOP. Wait 3 s. Then MDI  G0 X0 Y0."),
    ("estop_idle",       "Click the Mach3 RESET button (goes into E-stop) while idle. Wait 3 s. Click RESET again to re-enable. Wait 3 s."),
    ("estop_moving",     "Start a slow jog X+ and while it moves click RESET (E-stop). Wait 3 s. Re-enable with RESET."),
    ("mach3_close",      "Close Mach3. Wait 5 s."),
    ("unplug",           "Unplug the CrossFire USB cable. Wait 3 s."),
]

GCODE = {
    "square_1in.nc": """(CrossFire capture test - 1 inch square. PLASMA CUTTER OFF!)
G20 G90 G17
G0 X0 Y0
M3
G1 X1 Y0 F40
G1 X1 Y1
G1 X0 Y1
G1 X0 Y0
M5
G0 X0 Y0
M30
""",
    "circle_1in.nc": """(CrossFire capture test - 1 inch circle, clockwise arc. PLASMA CUTTER OFF!)
G20 G90 G17
G0 X1 Y0.5
M3
G2 X1 Y0.5 I-0.5 J0 F40
M5
G0 X0 Y0
M30
""",
    "long_lines.nc": """(CrossFire capture test - slow back-and-forth lines for feed hold / stop. PLASMA CUTTER OFF!)
G20 G90 G17
G0 X0 Y0
M3
G1 X3 Y0 F20
G1 X3 Y0.5
G1 X0 Y0.5
G1 X0 Y1
G1 X3 Y1
M5
G0 X0 Y0
M30
""",
}


# ----------------------------------------------------------------------------- helpers
def die(msg):
    print(f"\nERROR: {msg}")
    sys.exit(1)


def is_admin():
    try:
        return bool(ctypes.windll.shell32.IsUserAnAdmin())
    except Exception:
        return False


def find_usbpcap(user_path=None):
    for p in ([user_path] if user_path else []) + USBPCAP_CANDIDATES:
        if p and Path(p).is_file():
            return p
    w = shutil.which("USBPcapCMD.exe") or shutil.which("USBPcapCMD")
    return w


def list_interfaces(usbpcap):
    """Ask USBPcapCMD for its root-hub filter devices (\\\\.\\USBPcap1, ...)."""
    try:
        out = subprocess.run([usbpcap, "--extcap-interfaces"], capture_output=True,
                             text=True, timeout=15).stdout
        found = re.findall(r"interface \{value=([^}]+)\}", out)
        if found:
            return found
    except Exception:
        pass
    # Fallback: just try the usual names; dead ones exit immediately and are dropped.
    return [rf"\\.\USBPcap{i}" for i in range(1, 9)]


def sha256(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def write_gcode(folder):
    folder.mkdir(parents=True, exist_ok=True)
    for name, text in GCODE.items():
        (folder / name).write_text(text)
    return folder


def copy_mach3_files(dest):
    """Copy the CrossFire plugin DLL + profile, so they can be studied later (e.g. in Ghidra)."""
    copied = []
    for d in MACH3_DIRS:
        patterns = [os.path.join(d, "Plugins", "*CrossFire*.dll"),
                    os.path.join(d, "Plugins", "*Crossfire*.dll"),
                    os.path.join(d, "*CrossFire*.xml"),
                    os.path.join(d, "*Crossfire*.xml")]
        for pat in patterns:
            for f in glob.glob(pat):
                dest.mkdir(parents=True, exist_ok=True)
                target = dest / Path(f).name
                if not target.exists():
                    shutil.copy2(f, target)
                    copied.append({"source": f, "file": target.name, "sha256": sha256(target)})
    return copied


def pnp_usb_devices():
    """Present USB devices via PowerShell: list of dicts with FriendlyName/InstanceId/Class."""
    ps = ("Get-PnpDevice -PresentOnly | Where-Object { $_.InstanceId -match '^USB\\\\VID_' } | "
          "Select-Object FriendlyName, InstanceId, Class, Status | ConvertTo-Json -Compress")
    r = subprocess.run(["powershell", "-NoProfile", "-Command", ps],
                       capture_output=True, text=True, timeout=60)
    if r.returncode != 0 or not r.stdout.strip():
        die("PowerShell Get-PnpDevice failed:\n" + r.stderr)
    data = json.loads(r.stdout)
    return data if isinstance(data, list) else [data]


def vidpid(instance_id):
    m = re.search(r"VID_([0-9A-Fa-f]{4})&PID_([0-9A-Fa-f]{4})", instance_id or "")
    return (m.group(1).upper(), m.group(2).upper()) if m else None


# ----------------------------------------------------------------------------- identify
def cmd_identify(args):
    if os.name != "nt":
        die("identify must run on the Windows PC connected to the CrossFire.")
    input("\nMake sure the CrossFire is powered and its USB cable is PLUGGED IN. Press Enter...")
    before = {d["InstanceId"]: d for d in pnp_usb_devices()}
    input("Now UNPLUG the CrossFire USB cable, wait ~5 s, then press Enter...")
    after = {d["InstanceId"]: d for d in pnp_usb_devices()}
    gone = [before[k] for k in before if k not in after]
    if not gone:
        die("No USB device disappeared. Was the cable really unplugged? Try again.")
    print("\nThese devices disappeared when you unplugged the CrossFire:")
    ids = []
    for d in gone:
        vp = vidpid(d["InstanceId"])
        print(f"  {d.get('FriendlyName')!s:40}  class={d.get('Class')!s:12}  {d['InstanceId']}")
        if vp and vp not in ids:
            ids.append(vp)
    input("\nPlug the cable back in, wait ~5 s, press Enter...")
    back = {d["InstanceId"] for d in pnp_usb_devices()}
    ok = all(d["InstanceId"] in back for d in gone)
    print("Re-detected OK." if ok else "Warning: not all devices came back - check the cable.")
    if not ids:
        die("Could not read a VID/PID from the device IDs.")
    vid, pid = ids[0]
    CAPTURES.mkdir(exist_ok=True)
    TARGET_FILE.write_text(json.dumps({"vid": vid, "pid": pid, "all_vid_pid": ids,
                                       "devices": gone}, indent=2))
    print(f"\nCrossFire controller: VID=0x{vid}  PID=0x{pid}   (saved to {TARGET_FILE})")


# ----------------------------------------------------------------------------- capture
class Captures:
    def __init__(self, usbpcap, session, snaplen=65535):
        self.usbpcap, self.session, self.snaplen = usbpcap, session, snaplen
        self.procs = []

    def start(self):
        for iface in list_interfaces(self.usbpcap):
            name = iface.split("\\")[-1]
            out = self.session / f"hub_{name}.pcap"
            log = open(self.session / f"hub_{name}.log", "w")
            cmd = [self.usbpcap, "-d", iface, "-o", str(out), "-A",
                   "--inject-descriptors", "-s", str(self.snaplen), "-b", str(4 * 1024 * 1024)]
            p = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
                                 creationflags=subprocess.CREATE_NEW_PROCESS_GROUP)
            self.procs.append((iface, out, p, log))
        time.sleep(2.0)
        alive = []
        for iface, out, p, log in self.procs:
            if p.poll() is None:
                alive.append((iface, out, p, log))
            else:
                log.close()
                try:
                    if out.exists() and out.stat().st_size <= 24:
                        out.unlink()
                except OSError:
                    pass
        self.procs = alive
        return [i for i, *_ in self.procs]

    def stop(self):
        for iface, out, p, log in self.procs:
            if p.poll() is None:
                try:
                    p.send_signal(signal.CTRL_BREAK_EVENT)  # lets USBPcapCMD flush the file
                    p.wait(timeout=5)
                except Exception:
                    pass
            if p.poll() is None:
                p.terminate()
                try:
                    p.wait(timeout=5)
                except Exception:
                    p.kill()
            log.close()


class Markers:
    def __init__(self, path):
        self.f = open(path, "a", encoding="utf-8")

    def write(self, **kw):
        kw["t"] = time.time()
        kw["iso"] = dt.datetime.now().isoformat(timespec="milliseconds")
        self.f.write(json.dumps(kw) + "\n")
        self.f.flush()

    def close(self):
        self.f.close()


def ask(prompt):
    try:
        return input(prompt).strip()
    except EOFError:
        return "quit"


def run_step(markers, idx, total, label, text, attempt):
    print("\n" + "=" * 78)
    print(f" Step {idx}/{total}: {label}" + (f"   (attempt {attempt})" if attempt > 1 else ""))
    print("-" * 78)
    print(" " + text)
    print("=" * 78)
    a = ask(" Press Enter to START  (or type 'skip' / 'quit'): ").lower()
    if a in ("skip", "quit"):
        return a
    markers.write(event="start", step=idx, label=label, attempt=attempt)
    note = ask(" >> Recording. Do the action now. Press Enter when DONE "
               "(type a note first if anything was odd): ")
    markers.write(event="end", step=idx, label=label, attempt=attempt, note=note)
    a = ask(" Enter = next step,  r = redo this step: ").lower()
    return "redo" if a == "r" else "done"


def cmd_run(args):
    if os.name != "nt":
        die("run must be started on the Windows PC connected to the CrossFire.")
    if not is_admin():
        die("Please run this from an Administrator terminal (USBPcap needs admin rights).")
    usbpcap = find_usbpcap(args.usbpcap)
    if not usbpcap:
        die("USBPcapCMD.exe not found. Install USBPcap (it is an option in the Wireshark installer), "
            "reboot, or pass --usbpcap \"C:\\path\\to\\USBPcapCMD.exe\".")

    target = json.loads(TARGET_FILE.read_text()) if TARGET_FILE.exists() else None
    if not target:
        print("Note: no target VID/PID yet. Running 'python capture.py identify' first is recommended,\n"
              "      but the capture still works - the analyzer can pick the device later.")

    session = CAPTURES / dt.datetime.now().strftime("%Y%m%d_%H%M%S")
    session.mkdir(parents=True)
    gdir = write_gcode(session / "gcode")
    mach3 = copy_mach3_files(session / "mach3_files")

    print(f"\nSession folder : {session}")
    print(f"Test programs  : {gdir}")
    print(f"Mach3 files    : {', '.join(m['file'] for m in mach3) or 'none found (that is OK)'}")
    print("\nSAFETY: switch the PLASMA CUTTER OFF for the whole session. The torch signal is still")
    print("        recorded, but no arc. The gantry WILL move - keep hands clear, E-stop in reach.")
    print("        Before the first move, park the torch so +3 in in X and +1 in in Y is free.")

    steps = STEPS
    if args.only:
        wanted = set(args.only.split(","))
        steps = [s for s in STEPS if s[0] in wanted]

    caps = Captures(usbpcap, session)
    hubs = caps.start()
    if not hubs:
        die(f"No USBPcap capture could start. See the hub_*.log files in {session}.")
    print(f"\nCapturing on: {', '.join(hubs)}")

    markers = Markers(session / "markers.jsonl")
    markers.write(event="session_start", hubs=hubs)
    done = []
    try:
        i = 0
        attempt = 1
        while i < len(steps):
            label, text = steps[i]
            r = run_step(markers, i + 1, len(steps), label, text, attempt)
            if r == "quit":
                break
            if r == "redo":
                attempt += 1
                continue
            if r == "done":
                done.append(label)
            i += 1
            attempt = 1
        # free-form extra steps
        while True:
            label = ask("\nExtra step? Type a short label (e.g. 'jog_x_plus_50pct'), or Enter to finish: ")
            if not label or label.lower() == "quit":
                break
            label = re.sub(r"[^A-Za-z0-9_\-]+", "_", label)
            text = ask("Describe what you will do (saved with the step): ")
            markers.write(event="start", step=0, label=label, attempt=1, description=text)
            note = ask(" >> Recording. Do it now, Enter when DONE (optional note): ")
            markers.write(event="end", step=0, label=label, attempt=1, note=note)
            done.append(label)
    except KeyboardInterrupt:
        print("\nInterrupted - saving what we have.")
    finally:
        markers.write(event="session_end")
        markers.close()
        print("\nStopping capture (flushing files)...")
        time.sleep(2.0)
        caps.stop()

    files = []
    for f in sorted(session.glob("hub_*.pcap")):
        files.append({"file": f.name, "bytes": f.stat().st_size})
    info = {
        "created": dt.datetime.now().isoformat(timespec="seconds"),
        "target": target, "usbpcap": usbpcap, "hubs": hubs, "pcaps": files,
        "steps_done": done, "mach3_files": mach3,
        "python": sys.version, "platform": sys.platform,
    }
    (session / "session.json").write_text(json.dumps(info, indent=2))

    print("\nCapture files:")
    for f in files:
        print(f"  {f['file']:28} {f['bytes']:>12,} bytes")
    print(f"\nDone. Next:  python analyze.py \"{session}\" devices")
    print("Then zip the whole session folder - that is everything needed for decoding.")


def cmd_gcode(args):
    out = write_gcode(Path(args.out))
    print(f"Wrote {', '.join(GCODE)} to {out}")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("identify", help="find the controller VID/PID by unplugging it")
    r = sub.add_parser("run", help="guided capture session")
    r.add_argument("--usbpcap", help="path to USBPcapCMD.exe if not in the default place")
    r.add_argument("--only", help="comma-separated step labels to run (e.g. jog_xp_slow,torch_on)")
    g = sub.add_parser("gcode", help="write the test G-code programs")
    g.add_argument("--out", default="gcode")
    sub.add_parser("steps", help="print the test plan")
    args = ap.parse_args()
    if args.cmd == "identify":
        cmd_identify(args)
    elif args.cmd == "run":
        cmd_run(args)
    elif args.cmd == "gcode":
        cmd_gcode(args)
    elif args.cmd == "steps":
        for i, (label, text) in enumerate(STEPS, 1):
            print(f"{i:2}. {label:16} {text}")


if __name__ == "__main__":
    main()
