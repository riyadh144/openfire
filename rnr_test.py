#!/usr/bin/env python3
"""
rnr_test.py - talk to the CrossFire Gen 1 controller (RnR ECO Motion 2.0) WITHOUT Mach3.

Purpose: prove the decoded protocol (see PROTOCOL.md) by enabling the machine, making a small
move, toggling the torch output and reading back status and position.

Linux: nothing to install. It talks to /dev/hidraw directly (needs sudo or the udev rule in the README).
Windows/macOS: needs the 'hidapi' package (pip install hidapi; on Windows use Python 3.13 or older).
Close Mach3 first: only one program can own the device. In a VM setup, detach the USB device from the VM.

  python rnr_test.py status                     read-only: connect, show status, never enables
  python rnr_test.py enable                     enable for 3 s, show position, then E-stop
  python rnr_test.py enable --set-x 3200        same, but send X=3200 steps in the 03 09 init packet
  python rnr_test.py move --axis x --dist 0.25  enable, move X +0.25 in at 20 ipm, verify, E-stop
  python rnr_test.py move --axis y --dist -0.25 --ipm 10
  python rnr_test.py torch --seconds 1          toggle the torch relay output (PLASMA CUTTER OFF!)

SAFETY: plasma cutter OFF. Keep a hand near the controller's power switch, since a software
E-stop can't help if the program hangs. Moves are capped at 2 in and 60 ipm.
Ctrl+C at any time sends E-stop.
"""

import argparse
import math
import struct
import sys
import threading
import time

VID, PID = 0xA720, 0xF803
STEPS_PER_INCH = 12800
SEGMENT_S = 0.005            # each motion segment = 5 ms of motion on the board
LEAD_SEGMENTS = 40           # stay at most this many segments (200 ms) ahead of real time
POLL_S = 0.030               # Mach3 polls about every 30 ms
TORCH_BIT = 0x08
MAX_DIST_IN, MAX_IPM = 2.0, 60.0
AXIS_OFFSET = {"x": 9, "y": 13, "z": 17, "a": 21}       # in OUT report 03
POS_OFFSET = {"x": 9, "y": 17, "z": 25, "a": 33}        # in IN report 01: 8-byte fields, decoded as int32 (see below)
INIT_POS_OFFSET = {"x": 5, "y": 9, "z": 13, "a": 17}    # in OUT 03 09 (int32); X/Y/Z confirmed on hardware
STATE = {0: "E-STOP/disabled", 1: "enabled, idle", 2: "jogging", 6: "moving", 7: "finishing move"}

# command bytes (PROTOCOL.md)
R2_ESTOP, R2_ENABLE_A, R2_ENABLE_B, R2_IDLE, R2_MOVING, R2_ESTOP_POLL = 0x01, 0x07, 0x02, 0x03, 0x06, 0x0E
R3_SEGMENT, R3_INIT, R3_CONFIG = 0x04, 0x09, 0x0F


class Status:
    __slots__ = ("t", "state", "ready", "echo_seq", "b5", "pos", "outputs", "raw")

    @classmethod
    def parse(cls, b):
        if len(b) < 49 or b[0] != 0x01:
            return None
        s = cls()
        s.t = time.time()
        s.raw = bytes(b[:49])
        s.state, s.ready = b[1], b[2]
        s.echo_seq = struct.unpack_from("<H", s.raw, 3)[0]
        s.b5 = b[5]
        # 8-byte fields, but a negative position set via 03 09 comes back zero-extended (-640 -> 0x00000000FFFFFD80).
        # Decode the low 4 bytes as signed int32: right either way, and +-167,000 in is plenty.
        s.pos = {ax: struct.unpack_from("<i", s.raw, o)[0] for ax, o in POS_OFFSET.items()}
        s.outputs = b[41]
        return s

    def __str__(self):
        p = self.pos
        return (f"state={self.state} ({STATE.get(self.state, '?')})  ready=0x{self.ready:02x}  "
                f"X={p['x'] / STEPS_PER_INCH:+.4f}in ({p['x']})  Y={p['y'] / STEPS_PER_INCH:+.4f}in ({p['y']})  Z={p['z']}  "
                f"outputs=0x{self.outputs:02x}  echo_seq={self.echo_seq}  b5={self.b5}")


class HidrawDevice:
    """Linux: talk to /dev/hidrawN directly. Standard library only, nothing to install."""

    def __init__(self):
        import glob
        import os
        import select
        self._os, self._select = os, select
        want = f"HID_ID=0003:{VID:08X}:{PID:08X}"
        self.path, self.name = None, "?"
        for uevent in sorted(glob.glob("/sys/class/hidraw/hidraw*/device/uevent")):
            try:
                text = open(uevent).read()
            except OSError:
                continue
            if want in text.upper():
                node = next(part for part in uevent.split("/") if part.startswith("hidraw") and part[6:].isdigit())
                self.path = "/dev/" + node
                for line in text.splitlines():
                    if line.startswith("HID_NAME="):
                        self.name = line[9:]
                break
        if not self.path:
            raise OSError(f"no /dev/hidraw device with USB ID {VID:04X}:{PID:04X} found")
        try:
            self.fd = os.open(self.path, os.O_RDWR)
        except PermissionError:
            raise OSError(f"permission denied on {self.path} (use sudo, or add the udev rule from the README)")

    def write(self, data):
        return self._os.write(self.fd, data)

    def read(self, timeout_ms):
        r, _, _ = self._select.select([self.fd], [], [], timeout_ms / 1000)
        return self._os.read(self.fd, 64) if r else b""

    def close(self):
        self._os.close(self.fd)


class HidapiDevice:
    """Any OS with the 'hidapi' Python package installed (pip install hidapi)."""

    def __init__(self):
        import hid
        self.dev = hid.device()
        self.dev.open(VID, PID)
        self.dev.set_nonblocking(False)
        self.name = f"{self.dev.get_manufacturer_string()} / {self.dev.get_product_string()}"
        self.path = "hidapi"

    def write(self, data):
        return self.dev.write(data)

    def read(self, timeout_ms):
        return bytes(self.dev.read(64, timeout_ms))

    def close(self):
        self.dev.close()


def open_device(backend="auto"):
    errors = []
    order = {"auto": ["hidraw", "hidapi"] if sys.platform.startswith("linux") else ["hidapi"],
             "hidraw": ["hidraw"], "hidapi": ["hidapi"]}[backend]
    for b in order:
        try:
            return HidrawDevice() if b == "hidraw" else HidapiDevice()
        except ImportError:
            errors.append("hidapi: Python package not installed (pip install hidapi)")
        except OSError as e:
            errors.append(f"{b}: {e}")
    sys.exit(f"Could not open the controller {VID:04X}:{PID:04X}:\n  " + "\n  ".join(errors) +
             "\n  - Is it plugged in and powered? Is Mach3 closed?"
             "\n  - VM setup: detach the USB device from the VM so Linux can see it (check with: lsusb | grep -i a720)")


class RNR:
    def __init__(self, verbose=False, backend="auto"):
        self.dev = open_device(backend)
        print(f"Opened: {self.dev.name}  ({self.dev.path})")
        self.verbose = verbose
        self.seq = 0
        self.lock = threading.Lock()
        self.outputs = 0
        self.poll_mode = "estop"
        self.status = None
        self.status_count = 0
        self.running = True
        self.reader = threading.Thread(target=self._read_loop, daemon=True)
        self.poller = threading.Thread(target=self._poll_loop, daemon=True)

    # ------------------------------------------------------------------ low level
    def _send(self, rid, cmd, fill=None):
        buf = bytearray(9 if rid == 2 else 27)
        buf[0], buf[1] = rid, cmd
        with self.lock:
            self.seq = (self.seq + 1) & 0xFFFF
            struct.pack_into("<H", buf, 3, self.seq)
            if fill:
                for off, data in fill.items():
                    buf[off:off + len(data)] = data
            n = self.dev.write(bytes(buf))
        if self.verbose:
            print("  OUT", buf.hex(" "))
        if n < 0:
            raise IOError("HID write failed")
        return buf

    def _poll(self, cmd):
        fill = {5: bytes([self.outputs])}
        if cmd == R2_ESTOP_POLL:
            fill[7] = b"\x05"
        self._send(2, cmd, fill)

    def _read_loop(self):
        while self.running:
            try:
                data = self.dev.read(100)
            except OSError:
                break
            if data:
                s = Status.parse(data)
                if s:
                    self.status = s
                    self.status_count += 1

    def _poll_loop(self):
        while self.running:
            mode = self.poll_mode
            if mode == "estop":
                self._poll(R2_ESTOP_POLL)
                self._poll(R2_IDLE)
            elif mode == "idle":
                self._poll(R2_IDLE)
            elif mode == "moving":
                self._poll(R2_MOVING)
            time.sleep(POLL_S)

    # ------------------------------------------------------------------ high level
    def start(self):
        self.reader.start()
        self._send(3, R3_CONFIG, {16: b"\x64\x05"})       # same config packet Mach3 sends at start
        self.poller.start()
        if not self.wait(lambda s: s is not None, 2.0):
            raise RuntimeError("No status reports from the controller.")

    def wait(self, cond, timeout):
        end = time.time() + timeout
        while time.time() < end:
            if cond(self.status):
                return True
            time.sleep(0.01)
        return False

    def enable(self, set_pos=None):
        """Replays the RESET sequence Mach3 uses: 02 07, 02 02, 03 09, 03 0f.

        set_pos: optional {axis: steps} for the 03 09 packet: int32 X @ 5, Y @ 9, Z @ 13, A @ 17.
        Hardware showed that 03 09 sets the position counters (zeros reset them, and byte 9 lands in Y)."""
        fill = {21: b"\x0f"}
        for ax, steps in (set_pos or {}).items():
            fill[INIT_POS_OFFSET[ax]] = struct.pack("<i", steps)
        self.poll_mode = "pause"
        time.sleep(POLL_S)
        self._send(2, R2_ENABLE_A)
        self._send(2, R2_ENABLE_B)
        self._send(3, R3_INIT, fill)
        self._send(3, R3_CONFIG, {16: b"\x64\x05"})
        self.poll_mode = "idle"
        if not self.wait(lambda s: s and s.state == 1, 2.0):
            raise RuntimeError(f"Controller did not enable. Last status: {self.status}")

    def estop(self):
        self.outputs = 0
        try:
            self._send(2, R2_ESTOP)
        except Exception:
            pass
        self.poll_mode = "estop"

    def close(self):
        self.estop()
        time.sleep(0.2)
        self.running = False
        time.sleep(0.15)
        try:
            self.dev.close()
        except Exception:
            pass

    def move(self, axis, steps, ipm, accel_ips2=10.0):
        """Planned move: trapezoid profile cut into 5 ms segments, streamed with a small lead."""
        segs = profile(steps, ipm * STEPS_PER_INCH / 60.0, accel_ips2 * STEPS_PER_INCH)
        off = AXIS_OFFSET[axis]
        self.poll_mode = "moving"
        t0 = time.time()
        last_poll = 0.0
        for i, n in enumerate(segs):
            # do not run more than LEAD_SEGMENTS ahead of where the board should be
            while i - (time.time() - t0) / SEGMENT_S > LEAD_SEGMENTS:
                time.sleep(0.001)
            if self.status and self.status.state == 0:
                raise RuntimeError("Controller went to E-stop during the move.")
            self._send(3, R3_SEGMENT, {off: struct.pack("<i", n)})
            if time.time() - last_poll > POLL_S:
                self._poll(R2_MOVING)
                last_poll = time.time()
        expected = len(segs) * SEGMENT_S
        self.wait(lambda s: s and s.state == 1 and time.time() - t0 > expected, expected + 3.0)
        self.poll_mode = "idle"
        return segs


def profile(dist_steps, vmax, accel):
    """Integer step counts per 5 ms segment for a trapezoid move; sums exactly to dist_steps."""
    sign = 1 if dist_steps >= 0 else -1
    d = abs(dist_steps)
    if d == 0:
        return []
    t_acc = vmax / accel
    d_acc = 0.5 * accel * t_acc ** 2
    if 2 * d_acc > d:                      # triangle profile: never reaches vmax
        t_acc = math.sqrt(d / accel)
        vmax = accel * t_acc
        d_acc = d / 2
    t_cruise = (d - 2 * d_acc) / vmax
    total = 2 * t_acc + t_cruise

    def pos(t):
        if t <= t_acc:
            return 0.5 * accel * t * t
        if t <= t_acc + t_cruise:
            return d_acc + vmax * (t - t_acc)
        td = total - t
        return d - 0.5 * accel * max(td, 0) ** 2

    n = max(1, math.ceil(total / SEGMENT_S))
    out, prev = [], 0
    for k in range(1, n + 1):
        p = d if k == n else round(pos(k * SEGMENT_S))
        out.append(sign * (p - prev))
        prev = p
    return out


# ---------------------------------------------------------------------- commands
def confirm(msg):
    print("\n" + msg)
    if input("Type YES to continue: ").strip().upper() != "YES":
        sys.exit("Cancelled.")


def run(args):
    if args.cmd == "move":
        if args.axis not in ("x", "y"):
            sys.exit("Only x and y are tested so far.")
        if not 0 < abs(args.dist) <= MAX_DIST_IN:
            sys.exit(f"--dist must be between 0 and {MAX_DIST_IN} in (sign = direction).")
        if not 0 < args.ipm <= MAX_IPM:
            sys.exit(f"--ipm must be between 0 and {MAX_IPM}.")
        confirm(f"The {args.axis.upper()} axis will move {args.dist:+.3f} in at {args.ipm:g} ipm.\n"
                "Plasma cutter OFF, path clear, hand near the controller power switch.")
    if args.cmd == "torch":
        confirm("The torch relay output will switch ON. The PLASMA CUTTER MUST BE SWITCHED OFF.")

    r = RNR(verbose=args.verbose, backend=args.backend)
    try:
        r.start()
        print("Status:", r.status)
        if args.cmd == "status":
            t_end = time.time() + args.seconds
            n0 = r.status_count
            while time.time() < t_end:
                time.sleep(1.0)
                print("Status:", r.status)
            print(f"{r.status_count - n0} status reports in {args.seconds:g} s. Read-only test done (never enabled).")
            return

        set_pos = {}
        if args.cmd == "enable":
            set_pos = {ax: v for ax, v in (("x", args.set_x), ("y", args.set_y), ("z", args.set_z)) if v is not None}
        print("Enabling..." + (f" (03 09 position: {set_pos})" if set_pos else ""))
        r.enable(set_pos)
        print("Enabled:", r.status)

        if args.cmd == "enable":
            time.sleep(3)
            print("Status:", r.status)
            for ax, want in set_pos.items():
                got = r.status.pos[ax]
                print(f"{ax.upper()}: sent {want} in 03 09, controller reports {got} -> " +
                      ("PASS: 03 09 sets the position." if got == want else "MISMATCH."))

        elif args.cmd == "move":
            steps = round(args.dist * STEPS_PER_INCH)
            before = r.status.pos[args.axis]
            segs = r.move(args.axis, steps, args.ipm)
            time.sleep(0.3)
            after = r.status.pos[args.axis]
            moved = after - before
            print(f"Sent {len(segs)} segments ({sum(segs)} steps, peak {max(abs(s) for s in segs)}/segment).")
            print(f"Controller reports {moved} steps moved ({moved / STEPS_PER_INCH:+.4f} in).")
            print("PASS: position matches." if moved == steps else
                  "MISMATCH: reported movement differs from what was sent.")
            print("Status:", r.status)

        elif args.cmd == "torch":
            r.outputs = TORCH_BIT
            ok = r.wait(lambda s: s and s.outputs & TORCH_BIT, 1.0)
            print("Torch output ON " + ("(controller confirmed)" if ok else "(NOT confirmed by controller)"))
            time.sleep(args.seconds)
            r.outputs = 0
            ok = r.wait(lambda s: s and not s.outputs & TORCH_BIT, 1.0)
            print("Torch output OFF " + ("(controller confirmed)" if ok else "(NOT confirmed by controller)"))
    except KeyboardInterrupt:
        print("\nCtrl+C - E-stop!")
    except Exception as e:
        print(f"\nERROR: {e}")
    finally:
        r.close()
        print("E-stop sent, device closed.")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("-v", "--verbose", action="store_true", help="print every OUT packet")
    ap.add_argument("--backend", default="auto", choices=["auto", "hidraw", "hidapi"], help="USB access method")
    sub = ap.add_subparsers(dest="cmd", required=True)
    s = sub.add_parser("status")
    s.add_argument("--seconds", type=float, default=5)
    e = sub.add_parser("enable")
    e.add_argument("--set-x", type=int, help="X position in steps to send in the 03 09 init packet")
    e.add_argument("--set-y", type=int, help="Y position in steps to send in the 03 09 init packet")
    e.add_argument("--set-z", type=int, help="Z position in steps to send in the 03 09 init packet")
    m = sub.add_parser("move")
    m.add_argument("--axis", default="x", choices=["x", "y"])
    m.add_argument("--dist", type=float, default=0.25, help="inches, sign = direction (default 0.25)")
    m.add_argument("--ipm", type=float, default=20, help="feed in inches/minute (default 20)")
    t = sub.add_parser("torch")
    t.add_argument("--seconds", type=float, default=1)
    run(ap.parse_args())


if __name__ == "__main__":
    main()
