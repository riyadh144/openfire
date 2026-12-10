"""USB access to the controller. It is a HID device: 64-byte interrupt reports, report id first.

A device object only needs write(bytes) -> int, read(timeout_ms) -> bytes (b"" on timeout) and close().
sim.SimDevice implements the same interface.
"""

import glob
import os
import select
import sys

from .protocol import PID, VID


class HidrawDevice:
    """Linux: /dev/hidrawN directly. Standard library only."""

    def __init__(self):
        want = f"HID_ID=0003:{VID:08X}:{PID:08X}"
        self.path, self.name = None, "?"
        for uevent in sorted(glob.glob("/sys/class/hidraw/hidraw*/device/uevent")):
            try:
                with open(uevent) as f:
                    text = f.read()
            except OSError:
                continue
            if want in text.upper():
                node = next(p for p in uevent.split("/") if p.startswith("hidraw") and p[6:].isdigit())
                self.path = "/dev/" + node
                for line in text.splitlines():
                    if line.startswith("HID_NAME="):
                        self.name = line[9:]
                break
        if not self.path:
            raise OSError(f"no /dev/hidraw device with USB ID {VID:04X}:{PID:04X}")
        try:
            self.fd = os.open(self.path, os.O_RDWR)
        except PermissionError:
            raise OSError(f"permission denied on {self.path} (add the udev rule from the README, or use sudo)")

    def write(self, data):
        return os.write(self.fd, data)

    def read(self, timeout_ms):
        r, _, _ = select.select([self.fd], [], [], timeout_ms / 1000)
        return os.read(self.fd, 64) if r else b""

    def close(self):
        os.close(self.fd)


class HidapiDevice:
    """Any OS with the 'hidapi' package (pip install hidapi)."""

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
    """Open the controller. backend: auto | hidraw | hidapi | sim."""
    if backend == "sim":
        from .sim import SimDevice
        return SimDevice()
    order = {"auto": ["hidraw", "hidapi"] if sys.platform.startswith("linux") else ["hidapi"],
             "hidraw": ["hidraw"], "hidapi": ["hidapi"]}[backend]
    errors = []
    for b in order:
        try:
            return HidrawDevice() if b == "hidraw" else HidapiDevice()
        except ImportError:
            errors.append("hidapi: Python package not installed (pip install hidapi)")
        except OSError as e:
            errors.append(f"{b}: {e}")
    raise OSError(f"could not open the controller {VID:04X}:{PID:04X}: " + "; ".join(errors) +
                  ". Is it plugged in and powered, with Mach3 closed and the USB device not attached to a VM?")
