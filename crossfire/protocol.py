"""Packet formats for the RnR ECO Motion 2.0 controller in the CrossFire Gen 1.

Pure functions only (no I/O), so they can be unit-tested. See PROTOCOL.md for how each field was found.
All multi-byte values are little-endian. Packet builders leave the sequence number at 0;
Controller stamps it right before sending.
"""

import struct
import time
from dataclasses import dataclass

VID, PID = 0xA720, 0xF803
STEPS_PER_INCH = 12800
SEGMENT_S = 0.005                 # every motion segment is 5 ms of motion on the board
MAX_STEPS_PER_SEGMENT = 400       # 375 ipm; Mach3 rapids peaked at 320 (300 ipm)
TORCH_BIT = 0x08                  # byte 5 of every report-02 packet, echoed in status byte 41

AXES = ("x", "y", "z", "a")
SEGMENT_OFFSET = {"x": 9, "y": 13, "z": 17, "a": 21}      # int32 steps in 03 04 / 03 05
INIT_OFFSET = {"x": 5, "y": 9, "z": 13, "a": 17}          # int32 position in 03 09 (X/Y/Z confirmed)
STATUS_POS_OFFSET = {"x": 9, "y": 17, "z": 25, "a": 33}   # 8-byte fields in status, decode as int32
INIT_AXIS_MASK = 0x0F                                     # byte 21 of 03 09 (meaning not confirmed)
CONFIG_VALUE = b"\x64\x05"                                # bytes 16-17 of 03 0f (0x0564, meaning unknown)

# report 02 (9 bytes): control / poll
ESTOP, ENABLE_B, POLL_IDLE, POLL_MOVING, ENABLE_A = 0x01, 0x02, 0x03, 0x06, 0x07
STOP, JOG_START, POLL_ESTOP, JOG_END = 0x08, 0x0A, 0x0E, 0x10
# report 03 (27 bytes): motion / config
SEGMENT, JOG_SEGMENT, INIT, CONFIG = 0x04, 0x05, 0x09, 0x0F

# status byte 1
ST_ESTOP, ST_IDLE, ST_JOGGING, ST_MOVING, ST_FINISHING = 0, 1, 2, 6, 7
STATE_NAMES = {ST_ESTOP: "E-stop", ST_IDLE: "idle", ST_JOGGING: "jogging",
               ST_MOVING: "moving", ST_FINISHING: "finishing"}
MOTION_STATES = (ST_JOGGING, ST_MOVING, ST_FINISHING)


def _report(rid, cmd):
    buf = bytearray(9 if rid == 2 else 27)
    buf[0], buf[1] = rid, cmd
    return buf


def control(cmd, outputs=0):
    """Report 02: polls, enable, E-stop. Byte 5 carries the outputs (torch) on every one of them."""
    buf = _report(2, cmd)
    buf[5] = outputs & 0xFF
    if cmd == POLL_ESTOP:
        buf[7] = 0x05
    return buf


def segment(steps, jog=False):
    """Report 03 04 (planned) or 03 05 (jog): signed steps per axis for one 5 ms slot."""
    buf = _report(3, JOG_SEGMENT if jog else SEGMENT)
    for ax, n in zip(AXES, steps):
        struct.pack_into("<i", buf, SEGMENT_OFFSET[ax], n)
    return buf


def init(position=None):
    """Report 03 09, sent during enable: sets the board's position counters (steps)."""
    buf = _report(3, INIT)
    for ax, n in (position or {}).items():
        struct.pack_into("<i", buf, INIT_OFFSET[ax], n)
    buf[21] = INIT_AXIS_MASK
    return buf


def config():
    """Report 03 0f: sent at connect and at the end of enable, same bytes as Mach3."""
    buf = _report(3, CONFIG)
    buf[16:18] = CONFIG_VALUE
    return buf


def stamp(buf, seq):
    struct.pack_into("<H", buf, 3, seq & 0xFFFF)


def seq_reached(echo, target):
    """True if the board's echoed seq is at or past target (handles the uint16 wrap)."""
    return ((echo - target) & 0xFFFF) < 0x8000


@dataclass(frozen=True)
class Status:
    t: float          # time.monotonic() when received
    state: int
    ready: int
    echo_seq: int     # seq of the last OUT packet the board received
    b5: int           # non-zero only while a program runs; maybe buffer depth (unconfirmed)
    pos: dict         # steps per axis
    outputs: int
    clock: int        # free-running device clock, bytes 43-46 (roughly ms)
    raw: bytes

    @classmethod
    def parse(cls, data, t=None):
        if len(data) < 49 or data[0] != 0x01:
            return None
        raw = bytes(data[:49])
        # 8-byte position fields, but a negative position set through 03 09 reads back zero-extended
        # (-640 -> 80 fd ff ff 00 00 00 00). The low 4 bytes as int32 are right either way.
        pos = {ax: struct.unpack_from("<i", raw, o)[0] for ax, o in STATUS_POS_OFFSET.items()}
        return cls(t=time.monotonic() if t is None else t, state=raw[1], ready=raw[2],
                   echo_seq=struct.unpack_from("<H", raw, 3)[0], b5=raw[5], pos=pos,
                   outputs=raw[41], clock=struct.unpack_from("<I", raw, 43)[0], raw=raw)

    @property
    def enabled(self):
        return self.state != ST_ESTOP

    @property
    def torch(self):
        return bool(self.outputs & TORCH_BIT)

    @property
    def state_name(self):
        return STATE_NAMES.get(self.state, f"?{self.state}")

    def inches(self, axis, steps_per_inch=STEPS_PER_INCH):
        return self.pos[axis] / steps_per_inch

    def __str__(self):
        p = self.pos
        return (f"{self.state_name:<9} X={p['x'] / STEPS_PER_INCH:+8.4f}in ({p['x']})  "
                f"Y={p['y'] / STEPS_PER_INCH:+8.4f}in ({p['y']})  Z={p['z']}  "
                f"torch={'ON' if self.torch else 'off'}  ready=0x{self.ready:02x}  seq={self.echo_seq}  b5={self.b5}")
