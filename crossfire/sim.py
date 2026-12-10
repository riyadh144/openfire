"""A software stand-in for the board: it takes the same packets and answers with the same status reports.

It reproduces what we have confirmed on hardware: 5 ms segments, about 20 ms between status reports,
the enable sequence, 03 09 setting the position, E-stop dropping the buffer, the torch echo, the
zero-extended negative positions, and seq echo. Unknowns (buffer size, watchdog) are parameters.
"""

import struct
import threading
import time
from collections import deque

from . import protocol as P


class SimDevice:
    name = "simulated RNR ECO MOTION 2.0"
    path = "sim"
    REPORT_S = 0.020
    FINISH_S = 0.030          # how long status shows 'finishing' after the last segment

    def __init__(self, position=None, buffer_limit=1000, sign_extend=False):
        self._lock = threading.Lock()
        self.state, self.ready, self.echo, self.outputs = P.ST_ESTOP, 0x01, 0, 0
        self.pos = {ax: 0 for ax in P.AXES}
        self.pos.update(position or {})
        self.buffer = deque()                  # (arrival time, steps, jog)
        self.buffer_limit = buffer_limit
        self.sign_extend = sign_extend
        self.busy_until = 0.0
        self.overflows = self.ignored_segments = self.max_fill = 0
        self.packets = []                      # (time, bytes) of every OUT packet
        self._enable_stage = 0
        self._ready_at = None
        self._t0 = time.monotonic()
        self._next_report = self._t0
        self.closed = False

    # ---------------------------------------------------------------- device interface
    def write(self, data):
        if self.closed:
            raise OSError("simulated device closed")
        data = bytes(data)
        now = time.monotonic()
        with self._lock:
            self._advance(now)
            self.packets.append((now, data))
            self._handle(data, now)
        return len(data)

    def read(self, timeout_ms):
        if self.closed:
            raise OSError("simulated device closed")
        wait = self._next_report - time.monotonic()
        if wait > timeout_ms / 1000:
            time.sleep(timeout_ms / 1000)
            return b""
        if wait > 0:
            time.sleep(wait)
        with self._lock:
            now = time.monotonic()
            self._next_report += self.REPORT_S
            if self._next_report < now:
                self._next_report = now + self.REPORT_S
            self._advance(now)
            return self._status(now)

    def close(self):
        self.closed = True

    # ---------------------------------------------------------------- board behaviour
    def _handle(self, d, now):
        rid, cmd = d[0], d[1]
        self.echo = struct.unpack_from("<H", d, 3)[0]
        if rid == 2:
            if len(d) != 9:
                raise ValueError(f"report 02 must be 9 bytes, got {len(d)}")
            if cmd == P.ESTOP:
                self.state, self.outputs, self._enable_stage = P.ST_ESTOP, 0, 0
                self.buffer.clear()
            elif cmd == P.ENABLE_A:
                self._enable_stage = 1
            elif cmd == P.ENABLE_B:
                self._enable_stage = 2 if self._enable_stage == 1 else 0
            else:
                self.outputs = d[5]
        elif rid == 3:
            if len(d) != 27:
                raise ValueError(f"report 03 must be 27 bytes, got {len(d)}")
            if cmd == P.INIT:
                for ax, o in P.INIT_OFFSET.items():
                    self.pos[ax] = struct.unpack_from("<i", d, o)[0]
                self.buffer.clear()
                if self._enable_stage == 2:
                    self.state = P.ST_IDLE
                self._enable_stage = 0
                self.ready, self._ready_at = 0x01, now + self.REPORT_S
            elif cmd == P.CONFIG:
                if self._ready_at is None:
                    self.ready = 0x81
            elif cmd in (P.SEGMENT, P.JOG_SEGMENT):
                if self.state == P.ST_ESTOP:
                    self.ignored_segments += 1
                elif len(self.buffer) >= self.buffer_limit:
                    self.overflows += 1
                else:
                    steps = tuple(struct.unpack_from("<i", d, P.SEGMENT_OFFSET[ax])[0] for ax in P.AXES)
                    self.buffer.append((now, steps, cmd == P.JOG_SEGMENT))
                    self.max_fill = max(self.max_fill, len(self.buffer))
        else:
            raise ValueError(f"unknown report id {rid}")

    def _advance(self, now):
        while self.buffer and self.state != P.ST_ESTOP:
            arrival, steps, _ = self.buffer[0]
            end = max(self.busy_until, arrival) + P.SEGMENT_S
            if end > now:
                break
            self.buffer.popleft()
            for ax, n in zip(P.AXES, steps):
                self.pos[ax] += n
            self.busy_until = end
        if self._ready_at is not None and now >= self._ready_at:
            self.ready, self._ready_at = 0x81, None
        if self.state != P.ST_ESTOP:
            if self.buffer:
                self.state = P.ST_JOGGING if self.buffer[0][2] else P.ST_MOVING
            elif self.busy_until and now < self.busy_until + self.FINISH_S:
                self.state = P.ST_FINISHING
            else:
                self.state = P.ST_IDLE

    def _status(self, now):
        b = bytearray(49)
        b[0], b[1], b[2] = 0x01, self.state, self.ready
        struct.pack_into("<H", b, 3, self.echo)
        b[5] = min(len(self.buffer), 255) if self.state in (P.ST_MOVING, P.ST_FINISHING) else 0
        for ax, o in P.STATUS_POS_OFFSET.items():
            v = self.pos[ax]
            if self.sign_extend:
                struct.pack_into("<q", b, o, v)
            else:                                   # what the real board did after 03 09 with -640
                struct.pack_into("<I", b, o, v & 0xFFFFFFFF)
        b[41] = self.outputs
        struct.pack_into("<I", b, 43, int((now - self._t0) * 1000) & 0xFFFFFFFF)
        b[48] = 0x30
        return bytes(b)
