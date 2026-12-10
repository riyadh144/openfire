"""G-code parser for 2-axis plasma programs (the subset CAM posts for plasma tables emit).

parse(text) returns a Program: a flat list of operations in absolute INCHES, program coordinates.

  Line(start, end, feed, line)          feed in inches/min, None = rapid (G0)
  Arc(start, end, center, cw, feed, line)
  Torch(on, line)                       M3/M4 = on, M5 = off
  Dwell(seconds, line)                  G4 P..
  Pause(optional, line)                 M0 (and M1 = optional pause)

Supported: G0 G1 G2 G3 (IJ or R, full circles), G4, G17, G20 G21, G90 G91, G90.1 G91.1, G92, G94,
           M0 M1 M2 M3 M4 M5 M30, F, comments ( ) and ;, N, O, %, block delete "/".
Accepted as no-ops: G40 G49 G54 G61 G64 G80, T S H D words (warning when relevant).
Ignored with a warning: Z (no Z axis on this machine), G28/G30 (no homing), unknown M codes.
Anything else is an error: running a program we don't understand on a machine is worse than refusing it.
"""

import math
import re
from dataclasses import dataclass, field

ARC_RADIUS_TOL_IN = 0.002      # start/end radius mismatch tolerated for IJ arcs
MM = 1 / 25.4

_WORD = re.compile(r"([A-Za-z])\s*([-+]?(?:\d+\.?\d*|\.\d+))")


class GCodeError(ValueError):
    def __init__(self, line, msg):
        super().__init__(f"line {line}: {msg}")
        self.line = line


@dataclass(frozen=True)
class Line:
    start: tuple
    end: tuple
    feed: float          # in/min, None = rapid
    line: int


@dataclass(frozen=True)
class Arc:
    start: tuple
    end: tuple
    center: tuple
    cw: bool
    feed: float
    line: int

    @property
    def radius(self):
        return math.dist(self.start, self.center)

    @property
    def sweep(self):
        """Signed sweep angle in radians (negative = clockwise). Equal start/end = full circle."""
        a0 = math.atan2(self.start[1] - self.center[1], self.start[0] - self.center[0])
        a1 = math.atan2(self.end[1] - self.center[1], self.end[0] - self.center[0])
        d = a1 - a0
        if self.cw:
            while d >= -1e-12:
                d -= 2 * math.pi
        else:
            while d <= 1e-12:
                d += 2 * math.pi
        return d

    @property
    def length(self):
        return abs(self.sweep) * self.radius


@dataclass(frozen=True)
class Torch:
    on: bool
    line: int


@dataclass(frozen=True)
class Dwell:
    seconds: float
    line: int


@dataclass(frozen=True)
class Pause:
    optional: bool
    line: int


@dataclass
class Program:
    ops: list = field(default_factory=list)
    warnings: list = field(default_factory=list)
    source_lines: int = 0

    def bounds(self):
        """(xmin, ymin, xmax, ymax) of all motion, arcs included. None if there is no motion."""
        pts = []
        for op in self.ops:
            if isinstance(op, Line):
                pts += [op.start, op.end]
            elif isinstance(op, Arc):
                pts += [op.start, op.end]
                cx, cy = op.center
                r = op.radius
                a0 = math.atan2(op.start[1] - cy, op.start[0] - cx)
                sw = op.sweep
                for k in range(-8, 9):                       # axis extremes the arc passes through
                    a = k * math.pi / 2
                    rel = (a - a0) if sw > 0 else (a0 - a)
                    if 0 < rel % (2 * math.pi) < abs(sw) or (abs(sw) >= 2 * math.pi - 1e-9):
                        pts.append((cx + r * math.cos(a), cy + r * math.sin(a)))
        if not pts:
            return None
        xs, ys = [p[0] for p in pts], [p[1] for p in pts]
        return min(xs), min(ys), max(xs), max(ys)

    def stats(self):
        cut = rapid = 0.0
        for op in self.ops:
            if isinstance(op, (Line, Arc)):
                length = math.dist(op.start, op.end) if isinstance(op, Line) else op.length
                if op.feed is None:
                    rapid += length
                else:
                    cut += length
        pierces = sum(1 for op in self.ops if isinstance(op, Torch) and op.on)
        return {"cut_in": cut, "rapid_in": rapid, "pierces": pierces}


def _strip_comments(raw):
    out, depth = [], 0
    for ch in raw:
        if ch == "(":
            depth += 1
        elif ch == ")":
            depth = max(0, depth - 1)
        elif ch == ";" and depth == 0:
            break
        elif depth == 0:
            out.append(ch)
    return "".join(out)


def parse(text, start=(0.0, 0.0), dwell_ms=False):
    """Parse G-code text.

    start: where the machine is when the program begins, in program coordinates (inches). The first move
    starts there, and relative (G91) moves count from it. dwell_ms=True reads G4 P as milliseconds."""
    prog = Program()
    pos = (float(start[0]), float(start[1]))   # current position, inches, program coordinates
    offset = (0.0, 0.0)       # G92 offset: program = raw + offset
    motion = None             # modal G0/G1/G2/G3
    scale = 1.0               # 1 for G20, 1/25.4 for G21
    absolute = True
    arc_absolute = False
    feed = None
    warned = set()

    def warn(n, key, msg):
        if key not in warned:
            warned.add(key)
            prog.warnings.append(f"line {n}: {msg}")

    lines = text.splitlines()
    prog.source_lines = len(lines)
    for n, raw in enumerate(lines, 1):
        s = _strip_comments(raw).strip()
        if not s or s.startswith("%") or s.startswith("/"):
            continue
        rest = _WORD.sub("", s).strip()
        if rest:
            raise GCodeError(n, f"cannot parse {rest!r}")
        words = [(l.upper(), float(v)) for l, v in _WORD.findall(s)]

        gcodes, mcodes, val = [], [], {}
        for letter, v in words:
            if letter == "G":
                gcodes.append(round(v, 1))
            elif letter == "M":
                mcodes.append(int(v))
            elif letter in "NO":
                continue
            elif letter in val:
                raise GCodeError(n, f"{letter} appears twice")
            else:
                val[letter] = v

        dwell = None
        set_offset = False
        for g in gcodes:
            if g in (0, 1, 2, 3):
                motion = int(g)
            elif g == 4:
                dwell = True
            elif g == 17:
                pass
            elif g in (18, 19):
                raise GCodeError(n, f"G{g:g}: only the XY plane (G17) is supported")
            elif g == 20:
                scale = 1.0
            elif g == 21:
                scale = MM
            elif g == 90:
                absolute = True
            elif g == 91:
                absolute = False
            elif g == 90.1:
                arc_absolute = True
            elif g == 91.1:
                arc_absolute = False
            elif g == 92:
                set_offset = True
            elif g in (28, 30):
                warn(n, g, f"G{g:g} (go home) ignored: this machine has no homing")
                for k in "XYZ":
                    val.pop(k, None)
            elif g in (40, 49, 80, 94, 61, 64, 54):
                pass
            elif g in (55, 56, 57, 58, 59):
                warn(n, g, f"G{g:g}: only one coordinate system; treated as G54")
            elif g in (93, 95):
                raise GCodeError(n, f"G{g:g}: only feed per minute (G94) is supported")
            else:
                raise GCodeError(n, f"unsupported G{g:g}")

        if "F" in val:
            if val["F"] <= 0:
                raise GCodeError(n, "F must be positive")
            feed = val["F"] * scale
        if "Z" in val:
            warn(n, "Z", "Z words ignored (no Z axis)")
        if "H" in val:
            warn(n, "H", "H words (torch height control) ignored")

        if set_offset:
            # G92: make the current position read as the given values
            nx = val["X"] * scale if "X" in val else pos[0]
            ny = val["Y"] * scale if "Y" in val else pos[1]
            raw_pos = (pos[0] - offset[0], pos[1] - offset[1])
            offset = (nx - raw_pos[0], ny - raw_pos[1])
            pos = (nx, ny)
        elif dwell:
            p = val.get("P", 0.0)
            if p < 0:
                raise GCodeError(n, "G4 P must not be negative")
            prog.ops.append(Dwell(p / 1000 if dwell_ms else p, n))
        elif any(k in val for k in "XYIJR"):
            if motion is None:
                raise GCodeError(n, "coordinates given but no motion mode (G0/G1/G2/G3) is active")
            x = val.get("X")
            y = val.get("Y")
            if absolute:
                end = (x * scale if x is not None else pos[0], y * scale if y is not None else pos[1])
            else:
                end = (pos[0] + (x or 0) * scale, pos[1] + (y or 0) * scale)
            if motion in (1, 2, 3) and feed is None:
                raise GCodeError(n, "feed move before any F word")
            if motion in (0, 1):
                if any(k in val for k in "IJR"):
                    raise GCodeError(n, "I/J/R given on a straight move")
                if end != pos:
                    prog.ops.append(Line(pos, end, None if motion == 0 else feed, n))
            else:
                prog.ops.append(_arc(n, pos, end, val, scale, arc_absolute, motion == 2, feed, offset))
            pos = end

        for m in mcodes:
            if m in (3, 4):
                prog.ops.append(Torch(True, n))
            elif m == 5:
                prog.ops.append(Torch(False, n))
            elif m in (0, 1):
                prog.ops.append(Pause(m == 1, n))
            elif m in (2, 30):
                prog.ops.append(Torch(False, n))
                return _finish(prog)
            elif m in (6, 7, 8, 9, 48, 49):
                warn(n, f"M{m}", f"M{m} ignored")
            else:
                warn(n, f"M{m}", f"unknown M{m} ignored")
    prog.warnings.append("program has no M2/M30 end; torch switched off at the end")
    prog.ops.append(Torch(False, prog.source_lines))
    return _finish(prog)


def _finish(prog):
    # drop redundant torch toggles (M5 when already off, e.g. the implicit one at M30)
    out, on = [], False
    for op in prog.ops:
        if isinstance(op, Torch):
            if op.on == on:
                continue
            on = op.on
        out.append(op)
    prog.ops = out
    return prog


def _arc(n, start, end, val, scale, arc_absolute, cw, feed, offset):
    if "R" in val:
        if "I" in val or "J" in val:
            raise GCodeError(n, "arc has both R and I/J")
        r = val["R"] * scale
        dx, dy = end[0] - start[0], end[1] - start[1]
        d = math.hypot(dx, dy)
        if d < 1e-9:
            raise GCodeError(n, "R-format arc cannot be a full circle")
        if d > 2 * abs(r) + 1e-6:
            raise GCodeError(n, f"arc radius {abs(r):.4f} too small for chord {d:.4f}")
        h = math.sqrt(max(r * r - d * d / 4, 0.0))
        mx, my = (start[0] + end[0]) / 2, (start[1] + end[1]) / 2
        # center to the right of the chord for CW with positive R (and the short way round)
        side = (1 if cw else -1) * (1 if r > 0 else -1)
        center = (mx + side * h * dy / d, my - side * h * dx / d)
    else:
        if "I" not in val and "J" not in val:
            raise GCodeError(n, "arc needs I/J or R")
        i, j = val.get("I", 0.0) * scale, val.get("J", 0.0) * scale
        if arc_absolute:
            center = (i + offset[0], j + offset[1])
        else:
            center = (start[0] + i, start[1] + j)
        r0, r1 = math.dist(start, center), math.dist(end, center)
        if r0 < 1e-6:
            raise GCodeError(n, "arc radius is zero")
        if abs(r0 - r1) > max(ARC_RADIUS_TOL_IN, 1e-3 * r0):
            raise GCodeError(n, f"arc start radius {r0:.4f} and end radius {r1:.4f} differ")
    return Arc(start, end, center, cw, feed, n)


def from_line(program, line, start, snap_to_pierce=True):
    """A program that resumes `program` at source line `line`, beginning at `start` (where the machine is now).

    The machine rapids (torch off) from `start` to the resume point. snap_to_pierce (default): back up to the
    last torch-on at or before that line, so the torch lights where the program pierces (lighting it in the
    middle of a contour gouges the part). Otherwise resume exactly at the line: if the torch is on there, it is lit
    on the spot (pierce delay applies). Returns (Program, info). Raises GCodeError if there is nothing to run."""
    ops = program.ops
    i = next((k for k, op in enumerate(ops) if op.line >= line), None)
    if i is None:
        raise GCodeError(line, "nothing to run from here: the program's last operation is on line "
                               f"{max((op.line for op in ops), default=0)}")
    pos, torch_on, last_on = (float(start[0]), float(start[1])), False, None
    pos_at, torch_at = [], []
    for k, op in enumerate(ops):                       # position and torch state just before each op
        pos_at.append(pos)
        torch_at.append(torch_on)
        if isinstance(op, (Line, Arc)):
            pos = op.end
        elif isinstance(op, Torch):
            torch_on = op.on
            if op.on and k <= i:
                last_on = k
    snapped = False
    if snap_to_pierce and torch_at[i] and last_on is not None:
        i, snapped = last_on, True                     # begin with that M3, from its pierce point
    target, lit = pos_at[i], torch_at[i]
    new = []
    if math.dist((float(start[0]), float(start[1])), target) > 1e-9:
        new.append(Line(start=(float(start[0]), float(start[1])), end=target, feed=None, line=ops[i].line))
    if lit:
        new.append(Torch(on=True, line=ops[i].line))
    new += ops[i:]
    out = Program(ops=new, warnings=list(program.warnings), source_lines=program.source_lines)
    info = {"requested_line": line, "start_line": ops[i].line, "snapped_to_pierce": snapped,
            "pierce_on_the_spot": bool(lit), "skipped_ops": i, "resume_point": list(target)}
    return out, info
