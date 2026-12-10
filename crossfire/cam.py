"""DXF -> plasma G-code: our own small CAM for 2D plasma parts.

Pipeline:
  1. read the DXF with ezdxf (lines, arcs, circles, ellipses, splines, polylines, blocks), flatten curves
  2. join open pieces into closed contours; drop duplicates and degenerate shapes
  3. nesting: which contour lies inside which. Even depth = part outline, odd depth = hole
  4. kerf offset with pyclipper: outlines grow by kerf/2, holes shrink by kerf/2 (round joins)
  5. direction: outlines clockwise, holes counter-clockwise (the square side of the bevel lands on the part
     with a standard clockwise-swirl torch)
  6. start point + straight lead-in from the scrap side, checked so it never crosses another cut or starts in a part
  7. order: every contour after everything inside it (holes before their outline); then either nearest-neighbour
     (fastest) or "spread": next cut where the sheet is coolest, so heat (and warping) is spread over the sheet
  8. small holes at reduced feed, a short overcut to close each contour
  8b. bend lines (layer named like "bend", or dashed straight lines running edge to edge) become rows of
     slots ("perforated bends") so the part can be folded by hand; tabs keep it flat while cutting
  9. G-code in inches, which the normal parser, planner and runner then execute

Requires: pip install ezdxf pyclipper (both MIT licensed). Everything else in crossfire runs without them.
"""

import base64
import io
import math
import re
from dataclasses import asdict, dataclass, fields

SCALE = 1_000_000                      # pyclipper integer units per inch
UNIT_FACTORS = {"in": 1.0, "mm": 1 / 25.4, "cm": 1 / 2.54, "ft": 12.0, "m": 1000 / 25.4}
INSUNITS = {1: "in", 2: "ft", 4: "mm", 5: "cm", 6: "m"}
SKIP_TYPES = {"TEXT", "MTEXT", "DIMENSION", "LEADER", "MLEADER", "HATCH", "POINT", "SOLID", "TRACE",
              "IMAGE", "WIPEOUT", "ATTDEF", "ATTRIB", "VIEWPORT", "TOLERANCE", "MESH", "3DFACE", "REGION"}
DEFAULT_EXCLUDE = re.compile(r"sheet|dim|note|text|title|defpoints", re.I)    # layers that are rarely cut


class CamError(ValueError):
    pass


@dataclass
class CamSettings:
    kerf_in: float = 0.06               # cut width; measure it from a test cut
    feed_ipm: float = 60.0
    small_hole_in: float = 1.0          # holes up to this diameter are cut slower
    small_hole_feed_pct: float = 60.0
    lead_in_in: float = 0.15
    overcut_in: float = 0.02            # keep cutting past the start to close the contour
    units: str = "auto"                 # auto | in | mm | cm | ft | m
    scale: float = 1.0                  # extra scale factor after units
    layers: list = None                 # None = all except sheet/border/dimension-like layers
    origin: str = "lower_left"          # lower_left: cut extents start at (margin, margin) | drawing: as drawn
    margin_in: float = 0.25
    reverse: bool = False               # flip all cut directions (counter-clockwise swirl torch)
    order: str = "nearest"              # nearest: shortest travel | spread: spread the heat over the sheet
    tolerance_in: float = 0.0005        # curve flattening / offset arc accuracy
    join_tol_in: float = 0.005          # gap allowed when joining pieces into contours
    bend_mode: str = "perforate"        # perforate: bend lines become slots | ignore: bend lines are not cut
    bend_layer_pattern: str = "bend|fold"   # layers whose name matches (regex, any case) hold bend lines
    bend_slot_in: float = 1.0           # slot length (the cut)
    bend_tab_in: float = 0.25           # metal left between slots (after kerf)
    bend_end_in: float = 0.25           # metal left between the first/last slot and the part edge

    @classmethod
    def from_dict(cls, d):
        s = cls()
        for f in fields(cls):
            if f.name in (d or {}):
                v = d[f.name]
                if f.name == "layers":
                    v = None if v is None else [str(x) for x in v]
                elif f.name in ("units", "origin", "order", "bend_mode", "bend_layer_pattern"):
                    v = str(v)
                elif f.name == "reverse":
                    v = bool(v)
                else:
                    v = float(v)
                setattr(s, f.name, v)
        s.validate()
        return s

    def validate(self):
        checks = [("kerf_in", 0, 0.5), ("feed_ipm", 1, 300), ("small_hole_in", 0, 24),
                  ("small_hole_feed_pct", 10, 100), ("lead_in_in", 0, 2), ("overcut_in", 0, 0.5),
                  ("scale", 1e-6, 1e6), ("margin_in", 0, 12), ("tolerance_in", 1e-5, 0.01),
                  ("join_tol_in", 1e-5, 0.1), ("bend_slot_in", 0.05, 24), ("bend_tab_in", 0.02, 6),
                  ("bend_end_in", 0, 6)]
        for name, lo, hi in checks:
            v = getattr(self, name)
            if not lo <= v <= hi:
                raise CamError(f"{name} must be between {lo} and {hi}")
        if self.units not in ("auto", *UNIT_FACTORS):
            raise CamError(f"units must be auto or one of {', '.join(UNIT_FACTORS)}")
        if self.order not in ("nearest", "spread"):
            raise CamError("order must be nearest or spread")
        if self.origin not in ("lower_left", "drawing"):
            raise CamError("origin must be lower_left or drawing")
        if self.bend_mode not in ("perforate", "ignore"):
            raise CamError("bend_mode must be perforate or ignore")
        try:
            re.compile(self.bend_layer_pattern)
        except re.error as e:
            raise CamError(f"bend layer pattern is not a valid regular expression: {e}")

    def to_dict(self):
        return asdict(self)


# ---------------------------------------------------------------------- geometry helpers
def area(pts):
    a = 0.0
    n = len(pts)
    for i in range(n):
        x0, y0 = pts[i]
        x1, y1 = pts[(i + 1) % n]
        a += x0 * y1 - x1 * y0
    return a / 2


def bbox(pts):
    xs = [p[0] for p in pts]
    ys = [p[1] for p in pts]
    return min(xs), min(ys), max(xs), max(ys)


def bbox_contains(outer, inner):
    return outer[0] <= inner[0] and outer[1] <= inner[1] and outer[2] >= inner[2] and outer[3] >= inner[3]


def point_in(pt, pts, bb=None):
    x, y = pt
    if bb and not (bb[0] <= x <= bb[2] and bb[1] <= y <= bb[3]):
        return False
    inside = False
    n = len(pts)
    j = n - 1
    for i in range(n):
        xi, yi = pts[i]
        xj, yj = pts[j]
        if (yi > y) != (yj > y) and x < (xj - xi) * (y - yi) / (yj - yi) + xi:
            inside = not inside
        j = i
    return inside


def segments_cross(p1, p2, q1, q2):
    def orient(a, b, c):
        return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
    d1, d2 = orient(q1, q2, p1), orient(q1, q2, p2)
    d3, d4 = orient(p1, p2, q1), orient(p1, p2, q2)
    return (d1 > 0) != (d2 > 0) and (d3 > 0) != (d4 > 0) and d1 * d2 != 0 and d3 * d4 != 0


def dedupe(pts, eps=1e-7):
    out = []
    for p in pts:
        if not out or abs(p[0] - out[-1][0]) > eps or abs(p[1] - out[-1][1]) > eps:
            out.append(p)
    if len(out) > 1 and math.dist(out[0], out[-1]) <= eps:
        out.pop()
    return out


class Contour:
    __slots__ = ("pts", "layer", "area", "bb", "depth", "parent", "children", "path", "path_bb",
                 "start", "lead", "feed", "is_hole", "diameter", "open")

    def __init__(self, pts, layer):
        self.pts = pts
        self.layer = layer
        self.area = abs(area(pts))
        self.bb = bbox(pts)
        self.depth = 0
        self.parent = None
        self.children = []
        self.path = None
        self.start = None
        self.lead = None
        self.open = False


# ---------------------------------------------------------------------- reading
def _need_libs():
    try:
        import ezdxf  # noqa: F401
        import pyclipper  # noqa: F401
    except ImportError:
        raise CamError("DXF import needs two Python packages: pip install ezdxf pyclipper "
                       "(or run with the project's .venv, see README)")


def read_dxf(data):
    """data: bytes, or a str holding DXF text or 'base64:<...>'."""
    _need_libs()
    from ezdxf import recover
    if isinstance(data, str):
        data = base64.b64decode(data[7:]) if data.startswith("base64:") else data.encode("utf-8", "replace")
    try:
        doc, auditor = recover.read(io.BytesIO(data))
    except Exception as e:                  # ezdxf raises several types for unreadable input
        raise CamError(f"could not read the DXF: {e}")
    return doc


def layer_summary(doc):
    counts = {}
    for e in doc.modelspace():
        counts[e.dxf.layer] = counts.get(e.dxf.layer, 0) + 1
    return counts


def default_layers(counts):
    keep = [n for n in counts if not DEFAULT_EXCLUDE.search(n)]
    return keep or list(counts)


def _units(doc, settings, warnings):
    if settings.units != "auto":
        return UNIT_FACTORS[settings.units] * settings.scale, settings.units
    code = doc.header.get("$INSUNITS", 0)
    if code in INSUNITS:
        name = INSUNITS[code]
        return UNIT_FACTORS[name] * settings.scale, name
    from ezdxf import bbox as ezbbox
    ext = ezbbox.extents(doc.modelspace(), fast=True)
    size = max(ext.size.x, ext.size.y) if ext.has_data else 0
    name = "mm" if size > 60 else "in"
    warnings.append(f"The DXF doesn't say its units; guessed {name} from its size ({size:.1f} units). "
                    "Set the units if that's wrong.")
    return UNIT_FACTORS[name] * settings.scale, name


def _flatten(doc, layers, k, settings, stats):
    """Polylines (inches) from the modelspace: [(layer, pts, closed, dashed)]."""
    from ezdxf import disassemble
    from ezdxf import path as ezpath
    tol = settings.tolerance_in / k                # flattening tolerance in drawing units
    out = []
    unsupported = stats["unsupported"]

    def linetype(e, layer):
        lt = (e.dxf.get("linetype") or "BYLAYER").upper()
        if lt == "BYLAYER":
            lay = doc.layers.get(layer) if layer in doc.layers else None
            lt = (lay.dxf.get("linetype") if lay is not None else "CONTINUOUS") or "CONTINUOUS"
        return lt.upper()

    def add(e, layer):
        t = e.dxftype()
        if t in SKIP_TYPES:
            return
        dashed = linetype(e, layer) not in ("CONTINUOUS", "BYBLOCK", "")
        try:
            p = ezpath.make_path(e)
        except (TypeError, ValueError, AttributeError, NotImplementedError):
            unsupported[t] = unsupported.get(t, 0) + 1
            return
        for sub in p.sub_paths():
            pts = [(v.x * k, v.y * k) for v in sub.flattening(tol)]
            pts = dedupe(pts) if len(pts) > 2 else pts
            if len(pts) < 2:
                continue
            closed = sub.is_closed or (len(pts) > 2 and math.dist(pts[0], pts[-1]) <= settings.join_tol_in)
            out.append((layer, pts, closed, dashed))

    for e in doc.modelspace():
        layer = e.dxf.layer
        if layers is not None and layer not in layers:
            continue
        if e.dxftype() == "INSERT":
            for sub in disassemble.recursive_decompose([e]):
                if sub.dxftype() != "INSERT":
                    add(sub, layer)
        else:
            add(e, layer)
    return out


def _chain(pieces, tol, stats):
    """Join open polylines whose ends meet into closed contours."""
    closed = [(l, dedupe(p)) for l, p, c, *_ in pieces if c]
    open_ = [(l, list(p)) for l, p, c, *_ in pieces if not c]
    if not open_:
        return closed, []
    grid = {}

    def key(p):
        return (round(p[0] / tol), round(p[1] / tol))

    def near(p):
        kx, ky = key(p)
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                for idx in grid.get((kx + dx, ky + dy), ()):
                    yield idx

    alive = set(range(len(open_)))
    for i, (_, p) in enumerate(open_):
        grid.setdefault(key(p[0]), []).append(i)
        grid.setdefault(key(p[-1]), []).append(i)

    def take_match(pt, exclude):
        best, best_d = None, tol
        for j in near(pt):
            if j in alive and j != exclude:
                q = open_[j][1]
                for end, rev in ((q[0], False), (q[-1], True)):
                    d = math.dist(pt, end)
                    if d <= best_d:
                        best, best_d = (j, rev), d
        return best

    leftovers = []
    while alive:
        i = alive.pop()
        layer, chain = open_[i][0], list(open_[i][1])
        for _ in range(2):                         # grow forwards, then backwards from the other end
            while math.dist(chain[0], chain[-1]) > tol:
                m = take_match(chain[-1], i)
                if m is None:
                    break
                j, rev = m
                alive.discard(j)
                q = open_[j][1][::-1] if rev else open_[j][1]
                chain.extend(q[1:])
            if math.dist(chain[0], chain[-1]) <= tol and len(chain) > 3:
                break
            chain.reverse()
        if len(chain) > 3 and math.dist(chain[0], chain[-1]) <= tol:
            closed.append((layer, dedupe(chain)))
        else:
            leftovers.append((layer, chain))
    stats["joined"] = len(open_) - len(leftovers)
    return closed, leftovers


def _nest(contours):
    """Set parent/depth: each contour's parent is the smallest contour containing it."""
    order = sorted(contours, key=lambda c: -c.area)
    for i, c in enumerate(order):
        probe = c.pts[0]
        for j in range(i - 1, -1, -1):
            o = order[j]
            if o.area > c.area and bbox_contains(o.bb, c.bb) and point_in(probe, o.pts, o.bb):
                c.parent = o
                o.children.append(c)
                break
    for c in order:                                # parents come first in this order
        c.depth = c.parent.depth + 1 if c.parent else 0
        c.is_hole = c.depth % 2 == 1
    return order


def _offset(pts, delta, arc_tol):
    import pyclipper
    path = [(round(x * SCALE), round(y * SCALE)) for x, y in pts]
    if not pyclipper.Orientation(path):
        path.reverse()                             # counter-clockwise = outer for clipper
    if delta == 0:
        return [pts if area(pts) > 0 else pts[::-1]]
    pco = pyclipper.PyclipperOffset()
    pco.ArcTolerance = max(1.0, arc_tol * SCALE)
    pco.AddPath(path, pyclipper.JT_ROUND, pyclipper.ET_CLOSEDPOLYGON)
    return [[(x / SCALE, y / SCALE) for x, y in r] for r in pco.Execute(delta * SCALE)]


# ---------------------------------------------------------------------- lead-ins
class _Obstacles:
    def __init__(self, paths):
        self.items = [(p, bbox(p)) for p in paths]

    def containment(self, q):
        return sum(1 for p, bb in self.items if point_in(q, p, bb))

    def crosses(self, a, b, skip_path=None, skip_edge=-1):
        """Does segment a-b cross any cut path? skip_edge of skip_path is the edge the segment starts on."""
        sb = (min(a[0], b[0]), min(a[1], b[1]), max(a[0], b[0]), max(a[1], b[1]))
        for p, bb in self.items:
            if bb[0] > sb[2] or bb[2] < sb[0] or bb[1] > sb[3] or bb[3] < sb[1]:
                continue
            n = len(p)
            for i in range(n):
                p1, p2 = p[i], p[(i + 1) % n]
                if p is skip_path and i == skip_edge:
                    continue
                if segments_cross(a, b, p1, p2):
                    return True
        return False



def _choose_start(c, settings, obstacles):
    """Pick a start point and a lead-in point in the scrap. Returns (path rotated to start, lead point or None)."""
    pts = c.path
    n = len(pts)
    edges = sorted(range(n), key=lambda i: -math.dist(pts[i], pts[(i + 1) % n]))[:12]
    want = settings.lead_in_in
    for i in edges:
        a, b = pts[i], pts[(i + 1) % n]
        L = math.dist(a, b)
        if L < 1e-6:
            continue
        p = ((a[0] + b[0]) / 2, (a[1] + b[1]) / 2)
        d = ((b[0] - a[0]) / L, (b[1] - a[1]) / L)
        rotated = [p] + pts[i + 1:] + pts[:i + 1]
        if want <= 0:
            return rotated, None
        for nrm in ((-d[1], d[0]), (d[1], -d[0])):
            ln = want
            while ln >= max(0.02, settings.kerf_in):
                q = (p[0] + nrm[0] * ln, p[1] + nrm[1] * ln)
                # scrap = inside an even number of cut paths; the lead must not cross any cut
                if obstacles.containment(q) % 2 == 0 and not obstacles.crosses(q, p, pts, i):
                    return rotated, q
                ln /= 2
    return list(pts), None


def _walk(pts, dist):
    """Points along the closed path from its start, covering dist (for the overcut)."""
    out, left = [], dist
    n = len(pts)
    for i in range(n):
        a, b = pts[i], pts[(i + 1) % n]
        L = math.dist(a, b)
        if L >= left:
            f = left / L if L else 0
            out.append((a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f))
            return out
        out.append(b)
        left -= L
    return out


# ---------------------------------------------------------------------- bend lines
def _is_straight(pts, tol=1e-3):
    if len(pts) < 2:
        return False
    a, b = pts[0], pts[-1]
    L = math.dist(a, b)
    if L < 1e-6:
        return False
    return all(abs((b[0] - a[0]) * (a[1] - q[1]) - (a[0] - q[0]) * (b[1] - a[1])) / L <= tol for q in pts)


def _seg_key(p):
    a, b = sorted([(round(p[0][0], 4), round(p[0][1], 4)), (round(p[-1][0], 4), round(p[-1][1], 4))])
    return a + b


def _dist_seg(q, a, b):
    dx, dy = b[0] - a[0], b[1] - a[1]
    L2 = dx * dx + dy * dy
    t = 0.0 if L2 == 0 else max(0.0, min(1.0, ((q[0] - a[0]) * dx + (q[1] - a[1]) * dy) / L2))
    return math.dist(q, (a[0] + t * dx, a[1] + t * dy))


def _dist_to_path(q, pts):
    n = len(pts)
    return min(_dist_seg(q, pts[i], pts[(i + 1) % n]) for i in range(n))


def _perforate(bends, contours, s, warnings):
    """Slots along each bend line, only where the line crosses metal (inside an outline, outside holes).

    The torch runs on the line, so each slot is kerf wider and kerf longer than its path: path gaps are
    tab + kerf and the ends stay end + kerf/2 from the edge, so the metal left is exactly what was asked."""
    import pyclipper
    pc = pyclipper.Pyclipper()
    pc.AddPaths([[(round(x * SCALE), round(y * SCALE)) for x, y in c.pts] for c in contours], pyclipper.PT_CLIP, True)
    for p in bends:
        pc.AddPath([(round(x * SCALE), round(y * SCALE)) for x, y in p], pyclipper.PT_SUBJECT, False)
    tree = pc.Execute2(pyclipper.CT_INTERSECTION, pyclipper.PFT_NONZERO, pyclipper.PFT_EVENODD)
    spans = [[(x / SCALE, y / SCALE) for x, y in path] for path in pyclipper.OpenPathsFromPolyTree(tree)]
    by_area = sorted((c for c in contours if not c.is_hole), key=lambda c: c.area)
    slots, short = [], 0
    gap, end = s.bend_tab_in + s.kerf_in, s.bend_end_in + s.kerf_in / 2
    for span in spans:
        a, b = span[0], span[-1]
        L = math.dist(a, b)
        usable = L - 2 * end
        min_slot = max(2 * s.kerf_in, 0.1)
        if usable < min_slot:
            short += 1
            continue
        n = max(1, round((usable + gap) / (s.bend_slot_in + gap)))
        while n > 1 and (usable - (n - 1) * gap) / n < min_slot:
            n -= 1
        slot = (usable - (n - 1) * gap) / n
        ux, uy = (b[0] - a[0]) / L, (b[1] - a[1]) / L
        mid = ((a[0] + b[0]) / 2, (a[1] + b[1]) / 2)
        owner = next((c for c in by_area if point_in(mid, c.pts, c.bb)), None)
        for i in range(n):
            d0 = end + i * (slot + gap)
            p0 = (a[0] + ux * d0, a[1] + uy * d0)
            p1 = (a[0] + ux * (d0 + slot), a[1] + uy * (d0 + slot))
            c = Contour.__new__(Contour)
            c.pts = c.path = [p0, p1]
            c.layer, c.area = "bend", 0.0
            c.bb = c.path_bb = bbox([p0, p1])
            c.parent, c.children = owner, []
            c.depth = owner.depth + 1 if owner else 0
            c.is_hole, c.diameter, c.lead, c.start, c.open = False, 0.0, None, None, True
            slots.append(c)
    if short:
        warnings.append(f"{short} bend-line section(s) too short for a slot after {s.bend_end_in:g} in end clearance: "
                        "not perforated.")
    if bends and not spans:
        warnings.append("Bend lines found, but none crosses the part: not perforated.")
    return slots, len(bends)


# ---------------------------------------------------------------------- main entry
def dxf_to_gcode(data, settings=None, name="part.dxf"):
    """Returns (gcode_text, report dict). Raises CamError for unusable input."""
    s = settings if isinstance(settings, CamSettings) else CamSettings.from_dict(settings or {})
    warnings = []
    stats = {"unsupported": {}, "joined": 0}
    doc = read_dxf(data)
    counts = layer_summary(doc)
    layers = s.layers if s.layers is not None else default_layers(counts)
    k, unit_name = _units(doc, s, warnings)

    pieces = _flatten(doc, set(layers), k, s, stats)
    if not pieces:
        raise CamError(f"nothing to cut on layers {layers}. Layers in the file: {counts}")
    bend_re = re.compile(s.bend_layer_pattern, re.I)
    named_bends = [p for l, p, c, d in pieces if not c and bend_re.search(l)]
    dashed_ends = {_seg_key(p) for l, p, c, d in pieces if not c and d and _is_straight(p)}
    pieces = [x for x in pieces if x[2] or not bend_re.search(x[0])]
    if not pieces:
        raise CamError(f"nothing to cut on layers {layers} (only bend lines). Layers in the file: {counts}")
    closed, leftovers = _chain(pieces, s.join_tol_in, stats)
    # dashed straight lines that didn't join into a shape are bend-line candidates (checked below)
    dashed_lines = [p for l, p in leftovers if _is_straight(p) and _seg_key(p) in dashed_ends]
    leftovers = [(l, p) for l, p in leftovers if not (_is_straight(p) and _seg_key(p) in dashed_ends)]
    leftovers = [(l, p) for l, p in leftovers
                 if sum(math.dist(p[i], p[i + 1]) for i in range(len(p) - 1)) > s.join_tol_in]
    if leftovers:
        total = sum(sum(math.dist(p[i], p[i + 1]) for i in range(len(p) - 1)) for _, p in leftovers)
        warnings.append(f"{len(leftovers)} open path(s) ({total:.2f} in) don't form closed shapes and are "
                        "left out. Check the drawing for gaps.")
    contours, seen, dupes, tiny = [], set(), 0, 0
    for layer, pts in closed:
        if len(pts) < 3:
            tiny += 1
            continue
        c = Contour(pts, layer)
        if c.area < (s.tolerance_in * 4) ** 2:
            tiny += 1
            continue
        sig = (round(c.area, 5), *(round(v, 4) for v in c.bb))
        if sig in seen:
            dupes += 1
            continue
        seen.add(sig)
        contours.append(c)
    if dupes:
        warnings.append(f"{dupes} duplicate shape(s) drawn on top of each other: cut once.")
    if tiny:
        warnings.append(f"{tiny} degenerate shape(s) (no area) ignored.")
    if not contours:
        raise CamError("no closed shapes to cut")
    _nest(contours)

    # bend lines: named-layer ones always; dashed straight lines only if both ends sit on a contour edge
    # (so hole centre marks and other construction lines are never mistaken for bends)
    touch = max(0.02, 4 * s.join_tol_in)
    bends = list(named_bends)
    not_bends = 0
    for p in dashed_lines:
        if all(any(_dist_to_path(end, c.pts) <= touch for c in contours) for end in (p[0], p[-1])):
            bends.append(p)
        else:
            not_bends += 1
    if not_bends:
        warnings.append(f"{not_bends} dashed line(s) ignored: not bend lines (they don't run edge to edge).")
    slots, bend_count = [], 0
    if bends and s.bend_mode == "perforate":
        slots, bend_count = _perforate(bends, contours, s, warnings)
    elif bends:
        warnings.append(f"{len(bends)} bend line(s) not cut (bend lines: ignore).")

    # kerf offset; contours that vanish (holes smaller than the kerf) are skipped
    cuts, skipped, split = [], 0, []
    for c in contours:
        delta = (-1 if c.is_hole else 1) * s.kerf_in / 2
        res = _offset(c.pts, delta, s.tolerance_in)
        res = [r for r in res if len(r) >= 3 and abs(area(r)) > 1e-8]
        if not res:
            skipped += 1
            continue
        if len(res) > 1:
            split.append(f"({c.bb[0]:.2f}, {c.bb[1]:.2f})")
        c.diameter = 2 * math.sqrt(c.area / math.pi)
        for r in res:
            cw = (area(r) < 0)
            want_cw = (not c.is_hole) != s.reverse
            if cw != want_cw:
                r = r[::-1]
            piece = Contour.__new__(Contour)
            for attr in ("layer", "area", "bb", "depth", "parent", "children", "is_hole", "diameter"):
                setattr(piece, attr, getattr(c, attr))
            piece.pts = c.pts
            piece.open = False
            piece.path = r
            piece.path_bb = bbox(r)
            cuts.append((c, piece))
    if split:
        warnings.append(f"{len(split)} shape(s) have sections narrower than the kerf and split into pieces, e.g. near "
                        f"{', '.join(split[:3])} (drawing units after scaling, before the margin shift). Detail may be too fine for plasma.")
    if skipped:
        warnings.append(f"{skipped} hole(s) smaller than the kerf ({s.kerf_in} in) skipped.")

    obstacles = _Obstacles([p.path for _, p in cuts])
    no_lead = 0
    for _, p in cuts:
        p.path, p.lead = _choose_start(p, s, obstacles)
        if p.lead is None and s.lead_in_in > 0:
            no_lead += 1
        small = p.is_hole and p.diameter <= s.small_hole_in
        p.feed = s.feed_ipm * (s.small_hole_feed_pct / 100 if small else 1)
    if no_lead:
        warnings.append(f"{no_lead} contour(s) had no room for a lead-in and pierce on the line.")

    for src in slots:
        src.feed = s.feed_ipm
        cuts.append((src, src))
    ordered = _order(cuts, s.order, s.feed_ipm)
    gcode, extent = _emit(ordered, s, name, unit_name, counts, layers)
    holes = sum(1 for _, p in cuts if p.is_hole)
    cuts_closed = [(c, p) for c, p in cuts if not p.open]
    report = {
        "bend_lines": bend_count, "bend_slots": len(slots),
        "name": name, "units": unit_name, "layers": counts, "layers_used": layers,
        "contours": len(cuts_closed), "outlines": len(cuts_closed) - holes, "holes": holes,
        "small_holes": sum(1 for _, p in cuts if p.is_hole and p.diameter <= s.small_hole_in),
        "joined_pieces": stats["joined"], "unsupported": stats["unsupported"],
        "extent_in": extent, "warnings": warnings, "settings": s.to_dict(),
    }
    if stats["unsupported"]:
        warnings.append("Unsupported entities ignored: " +
                        ", ".join(f"{t} x{n}" for t, n in stats["unsupported"].items()))
    return gcode, report


HEAT_TAU_S = 30.0          # how long heat lingers in the model (seconds, e-folding)
HEAT_RADIUS_IN = 1.0       # heat spreads over roughly this distance
RAPID_IPM_EST = 200.0      # for estimating time between cuts


def _order(cuts, strategy="nearest", feed_ipm=60.0):
    """Cut order. Hard rule: a contour only after every contour inside it (holes before their outline).

    nearest: shortest travel to the next available contour.
    spread:  next available contour where the sheet is coolest. Heat model: each finished cut leaves heat
             proportional to its length at its centre, fading with time (HEAT_TAU_S) and with distance
             (1 / (d^2 + HEAT_RADIUS_IN^2)). Travel distance only breaks near-ties."""
    srcs = {id(src): src for src, _ in cuts}
    pieces = {}
    for src, piece in cuts:
        pieces.setdefault(id(src), []).append(piece)

    def cut_parent(src):                     # nearest ancestor that is actually cut
        a = src.parent
        while a is not None and id(a) not in srcs:
            a = a.parent
        return a

    blocking = {k: 0 for k in srcs}          # cut contours inside each contour still to do
    for src in srcs.values():
        par = cut_parent(src)
        if par is not None:
            blocking[id(par)] += 1
    remaining = {k: len(v) for k, v in pieces.items()}
    avail = [p for k, v in pieces.items() if blocking[k] == 0 for p in v]
    owner = {id(p): k for k, v in pieces.items() for p in v}

    def length(p):
        pts = p.path
        if p.open:
            return sum(math.dist(pts[i], pts[i + 1]) for i in range(len(pts) - 1))
        return sum(math.dist(pts[i], pts[(i + 1) % len(pts)]) for i in range(len(pts)))

    def centre(p):
        bb = p.path_bb
        return ((bb[0] + bb[2]) / 2, (bb[1] + bb[3]) / 2)

    out, pos, t, heat = [], (0.0, 0.0), 0.0, []
    while avail:
        def entry_dist(p):
            return math.dist(pos, p.lead or p.path[0])
        if strategy == "spread" and heat:
            def score(p):
                c = centre(p)
                h = sum(e * math.exp(-(t - ti) / HEAT_TAU_S) / (math.dist(c, hc) ** 2 + HEAT_RADIUS_IN ** 2)
                        for hc, ti, e in heat)
                return h * (1 + 0.02 * entry_dist(p))     # travel only nudges near-equal choices
            best = min(avail, key=score)
        else:
            best = min(avail, key=entry_dist)
        avail.remove(best)
        out.append(best)
        L = length(best)
        t += entry_dist(best) / RAPID_IPM_EST * 60 + L / feed_ipm * 60
        heat.append((centre(best), t, L))
        pos = best.path[-1] if best.open else best.path[0]
        k = owner[id(best)]
        remaining[k] -= 1
        if remaining[k] == 0:
            par = cut_parent(srcs[k])
            if par is not None:
                blocking[id(par)] -= 1
                if blocking[id(par)] == 0:
                    avail.extend(pieces[id(par)])
    return out


def _emit(ordered, s, name, unit_name, counts, layers):
    pts_all = [pt for p in ordered for pt in p.path] + [p.lead for p in ordered if p.lead]
    x0, y0, x1, y1 = bbox(pts_all)
    if s.origin == "lower_left":
        dx, dy = s.margin_in - x0, s.margin_in - y0
    else:
        dx = dy = 0.0

    def f(v):
        t = f"{v:.5f}".rstrip("0").rstrip(".")
        return "0" if t in ("-0", "") else t

    def xy(p):
        return f"X{f(p[0] + dx)} Y{f(p[1] + dy)}"

    holes = sum(1 for p in ordered if p.is_hole)
    nslots = sum(1 for p in ordered if p.open)
    lines = [
        f"(Generated by crossfire cam from {re.sub(r'[()]', '', name)})",
        f"(units {unit_name}, kerf {s.kerf_in} in, feed {s.feed_ipm:g} ipm, small holes <= {s.small_hole_in} in at "
        f"{s.small_hole_feed_pct:g}%, lead-in {s.lead_in_in} in, overcut {s.overcut_in} in)",
        f"({len(ordered) - holes - nslots} outlines, {holes} holes; layers: {', '.join(re.sub(r'[()]', '', l) for l in layers)})",
        *([f"({nslots} bend-line slots: {s.bend_slot_in:g} in slots, {s.bend_tab_in:g} in tabs, {s.bend_end_in:g} in from edges)"]
          if nslots else []),
        "G20 G90 G17 G40 G94",
    ]
    feed = None
    for p in ordered:
        if p.open:                                 # bend-line slot: pierce on the line, straight cut, off
            lines.append(f"G0 {xy(p.path[0])}")
            lines.append("M3")
            for pt in p.path[1:]:
                fw = ""
                if feed != p.feed:
                    feed = p.feed
                    fw = f" F{f(feed)}"
                lines.append(f"G1 {xy(pt)}{fw}")
            lines.append("M5")
            continue
        start = p.lead or p.path[0]
        lines.append(f"G0 {xy(start)}")
        lines.append("M3")
        cmd = []
        if p.lead:
            cmd.append(p.path[0])
        cmd += p.path[1:] + [p.path[0]]
        if s.overcut_in > 0:
            cmd += _walk(p.path, s.overcut_in)
        for i, pt in enumerate(cmd):
            fw = ""
            if feed != p.feed:
                feed = p.feed
                fw = f" F{f(feed)}"
            lines.append(f"G1 {xy(pt)}{fw}")
        lines.append("M5")
    lines.append("M30")
    extent = [x0 + dx, y0 + dy, x1 + dx, y1 + dy]
    return "\n".join(lines) + "\n", extent
