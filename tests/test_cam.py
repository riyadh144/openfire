"""CAM tests: DXF files built with ezdxf, checked through the G-code parser. Skipped without ezdxf/pyclipper.
Run with the project venv:  .venv/bin/python -m unittest tests.test_cam"""

import io
import math
import unittest

try:
    import ezdxf  # noqa: F401
    import pyclipper  # noqa: F401
    HAVE_LIBS = True
except ImportError:
    HAVE_LIBS = False

from crossfire.gcode import Line, Torch, parse

if HAVE_LIBS:
    from crossfire.cam import CamError, dxf_to_gcode


def dxf_bytes(build, insunits=1):
    doc = ezdxf.new("R2010")
    doc.header["$INSUNITS"] = insunits
    build(doc.modelspace())
    s = io.StringIO()
    doc.write(s)
    return s.getvalue().encode()


def cuts(gcode):
    """[(feed, [points])] per pierce, lead-in included as the first move."""
    out, cur = [], None
    for op in parse(gcode).ops:
        if isinstance(op, Torch) and op.on:
            cur = [None, []]
            out.append(cur)
        elif isinstance(op, Line) and op.feed and cur is not None:
            if not cur[1]:
                cur[1].append(op.start)
            cur[1].append(op.end)
            cur[0] = op.feed
    return out


def signed_area(pts):
    return sum(pts[i][0] * pts[(i + 1) % len(pts)][1] - pts[(i + 1) % len(pts)][0] * pts[i][1]
               for i in range(len(pts))) / 2


def size(pts):
    xs, ys = [p[0] for p in pts], [p[1] for p in pts]
    return max(xs) - min(xs), max(ys) - min(ys)


def plate(msp, w=4.0, h=2.0, holes=((1, 1, 0.25), (3, 1, 0.5)), layer="CUT"):
    msp.add_lwpolyline([(0, 0), (w, 0), (w, h), (0, h)], close=True, dxfattribs={"layer": layer})
    for x, y, r in holes:
        msp.add_circle((x, y), r, dxfattribs={"layer": layer})


@unittest.skipUnless(HAVE_LIBS, "needs ezdxf and pyclipper (.venv)")
class CamTests(unittest.TestCase):
    S = {"kerf_in": 0.06, "lead_in_in": 0.15, "overcut_in": 0.0, "feed_ipm": 60, "small_hole_in": 0.6,
         "small_hole_feed_pct": 50, "margin_in": 0.25}

    def run_cam(self, build, insunits=1, **over):
        settings = dict(self.S, **over)
        return dxf_to_gcode(dxf_bytes(build, insunits), settings, "t.dxf")

    def test_plate_sizes_order_direction_feeds(self):
        g, r = self.run_cam(plate)
        self.assertEqual((r["outlines"], r["holes"], r["small_holes"]), (1, 2, 1))
        c = cuts(g)
        self.assertEqual(len(c), 3)
        *holes, outline = c                                  # holes first, outline last
        for feed, pts in holes:
            body = pts[1:]                                   # drop lead-in start point
            self.assertGreater(signed_area(body), 0)         # holes counter-clockwise
            w, _ = size(body)
            self.assertIn(round(w, 3), (round(0.5 - 0.06, 3), round(1.0 - 0.06, 3)))
            self.assertEqual(feed, 30 if w < 0.5 else 60)   # 0.5 in hole is small (<= 0.6), 1.0 in is not
        feed, pts = outline
        body = pts[1:]
        self.assertLess(signed_area(body), 0)                # outline clockwise
        w, h = size(body)
        self.assertAlmostEqual(w, 4.06, places=3)
        self.assertAlmostEqual(h, 2.06, places=3)

    def test_lead_ins_start_in_scrap(self):
        g, _ = self.run_cam(plate)
        c = cuts(g)
        hole_lead = c[0][1][0]
        hole_pts = c[0][1][1:]
        cx = sum(p[0] for p in hole_pts) / len(hole_pts)
        cy = sum(p[1] for p in hole_pts) / len(hole_pts)
        r_path = max(math.dist((cx, cy), p) for p in hole_pts)
        self.assertLess(math.dist((cx, cy), hole_lead), r_path)          # inside the hole
        out_lead = c[-1][1][0]
        xs = [p[0] for p in c[-1][1][1:]]
        ys = [p[1] for p in c[-1][1][1:]]
        inside = min(xs) < out_lead[0] < max(xs) and min(ys) < out_lead[1] < max(ys)
        self.assertFalse(inside)                                          # outside the plate
        self.assertAlmostEqual(math.dist(c[-1][1][0], c[-1][1][1]), 0.15, places=4)

    def test_margin_origin(self):
        g, r = self.run_cam(plate, lead_in_in=0)
        x0, y0, x1, y1 = r["extent_in"]
        self.assertAlmostEqual(x0, 0.25)
        self.assertAlmostEqual(y0, 0.25)
        self.assertAlmostEqual(x1 - x0, 4.06, places=3)

    def test_mm_units_from_header(self):
        def build(msp):
            msp.add_lwpolyline([(0, 0), (101.6, 0), (101.6, 50.8), (0, 50.8)], close=True)
        g, r = self.run_cam(build, insunits=4, lead_in_in=0)
        self.assertEqual(r["units"], "mm")
        w, h = size(cuts(g)[0][1])
        self.assertAlmostEqual(w, 4.06, places=3)

    def test_units_guess_and_override(self):
        def build(msp):
            msp.add_lwpolyline([(0, 0), (200, 0), (200, 100), (0, 100)], close=True)
        g, r = self.run_cam(build, insunits=0, lead_in_in=0)
        self.assertEqual(r["units"], "mm")
        self.assertTrue(any("units" in w for w in r["warnings"]))
        g, r = self.run_cam(lambda m: m.add_lwpolyline([(0, 0), (2, 0), (2, 1), (0, 1)], close=True),
                            insunits=0, lead_in_in=0)
        self.assertEqual(r["units"], "in")                       # small drawing without units: inches
        g, r = self.run_cam(build, insunits=0, lead_in_in=0, units="in", scale=0.01)
        self.assertEqual(r["units"], "in")                       # explicit units + scale
        self.assertAlmostEqual(size(cuts(g)[0][1])[0], 2.06, places=3)

    def test_open_lines_are_joined(self):
        def build(msp):
            pts = [(0, 0), (2, 0), (2, 1), (0, 1)]
            order = [(1, 2), (3, 0), (0, 1), (2, 3)]          # shuffled, some reversed
            for a, b in order:
                msp.add_line(pts[b], pts[a]) if a == 3 else msp.add_line(pts[a], pts[b])
        g, r = self.run_cam(build, lead_in_in=0)
        self.assertEqual(r["outlines"], 1)
        self.assertEqual(r["joined_pieces"], 4)
        w, h = size(cuts(g)[0][1])
        self.assertAlmostEqual(w, 2.06, places=3)

    def test_gap_reported(self):
        def build(msp):
            msp.add_lwpolyline([(0, 0), (2, 0), (2, 1), (0.5, 1)])            # open: gap at the end
            msp.add_circle((5, 5), 0.5)
        _, r = self.run_cam(build)
        self.assertTrue(any("open path" in w for w in r["warnings"]))
        self.assertEqual(r["outlines"], 1)

    def test_duplicates_cut_once(self):
        def build(msp):
            plate(msp)
            msp.add_circle((1, 1), 0.25)
        _, r = self.run_cam(build)
        self.assertEqual(r["holes"], 2)
        self.assertTrue(any("duplicate" in w for w in r["warnings"]))

    def test_sheet_layer_excluded_and_layer_choice(self):
        def build(msp):
            msp.add_lwpolyline([(-1, -1), (10, -1), (10, 10), (-1, 10)], close=True, dxfattribs={"layer": "SHEET"})
            plate(msp)
        _, r = self.run_cam(build)
        self.assertEqual(r["layers_used"], ["CUT"])
        self.assertEqual(r["outlines"], 1)
        _, r = self.run_cam(build, layers=["SHEET", "CUT"])
        # sheet = outline, plate = hole in it, the plate's circles = parts inside that hole
        self.assertEqual((r["outlines"], r["holes"]), (3, 1))

    def test_island_inside_hole_cut_before_hole(self):
        def build(msp):
            msp.add_lwpolyline([(0, 0), (6, 0), (6, 6), (0, 6)], close=True)      # part
            msp.add_lwpolyline([(1, 1), (5, 1), (5, 5), (1, 5)], close=True)      # big hole
            msp.add_circle((3, 3), 1.0)                                           # island part in the hole
            msp.add_circle((3, 3), 0.3)                                           # hole in the island
        g, r = self.run_cam(build, lead_in_in=0)
        self.assertEqual((r["outlines"], r["holes"]), (2, 2))
        widths = [round(size(pts)[0], 2) for _, pts in cuts(g)]
        self.assertEqual(widths, [0.54, 2.06, 3.94, 6.06])     # innermost first, outermost last

    def test_spread_order_keeps_rules_and_spreads_heat(self):
        def grid(msp):
            msp.add_lwpolyline([(0, 0), (12, 0), (12, 8), (0, 8)], close=True)
            for i in range(6):
                for j in range(4):
                    msp.add_circle((1 + 2 * i, 1 + 2 * j), 0.25)
        res = {}
        for order in ("nearest", "spread"):
            g, r = self.run_cam(grid, lead_in_in=0, order=order)
            c = cuts(g)
            cent = [(sum(p[0] for p in pts) / len(pts), sum(p[1] for p in pts) / len(pts)) for _, pts in c]
            self.assertAlmostEqual(size(c[-1][1])[0], 12.06, places=2)        # outline still last
            res[order] = sum(math.dist(cent[i], cent[i + 1]) for i in range(len(cent) - 2)) / (len(cent) - 2)
        self.assertGreater(res["spread"], 2 * res["nearest"])
        # nesting rule holds in spread mode too
        def nested(msp):
            msp.add_lwpolyline([(0, 0), (6, 0), (6, 6), (0, 6)], close=True)
            msp.add_lwpolyline([(1, 1), (5, 1), (5, 5), (1, 5)], close=True)
            msp.add_circle((3, 3), 1.0)
            msp.add_circle((3, 3), 0.3)
            msp.add_circle((5.5, 5.5), 0.2)
        g, _ = self.run_cam(nested, lead_in_in=0, order="spread")
        widths = [round(size(pts)[0], 2) for _, pts in cuts(g)]
        for inner, outer in ((0.54, 2.06), (2.06, 3.94), (3.94, 6.06), (0.34, 6.06)):
            self.assertLess(widths.index(inner), widths.index(outer))
        with self.assertRaises(CamError):
            self.run_cam(grid, order="random")

    def test_hole_smaller_than_kerf_skipped(self):
        g, r = self.run_cam(lambda m: plate(m, holes=((1, 1, 0.02),)))
        self.assertEqual(r["holes"], 0)
        self.assertTrue(any("smaller than the kerf" in w for w in r["warnings"]))

    def test_lead_in_never_starts_inside_neighbour_part(self):
        def build(msp):
            for i in range(4):                                  # parts 0.1 in apart
                x = i * 1.1
                msp.add_lwpolyline([(x, 0), (x + 1, 0), (x + 1, 1), (x, 1)], close=True)
        g, r = self.run_cam(build, lead_in_in=0.3)
        c = cuts(g)
        parts = [pts[1:] for _, pts in c]
        for _, pts in c:
            lead = pts[0]
            for body in parts:
                xs, ys = [p[0] for p in body], [p[1] for p in body]
                self.assertFalse(min(xs) < lead[0] < max(xs) and min(ys) < lead[1] < max(ys))

    def test_arcs_splines_and_blocks(self):
        def build(msp):
            doc = msp.doc
            blk = doc.blocks.new("HOLE")
            blk.add_circle((0, 0), 0.25)
            msp.add_lwpolyline([(0, 0, 0, 0, 0), (3, 0, 0, 0, 1), (3, 2), (0, 2)], close=True, format="xyseb")
            msp.add_blockref("HOLE", (1, 1))
            msp.add_spline([(1.8, 0.8), (2.2, 0.7), (2.4, 1.2), (2.0, 1.4), (1.7, 1.1), (1.8, 0.8)])
            msp.add_text("ignore me", dxfattribs={"insert": (0, 0)})
        g, r = self.run_cam(build, lead_in_in=0)
        self.assertEqual(r["outlines"], 1)
        self.assertEqual(r["holes"], 2)                          # block circle + spline
        w, h = size(cuts(g)[-1][1])
        self.assertAlmostEqual(w, 3 + 1 + 0.06, places=2)      # bulge 1 = half circle of radius 1 on the right

    def test_overcut_and_gcode_parses_cleanly(self):
        g, _ = self.run_cam(plate, overcut_in=0.05)
        p = parse(g)
        self.assertEqual(p.warnings, [])
        self.assertEqual(sum(1 for o in p.ops if isinstance(o, Torch) and o.on), 3)

    def test_bad_input(self):
        with self.assertRaises(CamError):
            dxf_to_gcode(b"this is not a dxf", self.S)
        with self.assertRaises(CamError):
            self.run_cam(lambda m: m.add_text("only text"))
        with self.assertRaises(CamError):
            self.run_cam(plate, kerf_in=5)



def bent_flat(msp, dashed=False):
    """6 x 4 in flat, a 0.5 in hole crossing nothing, bend lines at y=1 (BEND layer) and y=3 (dashed or not)."""
    if "DASHED" not in msp.doc.linetypes:
        msp.doc.linetypes.add("DASHED", [0.5, 0.25, -0.25])
    msp.add_lwpolyline([(0, 0), (6, 0), (6, 4), (0, 4)], close=True)
    msp.add_circle((1, 2), 0.25)
    msp.add_line((0, 1), (6, 1), dxfattribs={"layer": "BEND"})
    msp.add_line((0, 3), (6, 3), dxfattribs={"linetype": "DASHED" if dashed else "CONTINUOUS"})
    msp.add_line((0.6, 2), (1.4, 2), dxfattribs={"linetype": "DASHED"})       # hole centre mark


@unittest.skipUnless(HAVE_LIBS, "needs ezdxf and pyclipper (.venv)")
class BendTests(unittest.TestCase):
    S = {"kerf_in": 0.06, "overcut_in": 0.0, "margin_in": 0.25, "bend_slot_in": 1.0, "bend_tab_in": 0.25,
         "bend_end_in": 0.25}

    def run_cam(self, build, **over):
        return dxf_to_gcode(dxf_bytes(build), dict(self.S, **over), "t.dxf")

    def test_slots_leave_exact_tabs_and_ends(self):
        g, rep = self.run_cam(lambda m: bent_flat(m, dashed=True))
        self.assertEqual((rep["outlines"], rep["holes"], rep["bend_lines"]), (1, 1, 2))
        slots = [pts for _, pts in cuts(g) if len(pts) == 2]
        self.assertEqual(len(slots), rep["bend_slots"])
        self.assertEqual(len(slots), 8)                               # 4 per 6 in line
        self.assertTrue(any("centre" in w or "dashed" in w for w in rep["warnings"]))   # centre mark ignored
        for y in {round(p[0][1], 4) for p in slots}:
            row = sorted((sorted([a[0], b[0]]) for a, b in slots if abs(a[1] - y) < 1e-6))
            edge0, edge1 = row[0][0] - 0.03, row[-1][1] + 0.03          # cut edge = path +- kerf/2
            outline_x0 = min(p[0] for _, pts in cuts(g) for p in pts if len(pts) > 2) + 0.03
            self.assertAlmostEqual(edge0 - outline_x0, 0.25, places=3)  # metal at the end
            for (a0, a1), (b0, b1) in zip(row, row[1:]):
                self.assertAlmostEqual((b0 - 0.03) - (a1 + 0.03), 0.25, places=3)   # tab metal
            self.assertAlmostEqual(row[0][1] - row[0][0], 1.1275, places=3)

    def test_outline_last_and_slots_inside(self):
        for order in ("nearest", "spread"):
            g, _ = self.run_cam(lambda m: bent_flat(m, dashed=True), order=order)
            cs = cuts(g)
            self.assertGreater(len(cs[-1][1]), 4, order)                # outline is the last pierce
            self.assertTrue(all(len(p) == 2 for _, p in cs[:-2] if len(p) == 2))

    def test_continuous_line_is_not_a_bend_and_ignore_mode(self):
        g, rep = self.run_cam(lambda m: bent_flat(m, dashed=False))
        self.assertEqual(rep["bend_lines"], 1)                         # only the BEND layer one
        g, rep = self.run_cam(lambda m: bent_flat(m, dashed=True), bend_mode="ignore")
        self.assertEqual(rep["bend_slots"], 0)
        self.assertTrue(any("not cut" in w for w in rep["warnings"]))

    def test_bend_crossing_a_hole_is_split(self):
        def build(m):
            m.add_lwpolyline([(0, 0), (8, 0), (8, 4), (0, 4)], close=True)
            m.add_lwpolyline([(3, 1.5), (5, 1.5), (5, 2.5), (3, 2.5)], close=True)    # cut-out on the bend
            m.add_line((0, 2), (8, 2), dxfattribs={"layer": "Bend lines"})
        g, rep = self.run_cam(build)
        xs = sorted(x for _, pts in cuts(g) if len(pts) == 2 for x in (pts[0][0], pts[1][0]))
        self.assertFalse(any(3.3 < x < 5.3 for x in xs), xs)          # no slot inside the cut-out

    def test_only_bend_lines_is_an_error(self):
        with self.assertRaises(CamError):
            self.run_cam(lambda m: m.add_line((0, 0), (5, 0), dxfattribs={"layer": "BEND"}))


if __name__ == "__main__":
    unittest.main()
