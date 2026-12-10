"""Cut-chart tests: shipped charts load, recommendations are honest about missing data, kerf calibration."""

import unittest

from crossfire import cutchart
from crossfire.gcode import Line, parse


class CutChartTests(unittest.TestCase):
    def setUp(self):
        self.charts = cutchart.load_charts([cutchart.SHIPPED])

    def test_shipped_charts_load_and_values_match_source(self):
        self.assertEqual(set(self.charts), {"razorweld45", "powermax45-t45m"})
        rw = {r["id"]: r for r in self.charts["razorweld45"]["materials"]["Mild steel"]}
        self.assertEqual(len([r for r in rw.values() if not r.get("interpolated")]), 8)
        r = rw["10 Ga @ 40 A"]
        self.assertEqual((r["speed_ipm"], r["pierce_delay_s"], r["arc_voltage"]), (98, 0.5, 146))
        self.assertAlmostEqual(r["thickness_in"], 3.4 / 25.4, places=4)
        self.assertEqual(set(self.charts["razorweld45"]["materials"]), {"Mild steel", "Stainless steel", "Aluminum"})
        hy = {r["id"]: r for r in self.charts["powermax45-t45m"]["materials"]["Mild steel"]}
        self.assertEqual(hy["1/4 in @ 45 A"]["speed_ipm"], 60)
        self.assertIn("16 Ga @ 30 A", hy)
        self.assertIn("16 Ga @ 45 A", hy)                  # same thickness, two currents

    def test_eighth_inch_is_interpolated_not_invented(self):
        rows = {r["id"]: r for r in self.charts["razorweld45"]["materials"]["Mild steel"]}
        r = rows["1/8 in @ 40 A (interpolated)"]
        self.assertTrue(r["interpolated"])
        self.assertTrue(98 < r["speed_ipm"] < 221)          # between 10 Ga and 14 Ga
        self.assertAlmostEqual(r["speed_ipm"], 110.8, places=1)
        self.assertEqual(r["pierce_delay_s"], 0.5)
        rec = cutchart.recommend(self.charts, "razorweld45", "Mild steel", r["id"], "", 0.06, {})
        self.assertEqual(rec["amps"], 40)
        self.assertTrue(any("Interpolated" in n for n in rec["notes"]))
        self.assertNotIn("10 Ga @ 40 A (interpolated)", rows)  # real rows are not duplicated

    def test_custom_thickness_no_extrapolation(self):
        rec = cutchart.recommend(self.charts, "razorweld45", "Mild steel", "custom:0.16", "", 0.06, {})
        self.assertTrue(63 < rec["speed_ipm"] < 98)
        with self.assertRaises(cutchart.ChartError):
            cutchart.recommend(self.charts, "razorweld45", "Mild steel", "custom:0.3", "", 0.06, {})
        thin = cutchart.recommend(self.charts, "razorweld45", "Mild steel", "custom:0.0748", "", 0.06, {})
        self.assertEqual(thin["speed_ipm"], 221)            # matches a real row: chart value
        with self.assertRaises(cutchart.ChartError):
            cutchart.recommend(self.charts, "razorweld45", "Mild steel", "custom:abc", "", 0.06, {})

    def test_recommendation_razorweld(self):
        r = cutchart.recommend(self.charts, "razorweld45", "Mild steel", "1/4 in @ 40 A", "1.0 mm", 0.07, {})
        self.assertEqual((r["amps"], r["speed_ipm"], r["pierce_delay_s"]), (40, 48.0, 1.0))
        self.assertEqual(r["torch_height_in"], 0.07)       # chart has none: the operator's setting
        self.assertIn("your setting", r["torch_height_source"])
        self.assertIsNone(r["kerf_in"])
        self.assertTrue(any("Kerf not measured" in n for n in r["notes"]))

    def test_missing_pierce_delay_is_not_invented(self):
        r = cutchart.recommend(self.charts, "razorweld45", "Mild steel", "16 Ga @ 25 A")
        self.assertIsNone(r["pierce_delay_s"])
        self.assertTrue(any("no pierce delay" in n for n in r["notes"]))

    def test_speed_capped_and_no_z_note(self):
        r = cutchart.recommend(self.charts, "powermax45-t45m", "Mild steel", "16 Ga @ 45 A")
        self.assertEqual((r["chart_speed_ipm"], r["speed_ipm"]), (350.0, 300.0))
        self.assertEqual(r["torch_height_in"], 0.06)
        self.assertEqual(r["torch_height_source"], "chart")
        self.assertTrue(any("no Z axis" in n for n in r["notes"]))

    def test_kerf_calibration_is_per_setup(self):
        key = cutchart.kerf_key("razorweld45", "Mild steel", "10 Ga @ 40 A", "1.0 mm")
        cal = {key: 0.055}
        r = cutchart.recommend(self.charts, "razorweld45", "Mild steel", "10 Ga @ 40 A", "1.0 MM ", 0.06, cal)
        self.assertEqual((r["kerf_in"], r["kerf_source"]), (0.055, "measured"))
        r = cutchart.recommend(self.charts, "razorweld45", "Mild steel", "10 Ga @ 40 A", "1.2 mm", 0.06, cal)
        self.assertIsNone(r["kerf_in"])                     # different nozzle: not calibrated
        self.assertEqual(cutchart.kerf_from_measurement(0.945), 0.055)
        for bad in (1.0, 1.2, 0.5):
            with self.assertRaises(cutchart.ChartError):
                cutchart.kerf_from_measurement(bad)

    def test_test_square_is_one_inch_on_the_line(self):
        r = cutchart.recommend(self.charts, "razorweld45", "Mild steel", "10 Ga @ 40 A")
        p = parse(cutchart.test_square_gcode(r))
        pts = [o.end for o in p.ops if isinstance(o, Line) and o.feed][1:-1]
        xs, ys = [q[0] for q in pts], [q[1] for q in pts]
        self.assertAlmostEqual(max(xs) - min(xs), 1.0)
        self.assertAlmostEqual(max(ys) - min(ys), 1.0)
        self.assertEqual(p.warnings, [])

    def test_bad_choices(self):
        for args in (("nope", "Mild steel", "x"), ("razorweld45", "Copper", "x"), ("razorweld45", "Mild steel", "x")):
            with self.assertRaises(cutchart.ChartError):
                cutchart.recommend(self.charts, *args)


if __name__ == "__main__":
    unittest.main()
