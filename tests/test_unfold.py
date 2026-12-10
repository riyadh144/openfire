"""STEP unfolding (FreeCAD + SheetMetal, run as a separate program) and the flat-pattern DXF it becomes."""

import math
import os
import tempfile
import unittest
from pathlib import Path

try:
    import ezdxf  # noqa: F401
    import pyclipper  # noqa: F401
    HAVE_LIBS = True
except ImportError:
    HAVE_LIBS = False

from crossfire import unfold

BRACKET = Path(__file__).parent / "data" / "l_bracket.step"
SHARP_BOX = Path(__file__).parent / "data" / "sharp_box.step"     # plain shelled box, sharp corners
HAVE_FREECAD = unfold.available()


@unittest.skipUnless(HAVE_LIBS, "needs ezdxf and pyclipper (.venv)")
class FlatDxfTests(unittest.TestCase):
    RES = {"wires": [[[0, 0], [100, 0], [100, 50], [0, 50], [0, 0]],
                     [[20, 20], [30, 20], [30, 30], [20, 30], [20, 20]]],
           "bends": [{"p0": [60, 0], "p1": [60, 50], "angle_deg": 90, "radius_mm": 2}]}

    def test_flat_dxf_layers_and_cam(self):
        from crossfire.cam import dxf_to_gcode
        dxf = unfold.flat_to_dxf(self.RES)
        g, rep = dxf_to_gcode(dxf, {"kerf_in": 0.06}, "f.dxf")
        self.assertEqual(rep["units"], "mm")
        self.assertEqual((rep["outlines"], rep["holes"], rep["bend_lines"]), (1, 1, 1))
        self.assertGreaterEqual(rep["bend_slots"], 1)
        self.assertEqual(rep["warnings"], [])


@unittest.skipUnless(HAVE_LIBS and HAVE_FREECAD, "needs FreeCAD with the SheetMetal add-on")
class FreeCadUnfoldTests(unittest.TestCase):
    def test_bracket_flat_length_matches_bend_allowance(self):
        dxf, info = unfold.step_to_dxf(BRACKET.read_bytes(), 0.44, name="l_bracket.step")
        expect = 46 + 26 + (2 + 0.44 * 1) * math.pi / 2
        self.assertAlmostEqual(info["flat_mm"][0], expect, places=2)
        self.assertAlmostEqual(info["flat_mm"][1], 80, places=3)
        self.assertAlmostEqual(info["thickness_mm"], 1.0, places=3)
        self.assertEqual(len(info["bends"]), 1)
        self.assertAlmostEqual(info["bends"][0]["angle_deg"], 90, places=1)
        _, info2 = unfold.step_to_dxf(BRACKET.read_bytes(), 0.30, name="l_bracket.step")
        self.assertAlmostEqual(info2["flat_mm"][0], 46 + 26 + (2 + 0.30) * math.pi / 2, places=2)

    def test_sharp_cornered_box_is_converted_and_keeps_outside_size(self):
        dxf, info = unfold.step_to_dxf(SHARP_BOX.read_bytes(), 0.44, name="sharp_box.step")
        cv = info["converted"]
        self.assertIsNotNone(cv)
        self.assertEqual((cv["bends"], cv["rips"], cv["holes"]), (4, 4, 2))
        self.assertAlmostEqual(cv["size_error_mm"], 0, places=2)
        bd = 2 * (2 + 2) - (2 + 0.44 * 2) * math.pi / 2           # bend deduction, inside radius = thickness = 2
        self.assertAlmostEqual(info["flat_mm"][0], 100 + 80 - 2 * bd, places=2)
        self.assertAlmostEqual(info["flat_mm"][1], 80 + 80 - 2 * bd, places=2)
        self.assertEqual(len(info["bends"]), 4)
        from crossfire.cam import dxf_to_gcode
        g, rep = dxf_to_gcode(dxf, {"kerf_in": 0.06}, "f.dxf")
        self.assertEqual((rep["outlines"], rep["holes"], rep["bend_lines"]), (1, 2, 4))
        _, info4 = unfold.step_to_dxf(SHARP_BOX.read_bytes(), 0.44, name="sharp_box.step", radius_mm=4)
        bd4 = 2 * (4 + 2) - (4 + 0.44 * 2) * math.pi / 2
        self.assertAlmostEqual(info4["flat_mm"][0], 180 - 2 * bd4, places=2)

    def test_not_sheet_metal_is_a_clear_error(self):
        with self.assertRaises(unfold.UnfoldError):
            unfold.step_to_dxf(b"ISO-10303-21;\nEND-ISO-10303-21;\n", name="junk.step")

    def test_machine_loads_step_and_regenerates_with_new_k(self):
        from crossfire.app import Machine
        from crossfire.sim import SimDevice
        d = tempfile.TemporaryDirectory()
        self.addCleanup(d.cleanup)
        m = Machine(SimDevice, settings_path=os.path.join(d.name, "s.json")).start()
        self.addCleanup(m.shutdown)
        self.assertTrue(m.wait_connected())
        rep = m.load_step("l_bracket.step", BRACKET.read_text())
        self.assertEqual(m.program["name"], "l_bracket-flat-cam.ngc")
        self.assertEqual(rep["bend_lines"], 1)
        self.assertEqual(m.program["cam"]["unfold"]["k_factor"], 0.44)
        rep2 = m.regenerate({"k_factor": 0.3})
        self.assertEqual(m.program["cam"]["unfold"]["k_factor"], 0.3)
        self.assertLess(rep2["unfold"]["flat_mm"][0], rep["unfold"]["flat_mm"][0])
        m.regenerate({"bend_slot_in": 0.5})                        # CAM-only change keeps the STEP
        self.assertIn("unfold", m.program["cam"])
        self.assertGreater(m.program["cam"]["bend_slots"], rep["bend_slots"])


if __name__ == "__main__":
    unittest.main()
