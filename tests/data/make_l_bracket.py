# Regenerates l_bracket.step. Run in FreeCAD:  CF_OUTSTEP=$PWD/tests/data/l_bracket.step flatpak run \
#   --filesystem=$PWD --env=CF_OUTSTEP=... --command=freecadcmd org.freecad.FreeCAD tests/data/make_l_bracket.py
# Result (as measured): 1 mm thick (makeOffset2D of an open wire offsets one side), inside bend radius 2 mm,
# 90 deg, base straight 46 mm, leg straight 26 mm, 80 mm wide, 8 mm hole in the base.
# Flat length with K = 0.44: 46 + 26 + (2 + 0.44 * 1) * pi / 2 = 75.833 mm.
import math
import os
import Part
from FreeCAD import Vector
t, r, w = 2.0, 2.0, 80.0
rm = r + t / 2                                    # centreline radius
a = 50.0 - (r + t)                                # straight base length on the centreline
b = 30.0 - (r + t)
p0 = Vector(0, 0, t / 2)
p1 = Vector(a, 0, t / 2)
c = Vector(a, 0, t / 2 + rm)
p2 = Vector(a + rm, 0, t / 2 + rm)
arc = Part.Arc(p1, c + Vector(rm * math.sin(math.pi / 4), 0, -rm * math.cos(math.pi / 4)), p2)
wire = Part.Wire([Part.LineSegment(p0, p1).toShape(), arc.toShape(), Part.LineSegment(p2, p2 + Vector(0, 0, b)).toShape()])
# thicken the centreline profile in the XZ plane, then extrude along Y
prof = wire.makeOffset2D(t / 2, 0, True, True, False)
solid = prof.extrude(Vector(0, w, 0))
hole = Part.makeCylinder(4, 10, Vector(20, w / 2, -5), Vector(0, 0, 1))
solid = solid.cut(hole)
print("volume", solid.Volume, "solids", len(solid.Solids))
solid.exportStep(os.environ["CF_OUTSTEP"])
