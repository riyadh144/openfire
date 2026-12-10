# Regenerates sharp_box.step: an open-top box modelled as a plain shelled solid (sharp corners, NOT sheet metal),
# like basket.step. Outside 100 x 80 x 40 mm, walls 2 mm, a 10 mm hole in the base and a 12 mm hole in one wall.
# Run: flatpak run --filesystem=$PWD --env=CF_OUTSTEP=$PWD/tests/data/sharp_box.step --command=freecadcmd \
#      org.freecad.FreeCAD $PWD/tests/data/make_sharp_box.py
# Flat (inside radius = thickness = 2, K 0.44): bend deduction 2*(2+2) - (2 + 0.44*2)*pi/2 = 3.476 mm per bend,
# so 100 + 2*40 - 2*3.476 = 173.048 by 80 + 2*40 - 2*3.476 = 153.048 mm.
import os
import Part
from FreeCAD import Vector
box = Part.makeBox(100, 80, 40)
top = [f for f in box.Faces if abs(f.CenterOfMass.z - 40) < 1e-6][0]
shell = box.makeThickness([top], -2.0, 1e-3)
shell = shell.cut(Part.makeCylinder(5, 10, Vector(30, 40, -5)))
shell = shell.cut(Part.makeCylinder(6, 10, Vector(50, -5, 20), Vector(0, 1, 0)))
print("BB", shell.BoundBox, "valid", shell.isValid())
shell.exportStep(os.environ["CF_OUTSTEP"])
