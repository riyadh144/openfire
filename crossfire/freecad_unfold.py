"""Runs INSIDE FreeCAD (freecadcmd), not in the crossfire process: unfold a sheet-metal STEP to a flat pattern.

Uses the SheetMetal add-on's unfolder (github.com/shaise/FreeCAD_SheetMetal, LGPL-2.1). FreeCAD and the
add-on are separate programs the user installs; crossfire only runs this script with them and reads the
JSON it writes, so nothing LGPL is linked into crossfire.

Arguments come from the environment (freecadcmd passes no argv to scripts reliably):
  CF_STEP      input STEP path
  CF_OUT       output JSON path
  CF_KFACTOR   K-factor (ANSI), default 0.44
  CF_FACE      optional: 1-based index of the face to keep flat (default: the largest planar face)
  CF_DEFLECT   curve discretisation tolerance in mm (default 0.02)
  CF_PYLIB     extra import path (where networkx was installed for FreeCAD's Python)
  CF_RADIUS    inside bend radius in mm for parts modelled with sharp corners (default: the thickness)

Parts modelled as sheet metal (bends are cylinders) are unfolded directly. A thin-walled part with sharp corners
(e.g. a shelled box: walls meet with no bend radius, corners joined) has nothing to unfold, so it is first
converted with the add-on's "From Solid" tool: one side of each wall (the outer one, so the outside dimensions
are kept) becomes a shell; a spanning tree of face connections from the largest face gives the bends, every
other shared edge is ripped (box corners). Holes are left out of the conversion (the tool can't take closed
circular edges) and cut back through the walls afterwards.

Output JSON (mm, flat pattern in XY):
  {"ok": true, "thickness_mm", "k_factor", "root_face", "wires": [[[x, y], ...], ...] (closed),
   "bends": [{"p0": [x, y], "p1": [x, y], "angle_deg", "radius_mm"}], "solids": n}
  or {"ok": false, "error": "..."}
"""

import json
import math
import os
import sys
import traceback

if os.environ.get("CF_PYLIB"):
    sys.path.insert(0, os.environ["CF_PYLIB"])


def main():
    out_path = os.environ["CF_OUT"]
    try:
        result = unfold_step(os.environ["CF_STEP"], float(os.environ.get("CF_KFACTOR", "0.44")),
                             os.environ.get("CF_FACE"), float(os.environ.get("CF_DEFLECT", "0.02")),
                             float(os.environ.get("CF_RADIUS") or 0))
    except Exception as e:                       # report anything to the caller instead of a FreeCAD crash dump
        result = {"ok": False, "error": f"{type(e).__name__}: {e}", "trace": traceback.format_exc()[-2000:]}
    with open(out_path, "w") as f:
        json.dump(result, f)


def _largest_plane(shape, parallel_to=None):
    best = None
    for i, f in enumerate(shape.Faces):
        if f.Surface.TypeId != "Part::GeomPlane":
            continue
        if parallel_to is not None and abs(f.normalAt(0, 0).dot(parallel_to)) < 0.999:
            continue
        if best is None or f.Area > best[1].Area:
            best = (i, f)
    return best


def _extent_along(shape, n):
    d = [v.Point.dot(n) for v in shape.Vertexes]
    return max(d) - min(d)


def convert_sharp(solid, radius):
    """Thin-walled solid with sharp corners -> sheet-metal solid with bends. Returns (solid, info) or raises."""
    import Part
    import SheetMetalFromSolid as FS
    tol = 0.1
    planes = [f for f in solid.Faces if f.Surface.TypeId == "Part::GeomPlane"]
    if not planes:
        raise ValueError("no flat faces")
    # twin faces: antiparallel and exactly one wall thickness apart
    pairs, thick = [], None
    root = max(planes, key=lambda f: f.Area)
    for f in planes:
        if f is root or f.normalAt(0, 0).dot(root.normalAt(0, 0)) > -0.999:
            continue
        d = root.distToShape(f)[0]
        if d > 1e-6 and (thick is None or d < thick):
            thick = d
    if thick is None:
        raise ValueError("could not find the wall thickness (no face parallel to the largest one)")
    used = set()
    for i, a in enumerate(planes):
        for j in range(i + 1, len(planes)):
            b = planes[j]
            if i in used or j in used or a.normalAt(0, 0).dot(b.normalAt(0, 0)) > -0.999:
                continue
            if abs(a.distToShape(b)[0] - thick) < 1e-3:
                pairs.append(a if a.Area >= b.Area else b)        # outer side of the wall
                used.update((i, j))
    if len(pairs) < 2:
        raise ValueError("did not find walls of constant thickness")
    bare = [Part.Face(f.OuterWire) for f in pairs]

    def shared(e):
        return sum(1 for f in bare if any(e.isSame(fe) for fe in f.Edges)) == 2

    def extend_free(face, amount):
        # the add-on shrinks a single flat face by the rip gap on ALL edges; pre-grow the free ones to compensate
        n = face.normalAt(0, 0)
        w = face.OuterWire
        es = w.OrderedEdges
        if any(e.Curve.TypeId != "Part::GeomLine" for e in es):
            return face
        verts = [v.Point for v in w.OrderedVertexes]
        m = len(es)
        lines = []
        for i in range(m):
            a, b = verts[i], verts[(i + 1) % m]
            d = (b - a).normalize()
            out = d.cross(n)
            if face.isInside((a + b) * 0.5 + out * 0.01, 1e-7, True):
                out = -out
            lines.append((a + (out * amount if not shared(es[i]) else out * 0), d))
        newv = []
        for i in range(m):
            (p1, d1), (p2, d2) = lines[i - 1], lines[i]
            c = d1.cross(d2)
            if c.Length < 1e-9:
                newv.append(p2)
                continue
            newv.append(p1 + d1 * ((p2 - p1).cross(d2).dot(c) / c.Length ** 2))
        return Part.Face(Part.makePolygon(newv + [newv[0]]))

    sh = Part.Shape(Part.Shell([extend_free(f, thick + tol) for f in bare]))
    sh.sewShape()
    shell = sh.Shells[0]
    faces = shell.Faces
    rootf = max(range(len(faces)), key=lambda i: faces[i].Area)
    links = {}
    for ei, e in enumerate(shell.Edges):
        anc = [fi for fi, f in enumerate(faces) if any(e.isSame(fe) for fe in f.Edges)]
        if len(anc) == 2:
            links[ei] = anc
    seen, frontier, tree = {rootf}, [rootf], set()
    while frontier:
        f = frontier.pop(0)
        for ei, (a, b) in links.items():
            if f in (a, b):
                o = b if f == a else a
                if o not in seen:
                    seen.add(o)
                    frontier.append(o)
                    tree.add(ei)
    if len(seen) != len(faces):
        raise ValueError("the walls are not all connected")
    rips = [f"Edge{ei + 1}" for ei in links if ei not in tree]
    r = radius if radius > 0 else thick
    bb0 = solid.BoundBox
    best = None
    for inv in (True, False):                 # keep the side that reproduces the modelled outside size
        try:
            sm = FS.smMakeSheetMetalFromSolid(shell, rips, r, thick, tol, inv)
        except Exception:
            continue
        bb = sm.BoundBox
        err = abs(bb.XLength - bb0.XLength) + abs(bb.YLength - bb0.YLength) + abs(bb.ZLength - bb0.ZLength)
        if best is None or err < best[0]:
            best = (err, sm)
    if best is None:
        raise ValueError("the SheetMetal 'From Solid' conversion failed")
    sm = best[1]
    tools = []
    for f in pairs:
        n = f.normalAt(0, 0)
        for w in f.Wires:
            if not w.isSame(f.OuterWire):
                tools.append(Part.Face(w).translated(n * (-3 * thick)).extrude(n * (6 * thick)))
    if tools:
        sm = sm.cut(Part.makeCompound(tools))
    sm = max(sm.Solids, key=lambda s: s.Volume)
    return sm, {"radius_mm": round(r, 4), "thickness_mm": round(thick, 4), "walls": len(pairs),
                "bends": len(tree), "rips": len(rips), "size_error_mm": round(best[0], 3), "holes": len(tools)}


def unfold_step(step_path, k_factor, face_index, deflect, radius=0.0):
    import Part
    from FreeCAD import Vector
    try:
        import SheetMetalNewUnfolder as U
    except ImportError as e:
        return {"ok": False, "error": f"FreeCAD's SheetMetal add-on is not installed ({e})"}

    shape = Part.read(step_path)
    solids = shape.Solids
    if not solids:
        return {"ok": False, "error": "the STEP file contains no solid"}
    solid = max(solids, key=lambda s: s.Volume)
    if face_index:
        root = int(face_index) - 1
    else:
        planar = [(i, f) for i, f in enumerate(solid.Faces) if f.Surface.TypeId == "Part::GeomPlane"]
        if not planar:
            return {"ok": False, "error": "no flat face to unfold from"}
        root = max(planar, key=lambda t: t[1].Area)[0]

    bac = U.BendAllowanceCalculator.from_single_value(k_factor, "ansi")
    converted = None
    has_bends = any(f.Surface.TypeId == "Part::GeomCylinder" and _bend_like(f) for f in solid.Faces)
    rn = solid.Faces[root].normalAt(0, 0)
    if not has_bends and _extent_along(solid, rn) > 0:
        thin = U.EstimateThickness.using_best_method(solid, root)
        if _extent_along(solid, rn) > 1.5 * min(thin, _twin_gap(solid, root)):
            # walls with sharp corners: nothing to unfold as modelled, convert to sheet metal first
            try:
                solid, converted = convert_sharp(solid, radius)
            except Exception as e:
                return {"ok": False, "error": "the part is not sheet metal (no bends: walls meet at sharp corners) "
                                              f"and converting it failed: {e}. Model it with your CAD's sheet-metal "
                                              "tools (Onshape: Sheet metal model) and export the flat pattern"}
            root = _largest_plane(solid, rn)[0]
    sketch_lines, bend_infos = U.unfold(solid, root, bac)
    align = U.SketchExtraction.move_to_origin(Part.makeCompound(sketch_lines), solid.Faces[root])
    thickness = converted["thickness_mm"] if converted else U.EstimateThickness.using_best_method(solid, root)
    edges = [e.transformed(align) for e in sketch_lines]
    wires = U.Edge2DCleanup.clean_and_structure_geometry(edges)
    face = Part.makeFace(wires, "Part::FaceMakerBullseye")

    out_wires = []
    for w in face.Wires:
        pts = w.discretize(Deflection=deflect)
        out_wires.append([[round(p.x, 5), round(p.y, 5)] for p in pts])

    # bend centre lines, trimmed to the flat part (as getUnfold does)
    slab = face.extrude(Vector(0, 0, -thickness)).translated(Vector(0, 0, 0.5 * thickness))
    bends = []
    for bi in bend_infos:
        line = bi.line.transformed(align)
        trimmed = line.common(slab)
        for e in (trimmed.Edges or [line]):
            a, b = e.Vertexes[0].Point, e.Vertexes[-1].Point
            bends.append({"p0": [round(a.x, 5), round(a.y, 5)], "p1": [round(b.x, 5), round(b.y, 5)],
                          "angle_deg": round(abs(bi.angle), 3), "radius_mm": round(bi.radius, 4)})
    if not bends and _extent_along(solid, rn) > 1.5 * thickness:
        return {"ok": False, "error": "found no bends to unfold, but the part is not flat"}
    return {"ok": True, "thickness_mm": round(thickness, 4), "k_factor": k_factor, "root_face": root + 1,
            "wires": out_wires, "bends": bends, "solids": len(solids), "converted": converted}


def _bend_like(f):
    """A cylindrical face that is part of a bend (not a hole): it doesn't go all the way round."""
    u0, u1 = f.ParameterRange[:2]
    return (u1 - u0) < 2 * 3.14159 - 1e-3


def _twin_gap(solid, root):
    """Distance from the root face to the nearest antiparallel flat face (the sheet thickness)."""
    rf = solid.Faces[root]
    n = rf.normalAt(0, 0)
    gaps = [rf.distToShape(f)[0] for f in solid.Faces
            if f.Surface.TypeId == "Part::GeomPlane" and f.normalAt(0, 0).dot(n) < -0.999]
    gaps = [g for g in gaps if g > 1e-6]
    return min(gaps) if gaps else float("inf")


if os.environ.get("CF_STEP") and os.environ.get("CF_OUT"):     # only when run by crossfire through freecadcmd
    main()
