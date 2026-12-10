"""STEP (sheet-metal part) -> flat-pattern DXF, by running FreeCAD's SheetMetal unfolder as a separate program.

Borrowed, not reimplemented: FreeCAD (LGPL) + the SheetMetal add-on (LGPL) + networkx (BSD) do the unfolding.
They run in their own process (native `freecadcmd`, or the Flathub `org.freecad.FreeCAD` Flatpak); we hand them
crossfire/freecad_unfold.py and read back JSON. Then ezdxf writes a DXF: the flat outline and holes on layer
CUT, the bend centre lines on layer BEND, which cam.py turns into perforations.

Setup (once, no root needed): see README "STEP files (sheet metal)".
"""

import json
import os
import shutil
import subprocess
import tempfile
from pathlib import Path

FLATPAK_ID = "org.freecad.FreeCAD"
FLATPAK_DATA = Path.home() / ".var" / "app" / FLATPAK_ID / "data"
PYLIB = FLATPAK_DATA / "crossfire-pylib"            # networkx for FreeCAD's Python (pip install --target here)
WORK_ROOT = Path.home() / ".cache" / "crossfire" / "unfold"
SCRIPT = Path(__file__).with_name("freecad_unfold.py")
DEFAULT_K_FACTOR = 0.44
TIMEOUT_S = 300


class UnfoldError(ValueError):
    pass


def find_freecad():
    """('native', path) or ('flatpak', None) or None."""
    for name in ("freecadcmd", "FreeCADCmd"):
        p = shutil.which(name)
        if p:
            return ("native", p)
    if shutil.which("flatpak"):
        try:
            r = subprocess.run(["flatpak", "info", FLATPAK_ID], capture_output=True, timeout=20)
            if r.returncode == 0:
                return ("flatpak", None)
        except (OSError, subprocess.TimeoutExpired):
            pass
    return None


def available():
    return find_freecad() is not None


def unfold_step(data, k_factor=DEFAULT_K_FACTOR, face=None, name="part.step", radius_mm=0.0):
    """data: STEP bytes or text. Returns the unfolder's result dict (mm). Raises UnfoldError."""
    fc = find_freecad()
    if fc is None:
        raise UnfoldError("STEP import needs FreeCAD with the SheetMetal add-on (see README: STEP files). "
                          "Or export a flat-pattern DXF from your CAD and open that.")
    if not 0 < float(k_factor) <= 1:
        raise UnfoldError("K-factor must be between 0 and 1")
    if isinstance(data, str):
        data = data.encode("utf-8", "replace")
    WORK_ROOT.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=WORK_ROOT) as tmp:
        tmp = Path(tmp)
        step, out, script = tmp / "part.step", tmp / "flat.json", tmp / "freecad_unfold.py"
        step.write_bytes(data)
        shutil.copyfile(SCRIPT, script)
        env = {"CF_STEP": str(step), "CF_OUT": str(out), "CF_KFACTOR": str(float(k_factor)),
               "CF_PYLIB": str(PYLIB)}
        if face:
            env["CF_FACE"] = str(int(face))
        if radius_mm and float(radius_mm) > 0:
            env["CF_RADIUS"] = str(float(radius_mm))
        if fc[0] == "native":
            cmd = [fc[1], str(script)]
            run_env = dict(os.environ, **env)
        else:
            cmd = ["flatpak", "run", f"--filesystem={tmp}", "--command=freecadcmd",
                   *(f"--env={k}={v}" for k, v in env.items()), FLATPAK_ID, str(script)]
            run_env = None
        try:
            r = subprocess.run(cmd, capture_output=True, text=True, timeout=TIMEOUT_S, env=run_env)
        except subprocess.TimeoutExpired:
            raise UnfoldError(f"FreeCAD took longer than {TIMEOUT_S} s to unfold {name}")
        except OSError as e:
            raise UnfoldError(f"could not run FreeCAD: {e}")
        if not out.exists():
            tail = (r.stderr or r.stdout or "").strip().splitlines()[-5:]
            raise UnfoldError("FreeCAD produced no result. " + " | ".join(tail))
        res = json.loads(out.read_text())
    if not res.get("ok"):
        err = res.get("error", "unknown error")
        if "nx" in err or "networkx" in err:
            err += f" (install networkx for FreeCAD: pip install --target {PYLIB} networkx)"
        raise UnfoldError(f"could not unfold {name}: {err}. Is it a sheet-metal part (constant thickness, "
                          "cylindrical bends)?")
    if not res["wires"]:
        raise UnfoldError(f"unfolding {name} gave no outline")
    return res


def flat_to_dxf(res):
    """Unfolder result -> DXF bytes (mm): CUT = outline + holes, BEND = bend centre lines."""
    import io

    import ezdxf
    doc = ezdxf.new("R2010", setup=True)
    doc.header["$INSUNITS"] = 4
    doc.header["$MEASUREMENT"] = 1
    doc.layers.add("CUT")
    doc.layers.add("BEND", color=1, linetype="DASHED")
    msp = doc.modelspace()
    for w in res["wires"]:
        pts = [tuple(p) for p in w]
        if len(pts) > 1 and pts[0] == pts[-1]:
            pts = pts[:-1]
        if len(pts) >= 3:
            msp.add_lwpolyline(pts, close=True, dxfattribs={"layer": "CUT"})
    for b in res["bends"]:
        msp.add_line(tuple(b["p0"]), tuple(b["p1"]), dxfattribs={"layer": "BEND"})
    s = io.StringIO()
    doc.write(s)
    return s.getvalue().encode()


def step_to_dxf(data, k_factor=DEFAULT_K_FACTOR, face=None, name="part.step", radius_mm=0.0):
    """Returns (dxf bytes, info dict for the operator). radius_mm: inside bend radius used when the part has
    sharp corners and must be converted (0 = the sheet thickness)."""
    res = unfold_step(data, k_factor, face, name, radius_mm)
    xs = [p[0] for w in res["wires"] for p in w]
    ys = [p[1] for w in res["wires"] for p in w]
    info = {"thickness_mm": res["thickness_mm"], "k_factor": res["k_factor"], "root_face": res["root_face"],
            "flat_mm": [round(max(xs) - min(xs), 3), round(max(ys) - min(ys), 3)],
            "bends": [{"angle_deg": b["angle_deg"], "radius_mm": b["radius_mm"]} for b in res["bends"]],
            "solids": res["solids"], "converted": res.get("converted")}
    return flat_to_dxf(res), info
