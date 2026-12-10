"""Cut charts: per cutter, material and thickness, what to set on the plasma cutter and how to cut.

Charts are JSON files in crossfire/cutcharts/ (shipped) and ~/.config/crossfire/cutcharts/ (your own). Every chart
records where its numbers came from. Values a chart doesn't give stay empty (null): nothing is invented.

Kerf depends on the nozzle, amperage and thickness, and few charts give it, so kerf is *measured*: cut the 1 in test
square with the setup, measure it, and the kerf is stored for that exact combination (cutter, material, row, nozzle).
"""

import json
import math
import os
from pathlib import Path

MACHINE_MAX_IPM = 300.0            # CrossFire speed limit (Mach3 rapids peaked at 300 ipm)
SHIPPED = Path(__file__).resolve().parent / "cutcharts"
USER = Path(os.environ.get("XDG_CONFIG_HOME", Path.home() / ".config")) / "crossfire" / "cutcharts"
TEST_SQUARE_IN = 1.0
MATCH_TOL = 0.03                   # a standard size within 3 % of a chart row is that row, not an interpolation
# Common sheet/plate sizes offered when a chart lacks them (steel sheet gauges per the Manufacturers' Standard Gauge).
STANDARD_SIZES = [("26 Ga", 0.0179), ("24 Ga", 0.0239), ("22 Ga", 0.0299), ("20 Ga", 0.0359), ("18 Ga", 0.0478),
                  ("1/16 in", 0.0625), ("16 Ga", 0.0598), ("14 Ga", 0.0747), ("12 Ga", 0.1046), ("11 Ga", 0.1196),
                  ("1/8 in", 0.125), ("10 Ga", 0.1345), ("3/16 in", 0.1875), ("1/4 in", 0.25), ("5/16 in", 0.3125),
                  ("3/8 in", 0.375), ("1/2 in", 0.5)]


class ChartError(ValueError):
    pass


def _thickness_in(row):
    if row.get("thickness_in") is not None:
        return float(row["thickness_in"])
    if row.get("thickness_mm") is not None:
        return float(row["thickness_mm"]) / 25.4
    raise ChartError(f"row {row.get('label')} has no thickness")


def row_id(row):
    return f"{row['label']} @ {row['amps']} A" + (" (interpolated)" if row.get("interpolated") else "")


def _round_up(v, step=0.05):
    return round(math.ceil(v / step - 1e-9) * step, 2)


def interpolate(rows, t, label=None):
    """Synthetic rows for thickness t (inches), one per current that has chart data around t.

    Only between rows of the same current: speed log-linear in thickness (speed falls roughly exponentially),
    arc voltage linear, pierce delay linear and rounded UP to 0.05 s. Never beyond the chart: thicker than the
    thickest row at a current gives no row for that current. If t is thinner than the thinnest row at a current
    but a thicker row exists, that row's (slower, safer) settings are used and said so."""
    label = label or f"{t:.4g} in"
    out = []
    for amps in sorted({r["amps"] for r in rows}):
        same = [r for r in rows if r["amps"] == amps]
        upper = min((r for r in same if r["thickness_in"] >= t), key=lambda r: r["thickness_in"], default=None)
        lower = max((r for r in same if r["thickness_in"] <= t), key=lambda r: r["thickness_in"], default=None)
        if upper is None:
            continue                                   # beyond this current's data: no extrapolation
        if abs(upper["thickness_in"] - t) <= MATCH_TOL * t:
            continue                                   # that's a real chart row, offered as-is
        new = {k: upper.get(k) for k in ("amps", "cut_height_in", "pierce_height_in", "kerf_in")}
        new.update({"label": label, "thickness_in": round(t, 4), "interpolated": True})
        if lower is None:
            new.update({k: upper.get(k) for k in ("speed_ipm", "max_speed_ipm", "pierce_delay_s", "arc_voltage")})
            new["note"] = (f"Thinner than the chart's thinnest row at {amps} A: uses the {upper['label']} settings "
                           "(slower than needed). Test on scrap.")
        else:
            f = (t - lower["thickness_in"]) / (upper["thickness_in"] - lower["thickness_in"])

            def logi(a, b):
                return round(math.exp(math.log(a) + f * (math.log(b) - math.log(a))), 1)

            new["speed_ipm"] = logi(lower["speed_ipm"], upper["speed_ipm"])
            if lower.get("max_speed_ipm") and upper.get("max_speed_ipm"):
                new["max_speed_ipm"] = logi(lower["max_speed_ipm"], upper["max_speed_ipm"])
            if lower.get("arc_voltage") and upper.get("arc_voltage"):
                new["arc_voltage"] = round(lower["arc_voltage"] + f * (upper["arc_voltage"] - lower["arc_voltage"]))
            dl, du = lower.get("pierce_delay_s"), upper.get("pierce_delay_s")
            if dl is not None and du is not None:
                new["pierce_delay_s"] = _round_up(dl + f * (du - dl))
            elif du is not None:
                new["pierce_delay_s"] = du
            else:
                new["pierce_delay_s"] = None
            new["note"] = (f"Interpolated between the chart's {lower['label']} and {upper['label']} rows at {amps} A "
                           "(not a chart value). Test on scrap first.")
        new["id"] = row_id(new)
        out.append(new)
    return out


def _add_standard_sizes(rows):
    real = [r for r in rows if not r.get("interpolated")]
    extra = []
    for label, t in STANDARD_SIZES:
        if any(abs(r["thickness_in"] - t) <= MATCH_TOL * t for r in real):
            continue
        extra += [r for r in interpolate(real, t, label) if "Thinner than" not in r["note"]]
    return extra


def load_charts(dirs=None):
    charts = {}
    for d in dirs or (SHIPPED, USER):
        d = Path(d)
        if not d.is_dir():
            continue
        for f in sorted(d.glob("*.json")):
            try:
                c = json.loads(f.read_text())
                for mat, rows in c["materials"].items():
                    for r in rows:
                        r["thickness_in"] = round(_thickness_in(r), 4)
                        r["id"] = row_id(r)
                    rows.extend(_add_standard_sizes(rows))
                    rows.sort(key=lambda r: (r["thickness_in"], r["amps"]))
                charts[c["id"]] = c
            except (OSError, ValueError, KeyError, TypeError) as e:
                charts[f"error:{f.name}"] = {"id": f"error:{f.name}", "name": f"{f.name} (unreadable: {e})",
                                             "materials": {}, "source": str(f)}
    return charts


def summary(charts):
    """Compact form for the UI: id, name, cutter, source, materials -> [row id, label, amps, thickness]."""
    return [{"id": c["id"], "name": c["name"], "source": c.get("source", ""),
             "materials": {m: [{"id": r["id"], "label": r["label"], "amps": r["amps"],
                                "thickness_in": r["thickness_in"], "interpolated": bool(r.get("interpolated"))}
                               for r in rows]
                           for m, rows in c["materials"].items()}}
            for c in charts.values()]


def kerf_key(chart_id, material, rid, nozzle):
    return f"{chart_id}|{material}|{rid}|{(nozzle or '').strip().lower()}"


def recommend(charts, chart_id, material, rid, nozzle="", torch_height_in=0.06, kerf_cal=None):
    """What the operator sets and what the CAM/runner use, plus notes. Raises ChartError for bad choices."""
    c = charts.get(chart_id)
    if not c:
        raise ChartError(f"unknown cut chart {chart_id!r}")
    rows = c["materials"].get(material)
    if rows is None:
        raise ChartError(f"chart {c['name']} has no {material!r} table")
    row = next((r for r in rows if r["id"] == rid), None)
    if row is None and str(rid).startswith("custom:"):
        row = _custom_row(rows, rid)
    if row is None:
        raise ChartError(f"no row {rid!r} in {c['name']} / {material}")
    notes = []
    chart_speed = float(row["speed_ipm"])
    speed = min(chart_speed, MACHINE_MAX_IPM)
    if chart_speed > MACHINE_MAX_IPM:
        notes.append(f"The chart's speed ({chart_speed:g} ipm) is above what the CrossFire can do; using "
                     f"{MACHINE_MAX_IPM:g} ipm. Cutting slower than the chart can leave more dross on thin sheet.")
    cut_h = row.get("cut_height_in")
    if cut_h is None:
        cut_h, h_src = float(torch_height_in), "your setting (this chart doesn't give one)"
    else:
        h_src = "chart"
    pierce_h = row.get("pierce_height_in")
    if pierce_h and pierce_h > cut_h:
        notes.append(f"This machine has no Z axis, so the torch stays at one height. Set it to the cut height "
                     f"({cut_h:g} in). The chart pierces higher ({pierce_h:g} in); piercing at cut height wears the "
                     "shield and nozzle faster.")
    delay = row.get("pierce_delay_s")
    if delay is None:
        notes.append("The chart gives no pierce delay for this row. Start at 0 s and increase it if the arc "
                     "doesn't go through before the torch moves.")
    if row.get("note"):
        notes.append(row["note"])
    key = kerf_key(chart_id, material, rid, nozzle)
    kerf = (kerf_cal or {}).get(key)
    if kerf is None and row.get("kerf_in") is not None:
        kerf, kerf_src = float(row["kerf_in"]), "chart"
    elif kerf is not None:
        kerf_src = "measured"
    else:
        kerf_src = None
        notes.append("Kerf not measured for this setup (cutter, nozzle, amps, thickness). Cut the test square "
                     "and enter its measured size so parts come out to size.")
    return {
        "chart": chart_id, "cutter": c.get("cutter", c["name"]), "material": material, "row": rid,
        "label": row["label"], "thickness_in": row["thickness_in"], "nozzle": nozzle or "",
        "amps": row["amps"], "arc_voltage": row.get("arc_voltage"),
        "torch_height_in": cut_h, "torch_height_source": h_src, "pierce_height_in": pierce_h,
        "pierce_delay_s": delay, "speed_ipm": speed, "chart_speed_ipm": chart_speed,
        "kerf_in": kerf, "kerf_source": kerf_src, "kerf_key": key,
        "notes": notes, "source": c.get("source", ""),
    }


def _custom_row(rows, rid):
    """rid = 'custom:<inches>' or 'custom:<inches>@<amps>'."""
    spec = rid[7:]
    amps = None
    if "@" in spec:
        spec, amps = spec.split("@", 1)
        amps = float(amps)
    try:
        t = float(spec)
    except ValueError:
        raise ChartError(f"bad thickness {spec!r}")
    if not 0 < t <= 2:
        raise ChartError("thickness must be between 0 and 2 in")
    real = [r for r in rows if not r.get("interpolated")]
    exact = [r for r in real if abs(r["thickness_in"] - t) <= MATCH_TOL * t and (amps is None or r["amps"] == amps)]
    if exact:
        return max(exact, key=lambda r: r["amps"])
    cands = [r for r in interpolate(real, t, f"{t:g} in") if amps is None or r["amps"] == amps]
    if not cands:
        thickest = max(r["thickness_in"] for r in real)
        raise ChartError(f"{t:g} in is thicker than this chart covers (thickest row {thickest:g} in). "
                         "No extrapolation: there is no data for the right speed.")
    return max(cands, key=lambda r: r["amps"])


def test_square_gcode(rec, margin=0.25, lead=0.2, overcut=0.02):
    """1 in square cut ON the line (no kerf offset): measured size = 1 - kerf."""
    s, x0, y0 = TEST_SQUARE_IN, margin + lead, margin
    mid = y0 + s / 2
    f = rec["speed_ipm"]
    return "\n".join([
        f"(Kerf test square {s:g} in, cut on the line. {rec['cutter']}, {rec['material']} {rec['label']}, "
        f"{rec['amps']} A, nozzle {rec['nozzle'] or '?'})",
        "(Measure the square's outside size; kerf = 1.000 - measured)",
        "G20 G90 G17 G94",
        f"G0 X{x0 - lead:.4f} Y{mid:.4f}",
        "M3",
        f"G1 X{x0:.4f} Y{mid:.4f} F{f:g}",
        f"G1 X{x0:.4f} Y{y0 + s:.4f}",
        f"G1 X{x0 + s:.4f} Y{y0 + s:.4f}",
        f"G1 X{x0 + s:.4f} Y{y0:.4f}",
        f"G1 X{x0:.4f} Y{y0:.4f}",
        f"G1 X{x0:.4f} Y{mid + overcut:.4f}",
        "M5",
        "M30",
    ]) + "\n"


def kerf_from_measurement(measured_in, nominal_in=TEST_SQUARE_IN):
    kerf = nominal_in - float(measured_in)
    if not 0.005 <= kerf <= 0.25:
        raise ChartError(f"a measured size of {measured_in} in gives a kerf of {kerf:.4f} in, which isn't plausible "
                         f"(expected 0.005-0.25 in). Measure the outside of the {nominal_in:g} in square.")
    return round(kerf, 4)
