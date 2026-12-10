# CrossFire Gen 1 USB sniffer
This is written pretty much all with AI. There was never a way I could do all this in a weekend without it.

Records what Mach3 sends to and receives from the original (Mach3) CrossFire motion
controller, one labelled action at a time. Then it helps decode the protocol.

* `capture.py` runs on the **Windows PC** that drives the CrossFire.
* `analyze.py` runs anywhere (Windows, Mac, Linux).
* Both use Python 3.8+ with no extra packages.

## 1. One-time setup (Windows PC)

1. Install **Python 3** from python.org and tick "Add Python to PATH".
2. Install **USBPcap**. The easiest way is the Wireshark installer: tick *USBPcap* when it asks.
   Wireshark is handy for looking at captures yourself. **Reboot** afterwards.
3. Make sure Mach3 and the CrossFire plugin/profile work as normal.
4. Put `capture.py` and `analyze.py` in a folder, for example `C:\crossfire-sniffer`.

## 2. Safety

* **Switch the plasma cutter OFF for the whole session.** The torch on/off signal still
  gets recorded, but no arc fires.
* The gantry **will move** (small jogs and a 1–3 inch test program). Keep hands clear and the
  E-stop in reach. Park the torch so there is at least 3 in of free travel in +X and 1 in in +Y.

## 3. Capture

Open **Command Prompt as Administrator** (right-click → Run as administrator), then:

```
cd C:\crossfire-sniffer
python capture.py identify     (unplug/replug test that finds the controller's USB ID)
python capture.py run          (the guided session, about 20–30 minutes)
```

`run` walks you through about 28 steps: plug-in, Mach3 start, enable, idle, jogs in every
direction at two speeds, exact step-jogs, DRO zero, torch M3/M5, MDI moves, three small test
programs, feed hold, stop and E-stop. For each step:

1. Read the instruction and press **Enter** to start recording that step.
2. Do the action in Mach3.
3. Press **Enter** when done. Type a note first if anything odd happened.
4. Type `r` to redo a step, `skip` to skip it or `quit` to stop early. Everything recorded so far is kept.

At the end you can add your own extra steps.

Everything ends up in `captures\<date_time>\`. The script also copies the CrossFire Mach3
plugin DLL and profile into `mach3_files\` for later study.

Useful options:

```
python capture.py steps                              show the full test plan
python capture.py run --only jog_xp_slow,torch_on    re-run just some steps (makes a new session)
python capture.py run --usbpcap "D:\USBPcap\USBPcapCMD.exe"
```

## 4. Analyze

```
python analyze.py captures\<session> devices        devices seen, VID/PID, endpoints, traffic
python analyze.py captures\<session> steps          traffic summary per step
python analyze.py captures\<session> dump --step jog_xp_slow torch_*
python analyze.py captures\<session> fields --step idle_enabled
python analyze.py captures\<session> compare jog_xp_slow jog_xm_slow
python analyze.py captures\<session> csv packets.csv
```

* `dump` collapses identical repeated packets (`x120 over 1.2s (~10 ms apart)`), which
  quickly shows the idle polling. Add `--raw` to see every packet.
* `fields` shows, for each packet type, which byte offsets never change and which ones do.
  It also flags offsets that look like counters.
* `compare` lists the byte offsets that differ between two steps. For example, comparing
  `jog_xp_slow` with `jog_xm_slow` should show where direction is encoded.
* The target device is chosen automatically from `identify`. Override it with `--vid 1234 --pid 5678`.

The `.pcap` files also open directly in Wireshark.

## 5. Test the decoded protocol without Mach3: `rnr_test.py`

Talks to the controller directly. **On Linux nothing needs installing**: it uses `/dev/hidraw`. On Windows or macOS it needs `pip install hidapi`, and on Windows that means Python 3.13 or older, since 3.15 has no prebuilt hidapi yet. **Close Mach3** first.

```
python rnr_test.py status                       read-only: shows state and position, never enables
python rnr_test.py enable                       enable for 3 s, then E-stop
python rnr_test.py move --axis x --dist 0.25    move X +0.25 in at 20 ipm and check the reported position
python rnr_test.py move --axis y --dist -0.25 --ipm 10
python rnr_test.py torch --seconds 1            torch relay on/off (PLASMA CUTTER OFF)
```

Moves are capped at 2 in and 60 ipm. They ask for `YES` before anything moves, and Ctrl+C or any error sends
E-stop. Keep a hand near the controller's power switch for the first runs. Add `-v` to print every packet sent.

**Running it on Linux natively** (no VM needed, since the board is a standard HID device): either run it with `sudo`, or allow
your user once:

```
echo 'SUBSYSTEM=="hidraw", ATTRS{idVendor}=="a720", ATTRS{idProduct}=="f803", MODE="0666"' | sudo tee /etc/udev/rules.d/99-crossfire.rules
sudo udevadm control --reload-rules && sudo udevadm trigger
```

Then unplug and replug the USB cable. If the VM still has the device attached, detach it first.

## 6. What to send back for decoding

Zip the whole session folder. Also include photos of the controller board, especially the
markings on the largest chip. Together these are enough to start writing a replacement
driver.

## Troubleshooting

* **"No USBPcap capture could start"**: run as Administrator, reboot after installing USBPcap,
  and check the `hub_*.log` files in the session folder.
* **Target device has no traffic**: run `identify` again. If the CrossFire is behind a USB hub,
  try plugging it directly into the PC.
* **Last second of a capture is missing**: USBPcap only had time to partly flush the file.
  Steps finish with a short wait for this reason, so it doesn't affect the data.

## Driver package (`crossfire/`)

Standard library only. From the project folder:

```
python3 -m crossfire status                  # read-only
python3 -m crossfire enable                  # keeps the board's current position (--zero to reset it)
python3 -m crossfire move --dx 0.25 --dy 0   # relative inches, at most 2 in and 60 ipm
python3 -m crossfire square --size 0.5       # four moves streamed back to back, returns to start
python3 -m crossfire stop-test               # aborts a move mid-way, checks it stays enabled
python3 -m crossfire torch --seconds 1       # PLASMA CUTTER OFF
python3 -m crossfire --sim square            # any command against the simulated board
python3 -m crossfire plan examples/bracket_mm.nc            # parse + plan only: extent, warnings, time
python3 -m crossfire run examples/square_1in.nc --pierce 0.5  # run; program zero = current torch position
python3 -m crossfire --sim run examples/bracket_mm.nc         # same, simulated board
python3 -m unittest tests.test_crossfire tests.test_gcode     # unit tests (simulator)
```

During `run`, Ctrl+C is a **feed hold**: the machine decelerates on the path and the torch goes off once stopped.
Then type `r` + Enter to resume (torch back on, pierce delay, continue) or `a` + Enter to abort.

G-code support (`crossfire/gcode.py`): G0 G1 G2 G3 (I/J or R, full circles), G4, G17, G20/G21, G90/G91,
G90.1/G91.1, G92, M0/M1, M3/M4/M5, M2/M30, comments, N/O words. Z, H, G28 and unknown M codes are ignored
with a warning; anything else is refused.

In code:

```python
from crossfire import Controller
with Controller() as c:          # connects; E-stop on exit
    c.enable()                   # keeps position
    c.move_rel(20, x=0.25)       # feed ipm, then inches per axis
    c.wait_idle()
```

## Web interface

```
python3 -m crossfire serve            # then open http://localhost:8080
python3 -m crossfire --sim serve      # same with the simulated board (separate settings file)
```

Position readout with Zero X/Y/XY and Go to zero, a jog pad (continuous or 1/0.1/0.01/0.001 in steps, slow/fast;
arrow keys, Shift = fast), a toolpath preview (pan with drag, zoom with the wheel, double-click to fit) showing
cuts / feeds / rapids, finished segments and the tool position, the G-code listing with the current line, Cycle start / Feed hold /
Resume / Stop, feed override, a log, and settings (acceleration, speeds, pierce delay, corner deviation, soft limits).
Keys: Space = feed hold, Esc = E-stop.

Safety design: the browser is **not** a safety device; keep the controller's power switch in reach. Continuous jogs
are dead-man: the page sends a keepalive every 100 ms while a jog key or button is held, and the server brakes to a stop
if keepalives stop for 0.35 s, the page loses focus, or the browser disconnects. The server listens on 127.0.0.1 only
and refuses WebSocket connections from other sites' pages. `--host 0.0.0.0` (for a tablet) has **no login**.

Settings, including the work zero, are saved in `~/.config/crossfire/settings.json`. The board keeps its position
counters while powered, so the work zero survives restarting the server, but **not** power-cycling the controller.

## DXF import (our own plasma CAM)

Needs two MIT-licensed packages. One-time setup in the project folder:

```
python3 -m venv .venv
.venv/bin/pip install -r requirements.txt
```

Then use `.venv/bin/python` instead of `python3`:

```
.venv/bin/python -m crossfire serve                         # web UI: "Open G-code or DXF" accepts .dxf
.venv/bin/python -m crossfire cam part.dxf --kerf 0.06 --feed 60   # writes part-cam.ngc
```

What it does: joins lines/arcs/splines/polylines (blocks included) into closed shapes, works out holes vs. outlines
(including parts inside holes), offsets by half the kerf (outlines out, holes in), cuts outlines clockwise and holes
counter-clockwise, adds straight lead-ins from the scrap side (never crossing another cut or starting inside a part),
cuts everything inside a shape before the shape itself, slows down small holes, adds a short overcut, and places
the cut extents at (margin, margin) from program zero. Layers named like sheet/dimension/text/title are left out by
default; the web UI's CAM panel has layer checkboxes, kerf, feed, lead-in, overcut, small-hole, units and margin,
with Regenerate and Save G-code. CAM settings are remembered.

**Cut order** (CAM panel, or `--order`): *Nearest* takes the shortest travel. *Spread heat* picks each next cut where the
sheet is coolest (a simple heat model: every cut leaves heat proportional to its length that fades over about 30 s and over
about 1 in), so heat doesn't build up in one region and warp the sheet. That matters here because there is no torch-height
control to follow a warped sheet. It costs extra rapid travel (on the 60-hole BASE plate: 410 in of rapids instead of 102,
about 1.5 min more). Both keep the rule that a shape is cut only after everything inside it.

Measure your kerf: cut a 1.000 in square with kerf 0, measure it, and set kerf = 1.000 - measured size.

## Starting part-way through a program

Click a line in the program listing (or type it under the run buttons), then Cycle start. The torch rapids there
with the torch off in a straight line, so check the path is clear. By default it backs up to the pierce at or
before that line, so a contour is cut whole; untick "back up to the pierce" to start exactly at the line (if the
torch is on there it is lit on the spot, which leaves a mark). Useful after a stop, a flame-out or a consumable change.

**Click the preview** to open a menu at that point: *Move torch here* (straight-line rapid, torch off; snaps onto the
toolpath when you click within 10 px of it, handy for checking a part lines up with the sheet) and, near a cut,
*Start program from here* (sets the start line to that cut). Dragging still pans, the wheel zooms, double-click fits.

## Bent parts: perforated bend lines and STEP files

**Perforated bends.** In a flat-pattern DXF, bend lines become rows of slots so the part folds by hand along
them (no press brake). Bend lines are found on layers whose name matches `bend|fold` (any case; changeable),
or as dashed straight lines that run edge to edge (a hole's dashed centre mark is not a bend). Only the parts of
a line that cross metal are slotted. Settings (CAM panel or `cam --slot/--tab/--slot-end/--bend`): slot length
(default 1 in), tab = metal left between slots (0.25 in), slot end gap = metal left at the part edges (0.25 in).
Kerf is allowed for, so the tabs and ends are the metal actually left. Slots are cut before the outline. Each slot
is a pierce: on thicker plate use longer slots. A perforated bend folds tighter than the CAD bend radius, so
calibrate the K-factor from a test bend.

**STEP files** (sheet-metal parts: constant thickness, cylindrical bends) are unfolded by FreeCAD's SheetMetal
add-on, run as a separate program; the flat outline and holes go on layer CUT and the bend lines on BEND, then
the CAM above runs. Open a `.step`/`.stp` in the web UI, or `python -m crossfire unfold part.step` (writes
`part-flat.dxf`, then `cam` it). The largest flat face stays flat; K-factor (default 0.44, CAM panel) sets the
bend allowance; changing it unfolds again. A part drawn as a plain solid with sharp corners (e.g. a shelled box,
not built with sheet-metal tools) is converted first: the outside faces become the sheet, bends get an inside
radius (default = thickness; "Bend radius" in the CAM panel or `unfold --radius`), box corners are ripped (small
relief notches), and holes are cut back in. The outside size is kept as modelled. One-time setup, no root needed (LGPL programs, kept out of crossfire's
own process):

```
flatpak remote-add --user --if-not-exists flathub https://dl.flathub.org/repo/flathub.flatpakrepo
flatpak install --user flathub org.freecad.FreeCAD
git clone https://github.com/shaise/FreeCAD_SheetMetal.git \
    ~/.var/app/org.freecad.FreeCAD/data/FreeCAD/v26-3/Mod/SheetMetal      # v26-3 = your FreeCAD version
.venv/bin/python -m pip install --target ~/.var/app/org.freecad.FreeCAD/data/crossfire-pylib \
    --python-version 3.13 --only-binary=:all: --no-deps networkx               # FreeCAD's Python lacks it
```
A native `freecadcmd` on the PATH is used instead of the Flatpak if present (it then needs networkx itself).

## Material & cutter setup (cut charts)

In the web UI's **Material & cutter** panel pick the cutter chart, material, thickness, nozzle/tip and (if the chart
doesn't give one) your torch height, then **Apply**. The card tells the operator what to set (cutter current, torch
height) and sets the program's cut speed (capped at the CrossFire's 300 ipm) and pierce delay; a loaded DXF is
regenerated. Cycle start asks you to confirm current, torch height and material first.

**Kerf calibration** (this is how nozzle size enters the toolpath): with a setup applied, *Load kerf test square*,
cut it, measure its outside size and *Save kerf*. The kerf is stored for that exact cutter + material + thickness +
current + nozzle, and used automatically whenever that setup is chosen again.

Charts are JSON files in `crossfire/cutcharts/` (shipped) or `~/.config/crossfire/cutcharts/` (your own), each with
its source. Shipped: **Razorweld 45** (mild steel, stainless, aluminium; transcribed from the chart the user supplied:
no cut height, pierce height, kerf or nozzle given) and **Hypertherm Powermax45, T45m shielded** (mild steel to 1/2 in;
not valid for other cutters). Values a chart doesn't give are shown as missing, never guessed.
No Z axis: the torch stays at one height, so set it to the cut height; you can't pierce higher and drop to cut height.

**Thicknesses not in the chart** (e.g. 1/8 in, 11/12 Ga): the thickness list also offers common sizes, marked
`≈ … interpolated`, and *Or other thickness* takes any value. These are interpolated between the two neighbouring chart
rows **at the same current** (speed log-linear, arc voltage linear, pierce delay linear and rounded up to 0.05 s), and the
card says which rows were used. Never extrapolated: thicker than the chart's thickest row is refused; thinner than its
thinnest row at a current uses that row's (slower) settings. Test an interpolated setup on scrap first.

## License

MIT, see [LICENSE](LICENSE). Not affiliated with Langmuir Systems or RnR; the protocol notes come from observing
the USB traffic of hardware the author owns, for interoperability.
