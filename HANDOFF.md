# Project handoff: open-source controller for a Langmuir CrossFire Gen 1 plasma table

Context for an AI assistant (or a collaborator) picking up this project. Read this first, then
`PROTOCOL.md` for the byte-level details.

## Goal

Replace Mach3 with our own control software for a second-hand **Langmuir Systems CrossFire 1st gen
(2x2 ft) CNC plasma table**, talking directly to the machine's existing USB motion controller.
Long-term aim: software about as capable as Mach3 for plasma (G-code loading, jog, zero,
run/pause/stop, torch control), ideally cross-platform and running natively on Linux.

## Hardware and environment

- **Machine:** CrossFire Gen 1, the Mach3 version (no Z axis, no THC). Langmuir no longer supports Mach3 on it;
  their alternative is a paid Gen 1 → FireControl upgrade kit.
- **Controller inside the box:** an off-the-shelf **RnR "ECO MOTION 2.0" USB motion controller from RobotAndRobot.com**.
  It isn't custom Langmuir hardware. USB ID **`A720:F803`**, serial `816FAD79CE5`. It is a **USB HID device**,
  so it needs no driver: it uses interrupt endpoints 0x01 OUT and 0x81 IN, 64 bytes each.
- **Original software:** Mach3 (demo/trial, limited to 500 G-code lines; enough for testing) + Langmuir's plugin
  `Mach3-CrossFire-MotionControl-v1.dll` + profile `CrossFire-v1.1.xml`. Both were copied into the capture session.
- **User's machines:**
  - Framework laptop running **Fedora Linux**: the main dev machine. The controller shows up there as
    `Bus 003 Device 013: ID a720:f803 RobotAndRobot.com RNR ECO MOTION 2.0`.
  - A Windows VM on that laptop with USB passthrough, used to run Mach3 and capture traffic with USBPcap.
    The Windows Python is 3.15, which has **no prebuilt `hidapi` wheel**, so pip fails there.
    The user also has an ARM Windows laptop, but it isn't suitable: no ARM64 USBPcap or kernel drivers.
- **Safety convention:** the plasma cutter stays **switched OFF** during all testing. The torch relay output is still
  observable. The gantry does move.

## What's been done

### 1. Capture tooling (`capture.py`, Windows)
A guided capture script. It runs USBPcapCMD on every root hub, walks the user through 28 labelled Mach3 actions,
and writes a timestamp marker for each step to `markers.jsonl`. It also copies the Mach3 plugin and profile and
writes three small test G-code programs (1 in square, 1 in circle, slow long lines). Commands: `identify`
(finds VID/PID by unplugging), `run`, `gcode`, `steps`.
- Gotcha hit: "couldn't open device - 2" means the USBPcap driver isn't loaded. Fixed by rebooting after installing USBPcap.

### 2. Analyzer (`analyze.py`, any OS, stdlib only)
Parses USBPcap pcap/pcapng (linktype 249) and splits traffic by step markers. Commands: `devices`, `steps`, `dump`
(collapses repeats), `fields` (constant vs varying byte offsets, counter detection), `compare A B`
(offsets that differ between two steps), `csv`.
- Bug fixed: USBPcap transfer type 0xFE (IRP info) caused a `KeyError: 254`.
- Caveat learned: a per-step start-vs-end position check misses closed paths (square/circle return to their start).
  Look at the whole position trace instead.

### 3. Capture session `captures/20261205_235156` (done, about 89k packets, 28 steps)
Steps covered: plug-in, Mach3 start, E-stop idle, RESET/enable, idle, continuous jog ±X/±Y at slow and fast rates,
1 in / 0.1 in step-jogs, DRO zero, torch M3/M5, MDI G0/G1 moves, square, circle, feed hold, stop, E-stop idle and
moving, Mach3 close, unplug. User notes: the first jog was done at 95 % instead of 10 %; step_xp_1in needed a second
attempt; stop/feed-hold order was swapped in one step. Square and circle **did** run and move.

### 4. Protocol decoded (see `PROTOCOL.md` for full tables)
Key facts, all confirmed exactly against the capture:
- Little-endian. OUT reports: `02` (9 bytes, control/poll) and `03` (27 bytes, motion/config). IN report `01` (49 bytes, status).
- Every OUT packet: `[id, cmd, 00, seq_lo, seq_hi, ...]`, where seq is a uint16 incremented on every OUT packet.
- **12,800 steps per inch** on X and Y.
- **Motion = `03 04` (planned move) or `03 05` (continuous jog) segments. Each one carries the signed int32 step count
  for 5 ms of motion**: X @ byte 9, Y @ 13, Z @ 17, A @ 21. The PC does all trajectory planning (accel, arcs);
  the board only generates pulses. Rapids peak at 320 steps/segment = 300 ipm. The host streams segments about 3× faster
  than real time, so the board buffers them.
- Torch relay = **bit 0x08 of byte 5** in every `02` poll. The board echoes it in IN byte 41.
- `02` commands: `03` idle poll (about every 30 ms), `06` poll during motion, `0e` poll in E-stop (byte 7 = 05),
  `0a` jog start, `10` jog end, `07`+`02` enable (RESET), `01` E-stop, `08` stop during a program.
- Enable sequence: `02 07`, `02 02`, `03 09` (init; first one was all zeros except byte 21 = 0x0f), then `03 0f` (config, bytes 16–17 = `64 05`).
  `03 0f` is also sent once at connect.
- IN status: byte 1 = state (0 E-stop, 1 idle, 2 jogging, 6 moving, 7 decelerating); byte 2 = 0x81 once initialised;
  bytes 3–4 = echo of the last OUT seq; **positions in steps (8-byte fields, decode low 4 bytes as int32): X @ 9, Y @ 17, Z @ 25, A @ 33**; byte 41 = output echo;
  roughly a 1 ms device clock around bytes 43–46.
- On E-stop the board drops its buffered segments.

### 5. Direct driver test (`rnr_test.py`), written, **not yet run on real hardware**
Talks to the board with no Mach3. Linux backend uses `/dev/hidraw` directly (stdlib only, finds the node via
`/sys/class/hidraw/*/device/uevent` with `HID_ID=0003:0000A720:0000F803`). Falls back to the `hidapi` package on other OSes.
Commands: `status` (read-only, never enables), `enable`, `move --axis x|y --dist IN --ipm N` (trapezoid profile cut into 5 ms
segments, sent at most 40 segments / 200 ms ahead of real time, then checks the reported position and prints PASS),
`torch --seconds N`. Background threads: a reader for IN reports and a poller sending `02` polls (E-stop mode alternates `0e`/`03`).
Safety: requires typing YES, caps of 2 in and 60 ipm, E-stop sent on Ctrl+C, on any error, and on exit. `-v` prints every OUT packet,
`--backend auto|hidraw|hidapi` picks the USB access method.
Tested only against a simulated device (fake hidapi module, and fake sysfs plus socketpair for hidraw): packets match the capture byte for byte,
and moves sum exactly.

## Where things stand right now (2026-12-06)

**The direct driver works on real hardware.** On Fedora, through `/dev/hidraw5` (the udev rule is installed, so sudo isn't needed):
- `status`: about 20 status reports per second (98 in 5 s), state 0 (E-stop), ready byte 0x81, and the echoed seq tracks our OUT packets.
- `enable`: state goes 0 → 1 straight away. The zero-filled `03 09` was enough.
- `move --axis x --dist 0.25 --ipm 20`: 157 segments, 3200 steps, peak 22 per segment. The controller reported exactly 3200 steps, so **PASS**.
- `torch --seconds 1`: the controller confirmed both ON and OFF through IN byte 41.

**New finding: enabling resets the position.** X read 3200 before `enable` and 0 right after it, so `03 09` **sets the board's
position counters**. Test with `enable --set-x`: the value written at byte 9 came back as **Y**, which suggests the layout is
shifted 4 bytes from the segments, with int32 **X @ 5, Y @ 9, Z @ 13, A @ 17** (byte 21 `0f` = axis mask?). Mach3's packet then
reads X=129380 (10.1 in), Y=40072 (3.13 in), Z=1988, A=204: Mach3 restoring its position after RESET. **Confirmed on hardware:**
`enable --set-x 3200 --set-y -640 --set-z 7` reads back X=3200, Z=7, and Y=0xFFFFFD80. The board **zero-extends** negative values
into the 8-byte status field, so decode status positions as **int32 from the low 4 bytes** (`rnr_test.py` now does).
Status byte 2 reads `01` briefly right after the init packet, then goes back to `81`. A real driver must send the current position here, or it will
lose machine coordinates on every reset. The position also persists on the board across E-stop and close/reopen.

## Driver module `crossfire/` (2026-12-06), tested on hardware

The standard-library-only package that replaces `rnr_test.py` as the base for the controller (`rnr_test.py` stays as the original proven reference):
- `protocol.py`: packet builders and the `Status` parser (pure functions).
- `transport.py`: hidraw / hidapi / sim device access.
- `motion.py`: trapezoid profile, and `linear_segments()` for straight multi-axis moves with exact per-axis totals.
- `controller.py`: the `Controller` class. A reader thread, plus a streamer thread that owns timing:
  segments go out at most `lead_s` (200 ms) ahead of the board, with a 30 ms poll. `enable("keep")` restores the reported position
  through `03 09`. Also `estop()`, `stop()` (E-stop, then re-enable at the reported position: an abrupt stop that keeps the coordinates),
  `torch()`, `move_rel/move_to` in inches, `queue_segments`, `wait_idle`, optional soft limits.
  Faults (the board drops to E-stop by itself, status lost during motion, USB error) send E-stop and block motion until `enable()`.
- `sim.py`: `SimDevice`, a simulated board (same packets, 5 ms segments, 20 ms status, enable/03 09/E-stop behaviour, the zero-extend quirk).
- `tests/test_crossfire.py`: 20 unit tests against the simulator (`python3 -m unittest -v tests.test_crossfire`).
- CLI: `python3 -m crossfire [--sim] [--yes] status|enable|move|square|stop-test|torch`.

Hardware results, all PASS: enable kept X=3200/Y=-640/Z=7. Diagonal 0.25 in moves out and back at 20 ipm were exact
(Y crossed zero correctly). A 0.5 in square at 30 ipm (840 segments, 4 moves streamed back to back) took 4.24 s for 4.20 s of
motion and returned exactly to the start. stop-test aborted a 1 in move after 0.094 in and stayed enabled at the reported position.
The torch was confirmed ON and OFF. Peak lead was 204 ms throughout.

## G-code side (2026-12-06), simulator only so far: the machine was disconnected

Our own parser rather than a library: the plasma subset is small, it keeps the project dependency-free, and it can refuse
what it doesn't understand. (`gcodeparser` only tokenises; `pygcode` is unmaintained and aimed at milling.)
- `crossfire/gcode.py`: `parse(text, start=)` gives a `Program` of `Line/Arc/Torch/Dwell/Pause` in absolute inches, plus
  `bounds()` (arc extremes included), `stats()` and warnings. Z/H/G28/unknown M codes are ignored with a warning; unknown G codes are errors.
- `crossfire/planner.py`: moves between torch/dwell/pause operations form a `Run` that starts and ends at rest. Look-ahead:
  corner speed by grbl junction deviation (0.001 in), arc speed by sqrt(a*r), backward pass. `RunSampler` integrates speed
  every 5 ms (accelerating, never faster than it can brake for the next limit), samples lines and arcs exactly, and rounds to absolute steps
  (ends are exact). Feed hold and override are just target-speed changes. Defaults: accel 10 in/s^2, rapid 200 ipm (CLI flags).
  Known behaviour: at corners each axis changes speed instantly by up to sqrt(8*a*dev) = 0.28 in/s (grbl-style).
- `crossfire/runner.py`: `ProgramRunner(controller, program, origin=)`. The torch only switches when stopped (waits out each run);
  M3 is followed by echo confirmation + pierce delay; hold (torch off when stopped, relight + pierce on resume),
  resume, abort (stop + torch off), M0 pause, override, preflight (soft limits, start position). Keeps ~20 segments queued on the PC.
- CLI `plan FILE` / `run FILE [--pierce S]`. `examples/` holds the capture's square and circle plus a metric bracket with holes and dwells.
- Tests: `tests/test_gcode.py` (26: parser, planner limits/exact ends/hold/override, runner end-to-end on the simulator incl. the torch
  never switching while moving). 46 tests in total, all passing.
- **Next hardware check (when reconnected, cutter off):** `python3 -m crossfire run examples/square_1in.nc`, then `circle_1in.nc`,
  then a Ctrl+C hold/resume during the circle. Expect "done" and the position back at the start.

## Web interface (2026-12-06), simulator only so far

`python3 -m crossfire serve [--sim] [--host] [--port 8080]`. Standard library only, including a minimal WebSocket implementation.
- `crossfire/app.py`: `Machine` owns everything (auto-reconnecting controller, settings + work zero saved in
  `~/.config/crossfire/settings.json`, jogging, programs, snapshot for the UI). Work = machine - origin.
  Jogging uses `planner.JogSampler` over ordinary `03 04` segments (not the untested `02 0a`/`03 05` jog packets), with a 50 ms lead
  while jogging, dead-man keepalive 0.35 s, and braking before soft limits. "Set machine home here" = E-stop, then enable with
  position 0,0, keeping work zero in place. Re-enabling an enabled machine does E-stop then enable (never re-sends enable while enabled).
- `crossfire/web.py`: HTTP static + `/ws` JSON protocol, 20 Hz status broadcast, Origin==Host check (blocks cross-site
  WebSocket hijacking), binds to 127.0.0.1 by default, jog stopped when any client disconnects.
- `crossfire/static/`: index.html, style.css, app.js (no frameworks, works offline). Screenshots checked at 1440 and 1024 px wide.
- `tests/test_web.py`: 13 end-to-end tests through a real WebSocket. **59 tests in total, all passing.**
- **Hardware checks still to do:** jog with the 50 ms lead (does it stutter?), step jogs, goto zero, run square/circle from the UI,
  hold/resume. Also the planner's corner behaviour (see the G-code section).

## DXF import / own CAM (2026-12-06)

The user chose to build our own rather than buy SheetCam ($279). **Dependency policy (user):** open-source, permissive,
widely used libraries are fine. Added `ezdxf` + `pyclipper` (both MIT) in `.venv` (`requirements.txt`), used only by
`crossfire/cam.py`; everything else stays standard library only, and the tests skip CAM without them.
- `crossfire/cam.py`: `dxf_to_gcode(data, settings, name) -> (gcode, report)`. Pipeline: ezdxf flatten, chain open pieces (grid
  endpoint matching), drop duplicates/degenerates, nesting by containment (even depth = outline, odd = hole), pyclipper
  round-join offset by kerf/2, direction (outline CW, holes CCW), start at the midpoint of a long edge with a perpendicular lead-in
  validated by the parity rule (lead point must be inside an even number of cut paths, and the lead must not cross any path),
  post-order nearest-neighbour ordering (inside first), small-hole feed, overcut, lower-left + margin origin.
  Units: `$INSUNITS`, else guessed from size (>60 units = mm) with a warning.
- Web: DXF upload (base64), CAM panel with layer checkboxes, Regenerate, Save G-code; warns when a program is larger than the
  table (soft-limit ranges, default 24x24). CLI: `cam FILE.dxf`.
- Checked on the user's files: WALL-SHORT gives a 12.81 x 4.935 outline path and 0.94 in hole paths with kerf 0.06 (so 12.75 x 4.875
  parts with 1.000 in holes), single pass, 107 in of cutting, about 3 min at 60 ipm (the dxf2gcode output cut each shape twice).
  The nested 24x48 sheet works but is 44 in wide: too big for the table. The pi stencil and traced screenshots are too fine for plasma
  (the warnings say so).
- Tests: `tests/test_cam.py` (15) + a DXF end-to-end web test. **75 tests in total, all passing** (`.venv/bin/python -m unittest ...`).
- Cut order option `order`: `nearest` (default) or `spread` (user request: no Z/THC, so avoid local heat build-up and warping).
  Constraint-aware greedy over "available" contours (all inner contours done); spread minimises a heat score
  sum(L_i * exp(-dt/30 s) / (d^2 + 1 in^2)) and travel only breaks near-ties.
- Known limits: straight lead-ins only (no arc leads), no automatic nesting, no tabs/bridges, curves are output as short G1 segments.

## Cut charts & material setup (2026-12-06)

User's cutter: **Razorweld 45**, mainly mild steel. `crossfire/cutchart.py` + `crossfire/cutcharts/*.json` (each with a `source`).
- `razorweld45.json`: transcribed from the user's chart image (25/40 A, arc V, pierce delay, optimum and max speed; mild steel,
  stainless, aluminium). The chart has no cut height, pierce height, kerf or nozzle. Two printed typos are flagged in row notes (MS 14 Ga max 640 ipm;
  SS 22 Ga mm/min). The speed used is the optimum column.
- `powermax45-t45m.json`: the user also pasted a Hypertherm T45m shielded mild-steel chart (to 1/2 in); kept, labelled Hypertherm.
- `recommend()` gives amps, torch height (chart, or the user's setting), pierce delay (null if not given), speed (capped at 300 ipm), kerf (measured per
  chart|material|row|nozzle via the 1 in test square: kerf = 1 - measured), and notes (no-Z pierce height, cap, missing data).
- Web: Material & cutter panel, recommendation card, kerf test square + Save kerf; Apply sets the CAM feed/kerf and the pierce delay and regenerates the DXF;
  Cycle start shows a confirm with current, torch height and material.
- Interpolation (`cutchart.interpolate`): common sizes missing from a chart (`STANDARD_SIZES`, e.g. 1/8 in → 40 A, 110.8 ipm, 0.5 s on the
  Razorweld, from 14 Ga/10 Ga) are added as `interpolated` rows; any thickness via row id `custom:<in>[@<amps>]`. Same current only; speed log-linear;
  pierce delay rounded up; no extrapolation above the thickest row (ChartError); below the thinnest uses the next thicker row. 86 tests passing.
- To get an official Razorweld chart with cut heights/kerf: Langmuir forum thread "Official Cut chart for Razorcut 45" (images from Jasic).

**Inputs:** per the user, the machine has **no limit switches**. Homing (if any) is probably done some other way, perhaps
current/stall sensing; unverified. A capture of Mach3's "Ref All Home" (if the profile has it) would show whether the board has a homing command.

## Open questions and risks

1. **Flow control**: how the host knows the board's buffer depth. Candidates: IN byte 5 (non-zero only during programs),
   or the gap between the OUT seq and the echoed seq. `rnr_test.py` avoids the issue with a 200 ms lead (Mach3 ran up to about 1.4 s ahead).
2. **`03 09` contents**: enabling with all zeros works, but it zeroes the position (see above). Position offsets
   X @ 5, Y @ 9, Z @ 13 confirmed on hardware, A @ 17 likely. Byte 21 (`0f`) is still unknown, maybe an axis mask.
3. **Inputs not mapped**: physical E-stop, arc-OK and probe bits (no limit switches on this machine). A new capture is needed that triggers each one.
4. **Config packet meaning** (`03 0f` value 0x0564 = 1380; `03 09` fields): change motor tuning in Mach3 and capture a RESET.
5. `03 04` byte 25 is unknown. It was non-zero during some step-jogs.

## Suggested next steps

1. ~~Get `rnr_test.py` PASSing on real hardware.~~ Done 2026-12-06. `03 09` position offsets confirmed too (X @ 5, Y @ 9, Z @ 13).
2. Run a second capture for the open questions: inputs, a buffer-filling long program, and a motor-tuning change followed by RESET.
3. ~~Turn `rnr_test.py` into a proper driver module.~~ Done: `crossfire/` (see above). Still missing: a real feed hold (needs the planner to ramp down), continuous jog (`02 0a` / `03 05` / `02 10`).
4. ~~G-code parser, planner and streamer~~ done (simulator-tested, see above). GUI: web interface done (see above). Original plan: G-code parser (G0/G1/G2/G3, G20/G21, G90/G91, M3/M5, dwell) → trajectory planner
   (look-ahead, accel limits, arcs cut into 5 ms segments) → streamer. Then a GUI with a toolpath preview, DRO, jog, zero,
   cycle start / feed hold / stop, and torch delays. Plasma specifics: pierce delay, M3 → arc wait (no arc-OK input on this machine yet).
5. Keep safety first: always E-stop on disconnect or error, a software watchdog, soft limits (2x2 ft table), and the plasma
   cutter off until the motion path is trusted.

## Files

| file | purpose |
|---|---|
| `capture.py` | Windows guided USBPcap capture (needs admin + USBPcap) |
| `analyze.py` | capture analysis, any OS |
| `rnr_test.py` | direct controller test driver (Linux hidraw / hidapi) |
| `PROTOCOL.md` | decoded protocol spec, with confidence level for each field |
| `README.md` | setup and usage for all tools, udev rule |
| `captures/20261205_235156/` | on the user's PC: `hub_USBPcap1.pcap`, `markers.jsonl`, `session.json`, Mach3 plugin and profile copies, test G-code |

## Incident 2026-12-06: arc stayed on after Stop

First real cuts (Razorweld 45, WALL-SHORT). After pressing Stop, the arc stayed on in one place (log: "Program aborted" then E-STOP 28 s later);
afterwards the cutter would not fire, although the board still echoed torch-on on later runs. Not reproduced in the simulator.
Weakness found and fixed: `ProgramRunner.abort()` waited up to 2 s for the runner thread *before* switching the torch off, and nothing
stopped that thread from switching it on again afterwards. Now:
- abort: torch bit off and E-stop first, then join the thread, then re-enable at the reported position.
- `Controller.torch(True, allowed=...)` checks the abort flag under the I/O lock. `enable()` always clears outputs. `wait_idle` returns (raises) on E-stop.
- The runner's `_run` always ends with the torch off (finally).
- Machine watchdog (every 0.1 s): torch commanded with no program running → off + error log; board echoing torch on 0.5 s after we commanded
  off → E-stop + error. Tests: tests/test_torch_safety.py (91 total).
Still open: whether the board's relay output really follows byte 5 in every state (check with a meter, cutter off), and why the cutter stopped firing.

## Bent parts (2026-12-08)

- `cam.py`: bend lines → perforation slots (open-path cuts: pierce, one G1, M5). Detection: layer regex `bend|fold`, or
  dashed straight leftovers (not joined into a shape) whose both ends touch a contour. Clipped to metal with pyclipper
  open-path intersection (even-odd over all contours). Path gaps = tab + kerf, ends = end + kerf/2. Slots get the
  innermost containing outline as parent, so ordering cuts them before it. Settings bend_mode/bend_layer_pattern/
  bend_slot_in/bend_tab_in/bend_end_in (persisted). Tests in test_cam.BendTests.
- STEP: `crossfire/unfold.py` runs `crossfire/freecad_unfold.py` inside FreeCAD (`freecadcmd`; Flatpak
  org.freecad.FreeCAD 26.3 installed --user on this machine, SheetMetal add-on cloned into its Mod dir, networkx in
  ~/.var/app/org.freecad.FreeCAD/data/crossfire-pylib via CF_PYLIB since FreeCAD ignores PYTHONPATH). Uses
  SheetMetalNewUnfolder.unfold(); BendInfo.angle is in degrees; BendInfo.radius is the bend face radius FreeCAD found
  (outer on the test part), not necessarily the inside radius. Verified: tests/data/l_bracket.step (1 mm, R2 inside, 46 + 26
  straight) unfolds to 75.833 mm at K 0.44 = 46 + 26 + (2 + 0.44)·π/2. Web: .step/.stp upload → load_step → CAM; K-factor
  in the CAM panel re-unfolds. CLI `unfold`. 100 tests (FreeCAD ones skip without it).
- Not done: bend direction (up/down) is not reported to the operator; multi-solid STEP uses the largest solid only.
- 2026-12-08 basket.step (Onshape, shelled box, sharp corners, 158 holes) unfolded to just its base with a bogus 127 mm
  "thickness": the part isn't sheet metal. Now freecad_unfold.convert_sharp(): outer face of each wall pair (antiparallel,
  thickness apart) → shell without holes (SheetMetalFromSolid can't take full-circle edges: edge.Vertexes[1] IndexError);
  spanning tree from the largest face = bends, other shared edges = rips; free edges pre-grown by thickness + 0.1 because
  the add-on's ripSeams offsets a single flat face's whole outline inward by the rip radius; invert chosen by matching the
  original bbox; holes cut back with extruded hole faces. basket → 623.963 x 573.163 mm = hand formula. Also an error
  now if no bends are found but the part isn't flat. tests/data/sharp_box.step + make_sharp_box.py. 101 tests.
- 2026-12-09 Start from line: `gcode.from_line(program, line, start, snap_to_pierce=True)` returns a program that rapids
  (torch off) from the current position to the resume point and continues. Default backs up to the last M3 at or before
  the line (no mid-contour pierce gouge); unticked, it lights the torch on the spot if the torch is on at that line. Web:
  click a listing line or type it, "back up to the pierce" checkbox, confirm dialog; `start` command takes
  start_line/snap_to_pierce. Tests: test_gcode.FromLineTests. 106 tests.
- 2026-12-09 Click-to-go on the preview: a click (pointer moved < 5 px, so dragging still pans) opens a menu at the
  point. "Move torch here" → web `goto` → Machine.goto_work(x, y) (work coords, rapid, torch off, soft limits apply).
  The point snaps to the toolpath within 10 px; within 18 px of a cut/feed path, "Start program from here" sets the
  start line to that path's G-code line (contour highlighted). JS syntax can be checked with gjs
  (`new Function(src)`), since node isn't installed. 107 tests.
