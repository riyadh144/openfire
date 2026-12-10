# CrossFire Gen 1 controller: USB protocol notes

Decoded from capture `20261205_235156` (28 guided steps, about 89k packets).
Confidence: **sure** = confirmed by several steps and the numbers add up exactly;
**likely** = consistent with what was seen but not proven; **?** = guess.

## Device

| | |
|---|---|
| USB ID | `A720:F803` |
| Strings | `RobotAndRobot.com`, `RNR ECO MOTION 2.0`, serial `816FAD79CE5` |
| Class | **HID**, so no special driver is needed. Any OS can talk to it with `hidapi`. |
| Endpoints | `0x01` interrupt OUT, 64 B, 1 ms · `0x81` interrupt IN, 64 B, 20 ms |
| Reports | OUT report `02` (9 bytes) and `03` (27 bytes) · IN report `01` (49 bytes) |

The board is a generic **RnR ECO Motion 2.0** USB motion controller from RobotAndRobot.
It isn't custom Langmuir hardware. Searching for that name may turn up more documentation.

All multi-byte numbers are **little-endian**.

## Common header (every OUT report)

```
byte 0     report id (02 or 03)
byte 1     command
byte 2     00
byte 3-4   uint16 sequence number, +1 on every OUT packet, wraps         (sure)
```

## Machine scale

**12,800 steps per inch** on both X and Y (sure): a 1 in step-jog = 12,800 steps, 0.1 in = 1,279–1,280,
and MDI `G0 X1 Y1` = 12,800 on each axis.

## OUT report 03: motion segments (27 bytes)

```
03 cc 00 ss ss 00 00 00 00 XX XX XX XX YY YY YY YY ZZ ZZ ZZ ZZ AA AA AA AA ?? 00
```

| bytes | meaning |
|---|---|
| 1 | `04` = planned move segment (MDI, G-code, step-jog) · `05` = continuous-jog segment (sure) |
| 9–12 | int32 **X steps in this segment** (signed) (sure) |
| 13–16 | int32 **Y steps** (sure) |
| 17–20 | int32 Z steps (likely; this machine has no Z) |
| 21–24 | int32 A steps (likely) |
| 25 | ? (often non-zero with cmd 04 during the step-jog trials) |

* **Each segment = 5 ms of motion** (sure). Checks: `G1 X2 F30` (30 ipm = 6,400 steps/s) sent
  403 segments of up to 32 steps, and the move took 2.10 s (403 × 5 ms = 2.0 s plus accel).
  A rapid peaks at 320 steps/segment = 64,000 steps/s = **300 ipm**.
* So the PC does **all trajectory planning** (accel, decel, arcs) and streams per-5-ms step
  counts. The board only generates step pulses.
* The host sends segments **about 3× faster than real time** (≈1 per ms over USB), so the
  board has a **segment buffer**. Flow control is still to be confirmed (see "open questions").
* Moves ramp smoothly: for example `6, 19, 29, 32, 32 … 32, 26, 13, 3`.

## OUT report 03, other commands

| cmd | when | example | notes |
|---|---|---|---|
| `0f` | Mach3 start, after RESET | `03 0f 00 ss ss 00… [16-17]=64 05 …` | config; 0x0564 = 1380 (?). Sent right after `09` |
| `09` | after every RESET | `03 09 00 ss ss 64 f9 01 00 88 9c 00 00 c4 07 00 00 cc 00 00 00 0f …` | **set position + initialise** (sure that it sets the position: zeros reset it on hardware). int32 positions in steps: **X @ 5, Y @ 9, Z @ 13** (sure: each value read back exactly on hardware), **A @ 17** (likely). That's 4 bytes earlier than in the segments. Mach3's packet = X 129380, Y 40072, Z 1988, A 204. Byte 21 = `0f` (axis mask?) |

## OUT report 02: control / poll (9 bytes)

```
02 cc 00 ss ss OO 00 PP 00
```

| bytes | meaning |
|---|---|
| 5 | **outputs**: bit `0x08` = **torch relay** (sure: matches every M3/M5) · during jog-start (`0a`), values 0–3 = jog axis? (likely) |
| 7 | `05` only in cmd `0e` |

| cmd | meaning (seen) |
|---|---|
| `03` | **idle poll / keep-alive**, about every 30 ms (sure) |
| `06` | poll while a planned move or program is active (likely) |
| `0e` | poll while in **E-stop** (sent with `03` in alternation, byte 7 = `05`) (sure) |
| `0a` | **start of jog**, sent right before the `05` segments (sure) |
| `10` | **end of jog** (key released) (sure) |
| `07`, `02` | sent as a pair on **RESET (enable)**, followed by `03 09` and `03 0f` (sure) |
| `01` | **E-stop pressed** (sure) |
| `08` | **Stop** pressed during a program (likely; seen only in `stop_midprogram`) |

## IN report 01: status (49 bytes, about every 20–30 ms)

```
01 SS 81 qq qq BB 00 00 00 [X 8B] [Y 8B] [Z 8B] [A 8B] OO 00 ?? [clock] ??
```

| bytes | meaning |
|---|---|
| 1 | **state**: `00` E-stop/disabled · `01` enabled idle · `02` jogging · `06` running a planned move · `07` decelerating / finishing (sure) |
| 2 | `01` before Mach3 opens it, `81` once initialised (likely). Also reads `01` briefly right after `03 09`. |
| 3–4 | sequence number of the **last OUT packet received** (echo) (sure) |
| 5 | non-zero only while a program runs: 4/6/7/8/10. Probably **buffer fill or queue depth** (?) |
| 9–16 | **X position in steps** (sure). 8-byte field, but **decode the low 4 bytes as int32**: a negative value set via `03 09` reads back zero-extended (−640 → `80 fd ff ff 00 00 00 00`) |
| 17–24 | **Y position** (sure, same int32 rule) |
| 25–32 | Z position (sure, Z=7 read back; same int32 rule) |
| 33–40 | A position (likely, same int32 rule) |
| 41 | **output echo**: bit `0x08` follows the torch output within about 40 ms (sure) |
| 43–46 | free-running device clock, roughly 1 tick per ms in byte 44 (likely) |
| 48 | ? (`30` most of the time) |

No physical inputs (limits, probe, arc-OK) were exercised in this capture, so their bits are unknown.

## Sequences

**Connect / Mach3 start**
1. `03 0f` (config)
2. While in E-stop: alternate `02 0e` / `02 03` about every 30 ms. Status byte 1 = `00`.

**RESET (enable)**
`02 07` → `02 02` → `03 09` (init/positions) → `03 0f` (config). Status byte 1 goes `00 → 01`.

**Continuous jog**
`02 0a` → stream `03 05` segments (steps per 5 ms) while the key is held → `02 10` on release.
Status goes `02` (jogging) → `07` → `01`.

**Planned move (MDI, step-jog, G-code)**
Stream `03 04` segments with the full accel/cruise/decel profile, polling with `02 06`.
Status goes `01 → 06 → 07 → 01`.

**G-code programs** (sure)
`run_square` and `run_circle` stream ordinary `03 04` segments: the 1 in square runs at about 433 steps/50 ms
(≈ 40 ipm = F40), and the circle comes through as smoothly varying X/Y steps. Mach3 does the arc interpolation; the
board only ever sees straight 5 ms segments. The torch bit turns on before the first segment and off after the last.

**Torch**
Set bit `0x08` in byte 5 of every `02` poll for as long as the torch should stay on.

**E-stop**
`02 01`, and status byte 1 goes to `00`. Motion in progress stops: in `estop_moving`, 38,853 steps
were sent but only 30,376 executed, so the board **drops its buffer** on E-stop.

## Open questions (next capture)

1. **Flow control.** How does the PC know how many segments the board can hold? Candidates: IN byte 5,
   or the gap between the OUT sequence number and the echo in IN bytes 3–4.
2. **Inputs.** Byte positions of limit switches, E-stop button, arc-OK and probe. To find them,
   trigger each one while idle.
3. **Config values** in `03 0f` and `03 09`: change steps/inch, velocity or acceleration in Mach3 Motor
   Tuning, then capture a RESET to see what changes.
4. Meaning of cmd `04` byte 25.
