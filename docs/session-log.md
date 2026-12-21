# thorlabs-mdt693a — Development Session Log

Running record of development for **this repo only**. Newest entries first.

---

## 2026-11-18 — The driver remembers the setpoint (the read-back adds the knob)

- `XR?` reads the output: setpoint + front knob + modulation. On the rig the knobs add +0.4 / +2.4 / +0.2 V.
  A relative move from the read-back would also add the knob.
- `MDT693A.setpoint` (and `state()["setpoint"]`) holds each axis's setpoint as last written, or None.
  - `set()` records it.
  - An accepted raw `XV<v>` records it; any other non-query raw command forgets all three.
  - `ramp()` now walks from the setpoint. Only when the setpoint is unknown does it start from the read-back,
    which previously put its first step off by the knob.
- `SimLine.knob` simulates the knobs.
- Tests: 3 new (11 in all).

---

## 2026-11-17 (night) — Replies framed properly; the unit measured; a front panel

- **Bug, found live:** the unit echoes at once but answers tens of ms later. The 30 ms quiet rule cut replies
  after the echo, so reads failed, or the late answer went to the next query (Y showed X's value). The
  tip-tilt then believed wrong DC levels and refused moves.
  - Now `reply_complete` knows each reply's end (`]` for reads, `*` for sets, the address for `I`). Only
    `XL?`/`XH?` wait for 250 ms of quiet.
  - `parse_reply` reads only what follows this command's echo.
  - Tested with a port that answers 80 ms late.
- **Measured on the unit** (firmware 2.03, 75 V switch):
  - `XR?` reads the real output, including the modulation input.
  - The front knob ADDS to the level set over serial.
  - Modulation gain is +7.7 V/V for positive inputs, but negative inputs clamp near −0.7 V (−1 V → −5.3,
    −2 V → −6.0). The simulator now clamps the same way.
  - The reply to `XV` is the echo then `*`.
- `MDT693A.ramp` (knob-like walk at 20 V/s in 1 V steps) and `MDT693A.command` (one raw command).
- `mdt693a/webapp.py` + `static/index.html`: the front panel the parent mounts at `/piezo` (X/Y/Z read-back,
  ramped set, raw command box).
- Tests: 8.

---

## 2026-11-17 — Driver, simulator, tests

Lucas connected an MDT693A (COM3, its own FTDI adapter, serial FTCL27DS) to drive a KC1-PZ tip-tilt
mount, with generators on its X/Y/Z modulation inputs. Read-only probe of the unit: firmware 2.03, rear
range switch at 75 V, outputs X 47.2 V, Y 7.1 V, Z 5.4 V; replies as in the README's table (lower-case
echo, `*`, `!` for unknown commands).

- `mdt693a/device.py`: `MDT693A` (open checks the identity and reads the range; `read`, `read_all`,
  `set` with range check and optional read-back, `limits`, `state`) and `SimLine`.
- `tests/test_device.py`: replies recorded from the unit, the simulator, refusals (6 tests).
- Not yet measured (needs a write, so Lucas's go-ahead): the `XV` reply, knob vs computer, and whether
  `XR?` includes the modulation input.
