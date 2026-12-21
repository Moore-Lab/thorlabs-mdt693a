# thorlabs-mdt693a

Python driver for the Thorlabs **MDT693A** three-channel open-loop piezo controller, over its serial
port. Used by the xsphere-daq panel's tip-tilt mirror (`xsphere_daq/tiptilt.py`, the Tip-tilt tab), where
the MDT693A drives a KC1-PZ mount: this package sets each axis's DC level, and signal generators on the
rear modulation inputs add the motion.

```python
from mdt693a import MDT693A
m = MDT693A("COM3")
m.open()                 # reads the identity and the range switch; refuses a port that is not an MDT693
m.range_v, m.gain        # 75.0, 7.5  (rear switch 75 V -> 7.5 V out per V on a modulation input)
m.read_all()             # {'x': 47.2, 'y': 7.1, 'z': 5.4}
m.set("x", 37.5)         # 0..range, refused outside it; returns the read-back
m.close()                # the outputs keep their levels
```

`MDT693A(simulate=True)` answers like the real unit (echo, `*`, `!`), with optional modulation inputs
(`m.sim.ext_in`, or `m.sim.ext_fn(axis)`), for tests and the panel's `--tiptilt sim`.

## Protocol (firmware 2.03, measured 2026-11-17)

| | |
|---|---|
| line | 115200 baud, 8N1, commands end in CR (sent through NI-VISA's ASRL resources) |
| reply | the command echoed in lower case, then `*` and the answer: `XR?` → `xr?\r*[  47.2]\r` |
| unknown command | `!` (`ECHO?`, `friendly?`, `serial?`, `xvoltage?` are MDT693B commands) |
| identify | `I` or `ID?`: model, firmware, voltage range |
| range switch | `%` → `*[  75]` |
| set / read an axis | `XV37.50` / `XR?` (Y, Z likewise) |
| software limits | `XL?` → `0`, `XH?` → `150` |

Not yet measured on the unit: the reply to `XV`, whether the front knob still adds to a computer-set
level, and whether `XR?` reads the output including the modulation input (the tip-tilt assumes it does).

Tests: `python -m pytest tests` (hardware-free).
