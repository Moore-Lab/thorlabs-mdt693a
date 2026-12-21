"""Thorlabs MDT693A three-channel open-loop piezo controller, over its serial port.

Protocol (firmware 2.03, measured on the rig 2026-11-17; command names as in
the MDT693A manual and pylablib's ``MDT69xA``):

* 115200 baud, 8N1, commands end in CR.
* The unit echoes every command in lower case, then answers after a ``*``:
  ``XR?`` -> ``xr?\\r*[  47.2]\\r``; ``%`` -> ``%\\r*[  75]\\r``;
  ``XL?`` -> ``xl?\\r*0``. An unknown command answers ``!``.
* ``XV<volts>`` / ``YV`` / ``ZV`` set an axis, ``XR?`` reads it, ``I`` (or
  ``ID?``) identifies, ``%`` reads the rear-panel range switch (75, 100 or
  150 V), ``XL?`` / ``XH?`` read the software limits.

The output of each axis is the computer setpoint PLUS the front-panel knob
PLUS the axis's rear modulation input times a gain set by the range switch
(7.5 V/V at 75 V, 10 at 100, 15 at 150), clamped to 0..range. That sum is what
makes the unit a tip-tilt driver here: this module sets the DC operating point,
and signal generators on the modulation inputs add the motion on top.

``XR?`` reads that sum, never the setpoint alone, so :class:`MDT693A`
remembers the setpoint it last wrote (``setpoint``). A relative move must
start from it, or every move would also add the knob (2026-11-18: the knobs
add +0.4 / +2.4 / +0.2 V to X / Y / Z).

Never raises on construction; ``open`` refuses a port whose device does not
identify as an MDT693.
"""

from __future__ import annotations

import re
import threading
import time
from typing import Dict, Optional

AXES = ("x", "y", "z")
BAUD = 115200
RANGES_V = (75.0, 100.0, 150.0)
#: The modulation-input gain is the range over 10 V.
GAIN_PER_RANGE = {r: r / 10.0 for r in RANGES_V}
QUIET_S = 0.25          # with no recognisable end, a reply is over after this much quiet
TAIL_S = 0.015          # after a recognisable end, what may still trail (a CR)
REPLY_TIMEOUT_S = 1.5   # the longest any reply may take
_NUM = re.compile(r"[-+]?\d+(?:\.\d+)?")


class MDTError(RuntimeError):
    """The controller refused, did not answer, or is not an MDT693."""


def _after_echo(text: str, command: str) -> str:
    """What follows THIS command's echo; anything before it is a late reply to
    an earlier command and is not this one's answer (2026-11-17: a 30 ms gap
    rule cut replies after the echo, and the late answer to XR? was read as
    YR?'s). Without an echo at all, the whole text."""
    echo = command.strip().lower()
    low = text.lower()
    i = low.rfind(echo + "\r")
    if i < 0:
        i = low.rfind(echo)
        if i < 0:
            return text
    return text[i + len(echo):]


def reply_complete(raw: bytes, command: str) -> bool:
    """Whether ``raw`` already holds the whole reply to ``command``."""
    ans = _after_echo(raw.decode("ascii", "replace"), command)
    if "!" in ans:
        return True
    c = command.strip().upper()
    if c.endswith("R?") or c == "%":
        return "]" in ans                          # *[  47.2]
    if re.fullmatch(r"[XYZ]V[-+]?\d+(?:\.\d+)?", c):
        return "*" in ans                          # a set answers with the prompt
    if c in ("I", "ID?"):
        return "thorlabs.com" in ans.lower()
    return False                                   # XL?, XH?: no terminator; wait for quiet


def parse_reply(raw: bytes, command: str) -> str:
    """The answer part of a reply: echo and prompt stripped.

    ``b'xr?\\r*[  47.2]\\r'`` -> ``'[  47.2]'``. Raises MDTError on ``!`` (the
    unit's "unknown command"), on an empty reply, and on a read whose
    bracketed number has not arrived.
    """
    text = raw.decode("ascii", "replace").replace("\x00", "")
    if not text.strip():
        raise MDTError(f"no reply to {command!r}")
    ans = _after_echo(text, command).strip("\r\n ")
    if ans.startswith("!"):
        raise MDTError(f"the controller did not accept {command!r} (it answered '!')")
    ans = ans.lstrip("*>").strip()
    c = command.strip().upper()
    if (c.endswith("R?") or c == "%") and "]" not in ans:
        raise MDTError(f"incomplete reply to {command!r}: {text!r}")
    return ans


def parse_number(answer: str, command: str) -> float:
    m = _NUM.search(answer)
    if m is None:
        raise MDTError(f"no number in the reply to {command!r}: {answer!r}")
    return float(m.group(0))


def _axis(axis) -> str:
    a = str(axis).strip().lower()
    if a not in AXES:
        raise ValueError(f"axis must be x, y or z, got {axis!r}")
    return a


class _VisaLine:
    """The serial port through pyvisa (NI-VISA's ASRL resources)."""

    def __init__(self, port: str):
        self.port = port
        self._inst = None

    def open(self) -> None:
        import pyvisa
        name = self.port.upper()
        resource = name if name.startswith("ASRL") else f"ASRL{name.replace('COM', '')}::INSTR"
        rm = pyvisa.ResourceManager()
        self._inst = rm.open_resource(resource, baud_rate=BAUD, data_bits=8,
                                      write_termination="\r", read_termination=None,
                                      timeout=int(REPLY_TIMEOUT_S * 1000))
        self._drain()

    def close(self) -> None:
        inst, self._inst = self._inst, None
        if inst is not None:
            try:
                inst.close()
            except Exception:
                pass

    def _drain(self) -> bytes:
        out = b""
        try:
            n = self._inst.bytes_in_buffer
            if n:
                out = self._inst.read_bytes(n)
        except Exception:
            pass
        return out

    def exchange(self, command: str) -> bytes:
        """Write ``command`` and read until its reply is complete.

        The unit echoes at once but can take tens of ms more to answer (an
        ADC read for XR?), so "quiet for a moment" is not the end of a reply:
        :func:`reply_complete` knows each reply's last character, and only
        replies without one (XL?, XH?) fall back to :data:`QUIET_S` of quiet.
        """
        if self._inst is None:
            raise MDTError("the port is not open")
        self._drain()                          # a stale reply must not answer this one
        self._inst.write(command)
        out = b""
        start = last = time.monotonic()
        done_at = None
        while True:
            n = self._inst.bytes_in_buffer
            now = time.monotonic()
            if n:
                out += self._inst.read_bytes(n)
                last = now
                if done_at is None and reply_complete(out, command):
                    done_at = now
            elif done_at is not None and now - done_at >= TAIL_S:
                return out
            elif out and now - last >= QUIET_S:
                return out
            elif now - start >= REPLY_TIMEOUT_S:
                return out
            time.sleep(0.003)


class SimLine:
    """A simulated MDT693A answering like the real one (echo, ``*``, ``!``)."""

    def __init__(self, range_v: float = 75.0):
        self.port = "sim"
        self.range_v = float(range_v)
        self.volts = {a: 0.0 for a in AXES}       # the computer setpoints
        self.knob = {a: 0.0 for a in AXES}        # the front knobs, which add to them
        self.ext_in = {a: 0.0 for a in AXES}     # modulation inputs, for tests
        self.ext_fn = None                        # or axis -> volts, e.g. simulated generators
        self.sent: list = []

    def open(self) -> None:
        pass

    def close(self) -> None:
        pass

    def output(self, axis: str) -> float:
        ext = self.ext_fn(axis) if self.ext_fn is not None else self.ext_in[axis]
        # The real inputs follow only positive voltages: they clamp near -0.7 V
        # (measured 2026-11-17: -1 V gave -5.3 V of output, -2 V gave -6.0 V).
        ext = max(ext, -0.7)
        v = (self.volts[axis] + self.knob[axis]
             + GAIN_PER_RANGE.get(self.range_v, self.range_v / 10) * ext)
        return max(0.0, min(self.range_v, v))

    def exchange(self, command: str) -> bytes:
        self.sent.append(command)
        echo = command.lower() + "\r"
        c = command.strip().upper()
        if c in ("I", "ID?"):
            body = (f"*     \r\r\rModel MDT693A Piezo Control Module\rFirmware Version: 2.03\r"
                    f"Voltage Range: 0V to {self.range_v:g}V\rThorlabs, Inc.\r\r")
            return (echo + body).encode()
        if c == "%":
            return (echo + f"*[{self.range_v:4.0f}]\r").encode()
        m = re.fullmatch(r"([XYZ])R\?", c)
        if m:
            return (echo + f"*[{self.output(m.group(1).lower()):6.1f}]\r").encode()
        m = re.fullmatch(r"([XYZ])V([-+]?\d+(?:\.\d+)?)", c)
        if m:
            self.volts[m.group(1).lower()] = max(0.0, min(self.range_v, float(m.group(2))))
            return (echo + "*").encode()
        m = re.fullmatch(r"([XYZ])([LH])\?", c)
        if m:
            return (echo + ("*0\x00" if m.group(2) == "L" else "*150")).encode()
        return (echo + "!\x00").encode()


class MDT693A:
    """One controller. Thread-safe; one exchange at a time."""

    def __init__(self, port: str = "", *, simulate: bool = False, range_v: float = 75.0):
        self.simulated = bool(simulate)
        self.port = "sim" if simulate else str(port or "")
        self._line = SimLine(range_v) if simulate else _VisaLine(self.port)
        self._lock = threading.RLock()
        self.connected = False
        self.error = ""
        self.info: Dict = {}
        self.range_v: Optional[float] = None
        #: Each axis's computer setpoint as this object last wrote it, or None
        #: when it is not known: nothing written yet, or a raw command that may
        #: have changed it. The unit cannot be asked for it, because XR? reads
        #: the output, which adds the knob and the modulation input.
        self.setpoint: Dict[str, Optional[float]] = {a: None for a in AXES}

    @property
    def sim(self) -> Optional[SimLine]:
        return self._line if isinstance(self._line, SimLine) else None

    @property
    def gain(self) -> Optional[float]:
        """Volts out per volt on a modulation input (range / 10)."""
        return self.range_v / 10.0 if self.range_v else None

    # --- lifecycle --------------------------------------------------------------
    def open(self) -> bool:
        """Open the port and check it is an MDT693. Reads only. Never raises."""
        with self._lock:
            if self.connected:
                return True
            if not self.port:
                self.error = self.error or "no port: name one (COMx), or plug the controller in"
                return False
            try:
                self._line.open()
                ident = parse_reply(self._line.exchange("I"), "I")
                if "MDT69" not in ident.upper():
                    raise MDTError(f"{self.port} is not an MDT693 (it answered {ident[:60]!r})")
                info = {"model": "", "firmware": "", "range_text": ""}
                for line in ident.replace("\r", "\n").splitlines():
                    line = line.strip()
                    if line.startswith("Model"):
                        info["model"] = line.split()[1] if len(line.split()) > 1 else line
                    elif line.lower().startswith("firmware"):
                        info["firmware"] = line.split(":", 1)[-1].strip()
                    elif line.lower().startswith("voltage range"):
                        info["range_text"] = line.split(":", 1)[-1].strip()
                self.info = info
                self.range_v = self._read_range()
                self.connected = True
                self.error = ""
                return True
            except Exception as exc:
                self._line.close()
                self.connected = False
                self.error = str(exc) if isinstance(exc, MDTError) else f"{type(exc).__name__}: {exc}"
                return False

    def close(self) -> None:
        """Release the port. The outputs hold their levels (the unit keeps them)."""
        with self._lock:
            self._line.close()
            self.connected = False

    def _ask(self, command: str) -> str:
        with self._lock:
            if not self.connected and command not in ("I", "%"):
                raise MDTError(self.error or "the MDT693A is not connected")
            try:
                raw = self._line.exchange(command)
            except MDTError:
                raise
            except Exception as exc:
                self.connected = False
                self.error = f"the serial link failed ({type(exc).__name__}: {exc})"
                raise MDTError(self.error)
            return parse_reply(raw, command)

    def _read_range(self) -> float:
        v = parse_number(self._ask("%"), "%")
        if v not in RANGES_V:
            raise MDTError(f"the range switch read {v:g} V, not 75, 100 or 150")
        return v

    # --- the axes ---------------------------------------------------------------
    def read(self, axis) -> float:
        """The axis's output voltage as the controller reports it."""
        a = _axis(axis)
        return parse_number(self._ask(f"{a.upper()}R?"), f"{a.upper()}R?")

    def read_all(self) -> Dict[str, float]:
        return {a: self.read(a) for a in AXES}

    def limits(self, axis) -> Dict[str, float]:
        a = _axis(axis).upper()
        return {"low": parse_number(self._ask(f"{a}L?"), f"{a}L?"),
                "high": parse_number(self._ask(f"{a}H?"), f"{a}H?")}

    def set(self, axis, volts: float, readback: bool = True) -> Optional[float]:
        """Set an axis's DC level (0..range). Returns the read-back (None
        without ``readback``, which a ramp's intermediate steps skip).

        Refuses rather than clamps: a level outside the range is a mistake in
        whatever computed it, and the piezo should not move at all then.
        """
        a = _axis(axis)
        v = float(volts)
        rng = self.range_v
        if rng is None:
            raise MDTError("the range is unknown: the controller is not connected")
        if not (0.0 <= v <= rng):
            raise ValueError(f"{v:g} V is outside the controller's 0-{rng:g} V range")
        with self._lock:
            self._ask(f"{a.upper()}V{v:.2f}")
            self.setpoint[a] = round(v, 2)
        return self.read(a) if readback else None

    def ramp(self, axis, volts: float, *, slew_v_per_s: float = 20.0, step_v: float = 1.0,
             sleep=time.sleep) -> float:
        """Walk an axis to ``volts`` in steps of at most ``step_v`` at
        ``slew_v_per_s`` (a knob turned smoothly, not a jump). Returns the read-back.

        Starts from the remembered setpoint. Only when that is unknown does it
        start from the read-back, which includes the knob, so the first step
        can be off by the knob's amount."""
        a = _axis(axis)
        target = float(volts)
        if self.range_v is None or not (0.0 <= target <= self.range_v):
            raise ValueError(f"{target:g} V is outside the controller's 0-{self.range_v or 0:g} V range")
        with self._lock:
            start = self.setpoint[a]
            if start is None:
                start = self.read(a)
            n = max(1, int(abs(target - start) // step_v) + 1)
            dt = abs(target - start) / n / slew_v_per_s
            t0 = time.monotonic()
            for i in range(1, n + 1):
                self.set(a, round(start + (target - start) * i / n, 2), readback=False)
                wait = t0 + i * dt - time.monotonic()
                if i < n and wait > 0:
                    sleep(wait)
            return self.read(a)

    def command(self, text: str) -> str:
        """Send one raw command and return the raw reply text (the front panel's
        troubleshooting box). Note XV here is a step, not a ramp.

        An accepted ``XV<v>`` updates the remembered setpoint. Any other
        command that is not a query forgets every setpoint, since it may have
        moved one."""
        cmd = str(text or "").strip()
        if not cmd or len(cmd) > 32 or any(ord(ch) < 32 for ch in cmd):
            raise ValueError("one command, printable, at most 32 characters")
        with self._lock:
            if not self.connected:
                raise MDTError(self.error or "the MDT693A is not connected")
            raw = self._line.exchange(cmd)
            text = raw.decode("ascii", "replace").replace("\x00", "")
            c = cmd.upper()
            m = re.fullmatch(r"([XYZ])V([-+]?\d+(?:\.\d+)?)", c)
            if m and "!" not in _after_echo(text, cmd):
                v = float(m.group(2))
                if self.range_v is not None:
                    v = max(0.0, min(self.range_v, v))
                self.setpoint[m.group(1).lower()] = round(v, 2)
            elif not (c.endswith("?") or c in ("I", "%")):
                self.setpoint = {a: None for a in AXES}
        return text

    def state(self) -> Dict:
        return {"port": self.port, "simulated": self.simulated, "connected": self.connected,
                "error": self.error, "info": self.info, "range_v": self.range_v,
                "gain": self.gain, "setpoint": dict(self.setpoint)}
