"""The MDT693A driver against replies recorded from the rig's unit (2026-11-17)
and the simulator. Hardware-free."""
import pytest

from mdt693a import MDT693A, MDTError, parse_number, parse_reply

# Verbatim from the rig's MDT693A, firmware 2.03, range switch at 75 V.
IDENT = (b"i\r*     \r\r\rModel MDT693A Piezo Control Module\rFirmware Version: 2.03\r"
         b"Voltage Range: 0V to 75V\rThorlabs, Inc. Newton, NJ 07860\rwww.thorlabs.com\r\r")


def test_replies_recorded_from_the_unit():
    assert parse_number(parse_reply(b"xr?\r*[  47.2]\r", "XR?"), "XR?") == 47.2
    assert parse_number(parse_reply(b"%\r*[  75]\r", "%"), "%") == 75
    assert parse_number(parse_reply(b"xl?\r*0\x00", "XL?"), "XL?") == 0
    assert parse_number(parse_reply(b"xh?\r*150", "XH?"), "XH?") == 150
    assert "MDT693A" in parse_reply(IDENT, "I")
    with pytest.raises(MDTError, match="did not accept"):
        parse_reply(b"echo?\r!\x00", "echo?")
    with pytest.raises(MDTError, match="no reply"):
        parse_reply(b"", "XR?")


class _SlowUnit:
    """A pyvisa-like port that echoes at once and answers ``delay`` s later, the
    way the rig's unit did on 2026-11-17 (a 30 ms gap rule then cut every reply
    after the echo, and XR?'s late answer was read as YR?'s)."""

    def __init__(self, delay=0.08):
        import time
        self.time, self.delay, self.buf, self.pending, self.volts = time, delay, b"", [], {}

    @property
    def bytes_in_buffer(self):
        now = self.time.monotonic()
        while self.pending and self.pending[0][0] <= now:
            self.buf += self.pending.pop(0)[1]
        return len(self.buf)

    def read_bytes(self, n):
        out, self.buf = self.buf[:n], self.buf[n:]
        return out

    def write(self, cmd):
        now = self.time.monotonic()
        self.buf += cmd.lower().encode() + b"\r"
        c = cmd.upper()
        if c.endswith("R?"):
            ans = f"*[{self.volts.get(c[0], 0.0):6.1f}]\r"
        elif c[1] == "V":
            self.volts[c[0]] = float(c[2:])
            ans = "*"
        else:
            ans = "!"
        self.pending.append((now + self.delay, ans.encode()))


def test_a_slow_answer_is_waited_for_and_never_given_to_the_next_query():
    from mdt693a.device import _VisaLine
    line = _VisaLine("COM0")
    line._inst = _SlowUnit(delay=0.08)
    line._inst.volts = {"X": 11.0, "Y": 0.8}
    assert parse_number(parse_reply(line.exchange("XR?"), "XR?"), "XR?") == 11.0
    assert parse_number(parse_reply(line.exchange("YR?"), "YR?"), "YR?") == 0.8
    parse_reply(line.exchange("XV12.50"), "XV12.50")
    assert parse_number(parse_reply(line.exchange("XR?"), "XR?"), "XR?") == 12.5


def test_a_late_answer_to_an_earlier_query_is_ignored():
    assert parse_number(parse_reply(b"*[  11.0]\ryr?\r*[   0.8]\r", "YR?"), "YR?") == 0.8
    with pytest.raises(MDTError, match="incomplete"):
        parse_reply(b"yr?\r", "YR?")


def test_open_reads_identity_and_range():
    m = MDT693A(simulate=True, range_v=75)
    assert m.open() and m.connected
    assert m.info["model"] == "MDT693A" and m.info["firmware"] == "2.03"
    assert m.range_v == 75 and m.gain == 7.5


def test_set_and_read_back():
    m = MDT693A(simulate=True)
    m.open()
    assert m.set("x", 37.5) == pytest.approx(37.5)
    assert m.sim.sent[-2:] == ["XV37.50", "XR?"]
    assert m.read_all()["x"] == pytest.approx(37.5)


def test_levels_outside_the_range_are_refused_not_clamped():
    m = MDT693A(simulate=True, range_v=75)
    m.open()
    m.set("y", 10)
    for bad in (-1, 75.5, 150):
        with pytest.raises(ValueError):
            m.set("y", bad)
    assert m.read("y") == pytest.approx(10)
    with pytest.raises(ValueError):
        m.set("w", 1)


def test_a_port_that_is_not_an_mdt_is_refused():
    m = MDT693A(simulate=True)
    m._line.exchange = lambda c: b"\r!\x00"
    assert not m.open() and not m.connected
    assert "did not accept" in m.error or "not an MDT" in m.error


def test_no_port_does_not_raise():
    m = MDT693A("")
    assert not m.open() and "no port" in m.error


def test_the_setpoint_is_remembered_because_the_readback_adds_the_knob():
    m = MDT693A(simulate=True)
    m.open()
    assert m.setpoint == {"x": None, "y": None, "z": None}
    m.sim.knob["y"] = 2.4                     # the rig's Y knob, 2026-11-18
    assert m.set("y", 32) == pytest.approx(34.4)
    assert m.setpoint["y"] == 32.0 and m.state()["setpoint"]["y"] == 32.0


def test_a_ramp_walks_from_the_setpoint_not_the_readback():
    m = MDT693A(simulate=True)
    m.open()
    m.sim.knob["y"] = 2.5
    m.set("y", 10)
    m.sim.sent.clear()
    m.ramp("y", 12, sleep=lambda s: None)
    writes = [float(c[2:]) for c in m.sim.sent if c.startswith("YV")]
    # From the read-back (12.5) the first write would have jumped the setpoint
    # by 2.3 V; from the setpoint every write is between 10 and 12.
    assert writes and all(10 <= w <= 12 for w in writes) and writes[-1] == 12
    assert m.setpoint["y"] == 12 and m.read("y") == pytest.approx(14.5)


def test_raw_commands_keep_the_setpoint_honest():
    m = MDT693A(simulate=True)
    m.open()
    m.set("x", 20)
    m.command("XV25")
    assert m.setpoint["x"] == 25.0
    m.command("XR?")                          # a query changes nothing
    assert m.setpoint["x"] == 25.0
    m.command("QQ")                           # not a query: could have moved anything
    assert m.setpoint == {"x": None, "y": None, "z": None}
