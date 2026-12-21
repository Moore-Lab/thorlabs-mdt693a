"""The MDT693A's bare front panel as a web page: three axes, set and read.

Mounts in the xsphere-daq panel at /piezo (any prefix works: the page's URLs
are relative). It shares the MDT693A object with the tip-tilt, whose lock
serialises every exchange on the port.
"""

from __future__ import annotations

import os
from typing import Optional

from .device import AXES, MDT693A, MDTError

_PAGE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "static", "index.html")


def create_app(mdt: Optional[MDT693A], reason: str = ""):
    from fastapi import Body, FastAPI, HTTPException
    from fastapi.responses import FileResponse, HTMLResponse

    app = FastAPI(title="MDT693A")
    app.state.mdt = mdt

    @app.get("/")
    def index():
        if mdt is None:
            return HTMLResponse(
                "<!doctype html><meta charset='utf-8'><body style='background:#111;color:#ddd;"
                "font-family:system-ui;padding:24px'><h2 style='color:#c77'>MDT693A is unavailable"
                f"</h2><pre style='color:#bbb;white-space:pre-wrap'>{reason}</pre></body>",
                status_code=503)
        return FileResponse(_PAGE, headers={"Cache-Control": "no-cache"})

    def need() -> MDT693A:
        if mdt is None:
            raise HTTPException(503, reason or "no MDT693A in this panel")
        return mdt

    def call(fn, *a, **kw):
        try:
            return fn(*a, **kw)
        except ValueError as exc:
            raise HTTPException(422, str(exc))
        except MDTError as exc:
            raise HTTPException(503, str(exc))

    @app.get("/api/state")
    def state():
        m = need()
        out = m.state()
        out["volts"], out["read_errors"] = {}, {}
        if m.connected:
            for a in AXES:
                try:
                    out["volts"][a] = m.read(a)
                except Exception as exc:
                    out["read_errors"][a] = str(exc)
        return out

    @app.post("/api/set")
    def set_axis(payload: dict = Body(default_factory=dict)):
        m = need()
        axis = payload.get("axis")
        try:
            volts = float(payload.get("volts"))
        except (TypeError, ValueError):
            raise HTTPException(422, "volts must be a number")
        read = call(m.ramp, axis, volts)
        return {"axis": axis, "volts": volts, "read": read}

    @app.post("/api/command")
    def command(payload: dict = Body(default_factory=dict)):
        m = need()
        return {"command": payload.get("command"), "reply": call(m.command, payload.get("command"))}

    @app.post("/api/reconnect")
    def reconnect():
        m = need()
        m.close()
        m.open()
        return state()

    return app
