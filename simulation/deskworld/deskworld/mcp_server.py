"""The arm as MCP tools over stdio, for Claude Code and Codex. Thin: client.py does the work.

    uv run python -m deskworld.mcp_server
"""

from __future__ import annotations

import contextlib
import io
import traceback

from mcp.server.mcpserver import Image, MCPServer
from mcp.server.mcpserver.exceptions import ToolError

from .client import ROOT, Arm, ArmError, arm

server = MCPServer("deskworld", instructions=(ROOT / "AGENTS.md").read_text())


def do(work, *args):
    try:
        return work(*args)
    except ArmError as e:
        raise ToolError(str(e)) from None


@server.tool()
def look(cameras: list[str] = ["front", "side"], width: int = 960) -> list:  # noqa: B006
    """See the desk. Returns a picture from each named camera: front, side."""
    out = []
    for name in cameras:
        out += [f"{name} camera:", Image(data=do(arm.picture, name, width), format="png")]
    return out


@server.tool()
def locate(camera: str, u: float, v: float, z: float = 0) -> dict:
    """Desk position in mm of a picture point. u, v run 0 to 1 from the top left. z is the height of
    the thing you are pointing at: 0 for the desk, 11 for the laptop's keys, or an object's top."""
    return do(arm.locate, camera, u, v, z)


@server.tool()
def go(x: float, y: float, z: float, tilt: float | None = None, roll: float | None = None) -> dict:
    """Move the middle of the claw opening to a point in desk mm. Leave tilt out for the most upright
    that works. Leave roll out to keep it. To grip a box flat, roll = atan2(y, x) in degrees minus how
    far the box is turned anticlockwise. Refuses before moving if any of the way is out of reach."""
    return do(arm.go, x, y, z, tilt, roll)


@server.tool()
def grip(mm: float) -> dict:
    """Open or close the claw to a gap of 2 to 48 mm. holding is true when something stopped it."""
    return do(arm.grip, mm)


@server.tool()
def press(x: float, y: float, roll: float | None = None) -> dict:
    """Press straight down at a point with one fingertip and come back up. Says which key the Mac got."""
    return do(arm.press, x, y, roll)


@server.tool()
def type(text: str) -> dict:
    """Type on the Mac, checking every key. Press two keys at least 60 mm apart first."""
    return do(arm.type, text)


@server.tool()
def run(code: str) -> list:
    """Run Python with `arm` ready to use, to make several moves in one turn. Returns what it prints
    and every picture it takes. arm.go(x, y, z, tilt, roll), arm.grip(mm), arm.press(x, y, roll),
    arm.type(text), arm.look(camera), arm.locate(camera, u, v, z),
    arm.square(x, y, turn) for the roll that grips a box flat, arm.state(), arm.stop(), arm.reset()."""
    shots = []

    class Watched(Arm):
        def picture(self, camera="front", width=960):
            data = super().picture(camera, width)
            shots.extend([f"{camera} camera:", Image(data=data, format="png")])
            return data

    text = io.StringIO()
    with contextlib.redirect_stdout(text), contextlib.redirect_stderr(text):
        try:
            exec(compile(code, "code", "exec"), {"arm": Watched(), "__name__": "__main__"})
        except ArmError as e:
            line = [f.lineno for f in traceback.extract_tb(e.__traceback__) if f.filename == "code"][-1]
            print(f"stopped at line {line}: {e}")
        except BaseException:
            traceback.print_exc()
    return [text.getvalue() or "(printed nothing)", *shots]


if __name__ == "__main__":
    server.run()
