"""Drive the simulated arm from Python or the shell. Starts the simulator if it isn't running.

    from deskworld.client import arm
    arm.go(300, 0, 80)

    uv run python -m deskworld.client go 300 0 80
    uv run python -m deskworld.client look front
    uv run python -m deskworld.client run moves.py     # `arm` is ready to use; - reads stdin
"""

from __future__ import annotations

import json
import os
import subprocess
import sys
import time
from math import atan2, degrees
from pathlib import Path
from urllib.error import HTTPError, URLError
from urllib.parse import urlencode
from urllib.request import Request, urlopen

ROOT = Path(__file__).resolve().parents[1]
PORT = int(os.environ.get("DESKWORLD_PORT", 8777))


class ArmError(RuntimeError):
    """The arm refused, or a person took over. The message says what to do."""


class Arm:
    def __init__(self, port=PORT):
        self.port, self.url = port, f"http://127.0.0.1:{port}"

    def start(self):
        """Start the simulator in the background and wait until it answers."""
        (ROOT / "out").mkdir(exist_ok=True)
        with open(ROOT / "out/live.log", "w") as log:
            server = subprocess.Popen(
                [sys.executable, "-m", "deskworld.live", "--port", str(self.port)],
                cwd=ROOT, stdin=subprocess.DEVNULL, stdout=log, stderr=log, start_new_session=True)
        for _ in range(300):
            time.sleep(0.1)
            try:
                urlopen(self.url + "/api/state", timeout=5).close()
            except HTTPError as e:
                raise ArmError(f"something else is using port {self.port}") from e
            except (URLError, OSError):
                if server.poll() is not None:
                    break
                continue
            return print(f"Started the desk. Watch it at {self.url}", file=sys.stderr)
        raise ArmError(f"the simulator did not start; see {ROOT / 'out/live.log'}")

    def ask(self, path, body=None):
        data = None if body is None else json.dumps(body).encode()
        request = Request(self.url + "/api/" + path, data, {"Content-Type": "application/json"})
        for attempt in range(2):
            try:
                with urlopen(request, timeout=600) as reply:
                    return reply.read()
            except HTTPError as e:
                try:
                    why = json.loads(e.read())["error"]
                except (ValueError, KeyError):
                    why = f"port {self.port} belongs to some other program ({e}); set DESKWORLD_PORT"
                raise ArmError(why) from None
            except URLError as e:
                if attempt or not isinstance(e.reason, ConnectionRefusedError):
                    raise ArmError(f"no answer from {self.url}: {e.reason}") from None
                self.start()

    def op(self, name, **args):
        out = json.loads(self.ask(name, {k: v for k, v in args.items() if v is not None}))
        if out.get("note"):
            print(f"{name}: {out['note']}", file=sys.stderr)
        return out

    def go(self, x, y, z, tilt=None, roll=None):
        """Move the middle of the claw opening to a point, in mm."""
        return self.op("go", x=x, y=y, z=z, tilt=tilt, roll=roll)

    def grip(self, mm):
        """Open or close the claw to a gap of 2 to 48 mm."""
        return self.op("grip", mm=mm)

    def press(self, x, y, roll=None):
        """Press straight down at a point with one fingertip and say which key registered."""
        return self.op("press", x=x, y=y, roll=roll)

    def type(self, text):
        """Type on the Mac. Press two keys far apart first."""
        return self.op("type", text=text)

    def picture(self, camera="front", width=960):
        """PNG bytes from a camera."""
        return self.ask("look?" + urlencode({"camera": camera, "width": int(width)}))

    def look(self, camera="front", width=960):
        """Save a picture and return its path."""
        desk = "" if self.port == 8777 else f"_{self.port}"
        path = ROOT / f"out/look_{Path(camera).name}{desk}.png"
        path.parent.mkdir(exist_ok=True)
        path.write_bytes(self.picture(camera, width))
        return str(path)

    def locate(self, camera, u, v, z=0):
        """Desk position of a picture point (0 to 1 from the top left) at height z."""
        return json.loads(self.ask("locate?" + urlencode(dict(camera=camera, u=u, v=v, z=z))))

    def square(self, x, y, turn=0):
        """Roll that puts the fingers flat on the sides of a box at x, y, turned `turn` degrees
        anticlockwise from square with the desk."""
        return round((degrees(atan2(y, x)) - turn + 45) % 90 - 45, 1)

    def state(self):
        return json.loads(self.ask("state"))

    def stop(self):
        return json.loads(self.ask("stop", {}))

    def reset(self):
        """Put the desk, the objects and the arm back to the start."""
        return json.loads(self.ask("reset", {}))


arm = Arm()
COMMANDS = ("go", "grip", "press", "type", "look", "locate", "state", "stop", "reset", "square", "run")


def value(text):
    try:
        return float(text)
    except ValueError:
        return text


def main(argv):
    if not argv or argv[0] not in COMMANDS:
        raise SystemExit(f"{__doc__}\ncommands: {' '.join(COMMANDS)}")
    name, *args = argv
    try:
        if name == "run":
            code = sys.stdin.read() if args[0] == "-" else Path(args[0]).read_text()
            exec(compile(code, args[0], "exec"), {"arm": arm, "__name__": "__main__"})
        else:
            out = arm.type(" ".join(args)) if name == "type" else getattr(arm, name)(*map(value, args))
            print(out if isinstance(out, str) else json.dumps(out))
    except (ArmError, TypeError) as e:
        raise SystemExit(f"{name}: {e}") from None


if __name__ == "__main__":
    main(sys.argv[1:])
