"""A single soft contact on the fixed jaw taps a simulated bank of spring-loaded keys."""

from __future__ import annotations

import json
from argparse import ArgumentParser

import mujoco as mj
import numpy as np

from .demo import expert
from .geometry import GAP_MAX, POKE, ROOT, TIP
from .plant import Plant, playback
from .settings import HOME

KEY_X = 345.0
POSITIONS = [(KEY_X + row * 19.05, col * 19.05) for row in range(-2, 3) for col in range(-3, 4)]
CENTER = 18
TEST_KEYS = [CENTER + i * 7 + j for i in (-1, 0, 1) for j in (-1, 0, 1)]


class SwitchRig(Plant):
    def __init__(self):
        self.audit = True
        self.m = mj.MjModel.from_xml_path(str(ROOT / "sim/keypad.xml"))
        self.d = mj.MjData(self.m)
        self.geoms = {i: self.m.geom(i).name for i in range(self.m.ngeom)}
        self.reset()

    def reset(self):
        self.peak = np.zeros(6)
        self.incidents = set()
        self.touched = set()
        self.setpoint = HOME.copy()
        self.key = 0
        self.travel_log = []
        self.contact_log = []
        mj.mj_resetDataKeyframe(self.m, self.d, 0)
        self.d.qpos[:6] = self.d.ctrl[:] = self.setpoint
        mj.mj_forward(self.m, self.d)

    @property
    def travel(self):
        return self.d.qpos[6:] * 1000

    @property
    def poke(self):
        return self.d.site("poke").xpos * 1000.0

    def contacts(self):
        for c in self.d.contact:
            pair = {self.geoms[c.geom1], self.geoms[c.geom2]}
            if pair == {"right_pad", f"key{self.key}"}:
                self.touched.add(self.key)
                self.contact_log.append(c.pos.copy() * 1000.0)
            else:
                self.incidents.add("/".join(sorted(pair)))
        return set()

    def advance(self, command, hook):
        self.tick(command)
        self.travel_log.append(self.travel.copy())
        if hook:
            hook()


def press(rig, key, hook=None, cmd=expert):
    """Offset the reach pose for the rubber bumper. Stop on simulated switch travel."""
    if key not in range(1, len(POSITIONS) + 1):
        raise ValueError("choose a key on the 5 by 7 fixture")
    rig.reset()
    rig.key = key
    x, y = POSITIONS[key - 1]
    # Downward tool, world-aligned opening. Local Z is world X, local Y is world Y.
    px, py, pz = POKE
    u, v = x - pz, y - py
    # Swing the moving cap out of the way before the fixed one descends.
    width = GAP_MAX
    start = np.array([200.0, 0.0, 70.0])
    above = np.array([u, v, px - TIP + 24.0])

    def slide(a, b, n):
        for t in np.linspace(0.0, 1.0, n):
            pos = a + (b - a) * t * t * (3 - 2 * t)
            rig.advance(cmd(*pos, 0, width), hook)

    slide(start, above, 118)
    for height in np.arange(above[2], px - TIP + 12.0, -0.085):
        rig.advance(cmd(u, v, height, 0, width), hook)
        if rig.travel[key - 1] > 1.65 or rig.incidents:
            break
    slide(np.array([u, v, height]), above, 42)
    slide(above, start, 118)
    maxima = np.max(rig.travel_log, axis=0)
    other = float(max(0, np.max(np.delete(maxima, key - 1))))
    success = (
        key in rig.touched
        and 1.5 <= maxima[key - 1] < 3.0
        and other < 0.25
        and max(rig.travel) < 0.25
        and not rig.incidents
    )
    return dict(
        key=key,
        success=bool(success),
        max_travel_mm=maxima.round(3).tolist(),
        returned_mm=rig.travel.round(3).tolist(),
        neighbor_mm=round(other, 4),
        incidents=sorted(rig.incidents),
        touches=sorted(rig.touched),
    )


def main():
    p = ArgumentParser(description=__doc__)
    mode = p.add_mutually_exclusive_group()
    mode.add_argument("--key", type=int, choices=range(1, len(POSITIONS) + 1))
    mode.add_argument("--all", action="store_true", help="test every switch on the 5 by 7 fixture")
    p.add_argument("--view", action="store_true")
    p.add_argument("--policy", help="optional learned tabletop .npz")
    args = p.parse_args()
    command = expert
    if args.policy:
        from .train import Policy

        command = Policy.load(args.policy)
    rig = SwitchRig()
    keys = range(1, len(POSITIONS) + 1) if args.all else [args.key] if args.key else TEST_KEYS
    with playback(rig, args.view) as hook:
        result = [press(rig, key, hook, command) for key in keys]
    print(json.dumps(result, indent=2))
    if not all(r["success"] for r in result):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
