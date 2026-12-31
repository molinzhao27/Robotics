"""Independent HAND20 kinematics and drive envelopes. mm, degrees.

Re-derived from contract.md, deliberately not importing handcad, so that
analyze.py can cross-check the two. Inputs live in inputs.json.
"""
import json
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
IN = json.loads((HERE / "inputs.json").read_text())
FINGERS = ("index", "middle", "ring", "little")
DIGITS = FINGERS + ("thumb",)
SUFFIX = {d: ("spread", "mcp", "pip", "dip") for d in FINGERS}
SUFFIX["thumb"] = ("opposition", "cmc", "mcp", "ip")


def rot(axis, deg):
    a = np.radians(deg)
    c, s = np.cos(a), np.sin(a)
    return np.array({"x": [[1, 0, 0], [0, c, -s], [0, s, c]],
                     "y": [[c, 0, s], [0, 1, 0], [-s, 0, c]],
                     "z": [[c, -s, 0], [s, c, 0], [0, 0, 1]]}[axis])


def T(p=(0, 0, 0), R=None):
    m = np.eye(4)
    m[:3, 3] = p
    if R is not None:
        m[:3, :3] = R
    return m


def chain(digit, q, thumb=None):
    """Returns (stator frames before rotation, link frames after rotation, tip)."""
    if digit == "thumb":
        t = {**IN["thumb"], **(thumb or {})}
        R0 = rot("x", t.get("tilt", 0)) @ rot("z", t["yaw"])
        a, b, c = t["lengths"]
        off = [T(t["opposition"], R0), T(t["cmc_offset"]),
               T((0, a, 0), rot("y", t["roll"])), T((0, b, 0))]
        clock = 90
    else:
        root, (a, b, c) = IN["fingers"][digit]
        s = IN["spread_offset"]
        off = [T(np.subtract(root, (0, s, 0))), T((0, s, 0)), T((0, a, 0)), T((0, b, 0))]
        clock = -90
    F, stators, links = np.eye(4), [], []
    for i, (o, ang) in enumerate(zip(off, q)):
        S = F @ o
        stators.append(S @ T(R=rot("y", clock)) if i == 0 else S)
        F = S @ T(R=rot("z" if i == 0 else "x", -ang))
        links.append(F)
    return stators, links, (F @ [0, c, 0, 1])[:3]


def pad(link, length, width=17.0):
    """Assumed pad contact: 8 mm behind the skin tip, half a finger width palmar."""
    return (link @ [0, length - 8, -width / 2, 1])[:3], -link[:3, 2]


def limits(digit):
    return np.array(IN["limits"]["thumb" if digit == "thumb" else "finger"], float)


def lengths(digit):
    return IN["thumb"]["lengths"] if digit == "thumb" else IN["fingers"][digit][1]


def pose(name):
    return {d: IN["poses"][name][d] for d in DIGITS}
