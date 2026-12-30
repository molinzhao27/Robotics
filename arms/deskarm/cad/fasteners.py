"""Independent hole alignment inspection of the emitted meshes, in each link frame.

A model with an inverted cheek can pass an interference test yet be impossible
to assemble. Cast eight radial rays inside each specified bore and check the
distance to material. Covers, heads and internal screw threads are separate.
"""

from __future__ import annotations

from collections import defaultdict

import numpy as np

from deskarm.geometry import (
    CHEEK,
    ECC,
    FORE,
    H_FRONT,
    PLATE,
    ROLL_X,
    SHOULDER,
    UPPER,
    UPPER_FACE,
    WRIST_CHEEK,
    link_name,
)

from .base import BOLT_R, HOLD, POST
from .claw import CX, SEAT
from .claw import ROOT as HOOK_SEAT
from .common import M2, M3, PILOT, X, Y, Z
from .edge import BOLTS, JAW, POD_BORE, POD_SEAT, POD_Z, REAR, RISE, SCREW_X, TAIL_BORE, THICK
from .edge import POSTS as JACK_POSTS
from .edge import SEAT as BASE_SEAT
from .hand import POSTS
from .links import HORN_RECESS, HORN_SEAT, LUGS, ROLL_LUGS
from .verify import Check


def stations():
    """Yield body, printed part name, bolt axis, nominal bore and centre in mm."""
    for x in HOLD:
        for y in (-16.6, 16.6):
            yield "base", "03_yaw_strap", Z, M3, (x, y, 60.9)
            yield "base", "01_deck", Z, PILOT, (x, y, 55.0)
    for p in POST:
        x, y = (p @ [BOLT_R, 0, 0, 1])[:2]
        yield "base", "02_ring", Z, M3, (x, y, 72.4)
        yield "base", "01_deck", Z, PILOT, (x, y, 66.0)
    for x, y in BOLTS:
        yield "base", "01_deck", Z, M3, (x, y, 17)
        yield "base", "01_deck", Z, M3, (x, y, BASE_SEAT - 1)
        yield "base", "32_saddle", Z, M3, (x, y, 11)
    for s in (-1, 1):
        yield "base", "32_saddle", X, PILOT, (REAR + 5, s * 30, POD_Z)
        yield "base", "30_bus_lid", X, M3, (REAR - 5.5, s * 30, POD_Z)
        yield "base", "30_bus_lid", X, POD_BORE, (REAR + 2.5 - POD_SEAT - 1.0, s * 30, POD_Z)
        yield "base", "31_bus_tray", X, M3, (REAR - 2, s * 30, POD_Z)
        yield "base", "32_saddle", Z, 7, (SCREW_X, s * 8, JAW - 1)
    for y in JACK_POSTS:
        yield "base", "33_pad", Z, M3, (SCREW_X, y, -THICK - 6)
        yield "base", "33_pad", Z, 7.7, (SCREW_X, y, -THICK - 3)
        yield "base", "32_saddle", Z, TAIL_BORE, (SCREW_X, y, JAW - 10)
        yield "base", "34_riser", Z, TAIL_BORE, (SCREW_X, y, JAW + 4)
        yield "base", "35_wheel", Z, 8, (SCREW_X, y, JAW + RISE + 4)
    horn = ((7, 0), (-7, 0), (0, 7), (0, -7))
    for x, z in horn:
        yield "turret", "04_turntable", Z, M2, (x, z, 65.5)
        yield "wrist", "11_yoke", X, M2, (ROLL_X - H_FRONT - 1.75, x + ECC, z)
        yield "hook", "37_hook", Z, M2, (CX + x, ECC + z, HOOK_SEAT + 1.75)
    for body, label, length in (
        ("upper", "06_upper", UPPER),
        ("fore", "07_forearm", FORE),
        ("wrist", "08_wrist", None),
    ):
        for sign in (-1, 1):
            part = link_name(label, sign)
            cheek = CHEEK if length else WRIST_CHEEK
            outside = UPPER_FACE if length == UPPER else cheek + PLATE
            for x, z in horn:
                yield body, part, Y, HORN_RECESS, (x, (outside - 0.9) * sign, z)
                yield body, part, Y, M2, (x, (HORN_SEAT - 0.6) * sign, z)
                yield body, part, Y, M2, (x, 21 * sign, z)
            for x, z in LUGS if length else ROLL_LUGS:
                x += length or ROLL_X
                yield body, part, Y, M3, (x, (cheek + 0.45) * sign, z)
                if length:
                    yield body, part, Y, 6.45, (x, (outside - 0.75) * sign, z)
                yield (
                    body,
                    "09_socket" if length else "11_yoke",
                    Y,
                    PILOT,
                    (x, (16 if length else 21) * sign, z),
                )
    for body, offset in (("turret", 0.0), ("upper", UPPER), ("fore", FORE)):
        part = "04_turntable" if body == "turret" else "09_socket"
        for z in (-10.25, 10.25):

            def point(x, y, z=z, body=body, offset=offset):
                return (-z, y, SHOULDER + x) if body == "turret" else (offset + x, y, z)

            yield body, part, Y, M2, point(-8.3, -17.86)
            yield body, "25_crown", Y, M2, point(-8.3, -19.1)
            yield body, part, Y, M2, point(-32.75, 17.2)
    for y, z in POSTS:
        yield "hand", "12_roll_cup", X, PILOT, (ROLL_X + 15, y, z)
        yield "hand", "29_band", X, M3, (74, y, z)
        yield "hand", "36_cradle", X, M3, (84.25, y, z)
    for z in (8.3, 32.8):
        for y in (-10.25, 10.25):
            yield "hand", "12_roll_cup", X, M2, (ROLL_X + 18, ECC - z, y)
            yield "hand", "36_cradle", Z, M2, (CX + y, ECC - z, SEAT - 1.75)


def inspect_bores():
    check = Check()
    parts = defaultdict(list)
    for info, shape in zip(check.info, check.shapes):
        parts[(info["body"], info["name"])].append(shape)
    count = 0
    problems = []
    for body, part, axis, diam, centre in stations():
        candidates = parts[(body, part)]
        plane = np.eye(3)[np.array(axis) == 0]
        for angle in np.arange(8) * np.pi / 4.0:
            direction = np.array([np.cos(angle), np.sin(angle)]) @ plane
            end = np.array(centre) + 6 * direction
            hits = [hit.distance * 6 for geom in candidates for hit in geom.ray_cast(centre, end)]
            if not hits or abs(min(hits) - diam / 2) > 0.04:
                problems.append((body, part, centre, diam, min(hits) * 2 if hits else None))
                break
        count += 1
    return count, problems


if __name__ == "__main__":
    count, problems = inspect_bores()
    print(f"{count} bore stations, {len(problems)} errors")
    for p in problems:
        print(p)
    if problems:
        raise SystemExit(1)
