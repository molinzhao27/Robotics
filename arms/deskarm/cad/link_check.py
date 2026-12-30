"""Insert each side plate over the installed horns and socket, then approach every screw."""

from __future__ import annotations

import numpy as np
from manifold3d import Manifold

from deskarm.geometry import (
    CHEEK,
    EXAMPLE,
    FORE,
    PLATE,
    ROLL_X,
    UPPER,
    WRIST_CHEEK,
    frames,
    link_name,
)

from .channel import SOCKET_SEAT
from .links import HORN_SEAT, LUGS, ROLL_LUGS
from .verify import Check


def seating_areas(check):
    """Measure both faces of the joint, independent of the screw ray checks.

    Sample 0.01 mm inside each solid to exclude the pocket and the free
    area outside the socket. Also verify that each key engages the pocket
    without bottoming out. Distances are axial and areas in square mm.
    """
    by_name = dict(zip(check.names, check.shapes))
    areas = {}
    for body, plate, minimum in (("upper", "06_upper", 390.0), ("fore", "07_forearm", 520.0)):
        for sign in (-1, 1):
            name = link_name(plate, sign)
            orient = (sign * 90, 0, 0)
            beam = by_name[body + "/" + name].rotate(orient)
            socket = by_name[body + "/09_socket"].rotate(orient)
            area = (beam.slice(CHEEK + 0.01) ^ socket.slice(CHEEK - 0.01)).area()
            if area < minimum:
                raise ValueError((name, "insufficient area bearing on 09", area))
            key = beam.slice(CHEEK - 3.20)
            if (key ^ socket.slice(CHEEK - 3.20)).area() > 0.01:
                raise ValueError((name, "key overlaps socket walls"))
            # A slice halfway through the intended 0.2 mm key relief is empty.
            bottom = socket.slice(CHEEK - 3.50)
            if (beam.slice(CHEEK - 3.35) ^ bottom).area() > 0.01:
                raise ValueError((name, "key bottoms before its land seats"))
            if (key ^ bottom).area() < 210:
                raise ValueError((name, "inadequate load key"))
            areas[name] = round(area, 2)
    return areas


def inspect():
    check = Check()
    print("Socket bearing areas in mm²", seating_areas(check))
    transforms = frames(EXAMPLE)
    approaches = steps = 0
    stack = [
        ("upper", "turret", "06_upper", UPPER),
        ("fore", "upper", "07_forearm", FORE),
        ("wrist", "fore", "08_wrist", None),
    ]
    for body, previous, label, length in stack:
        # The proximal motor is already mounted. The distal unit, including
        # its hub and screws, may be preassembled off the arm.
        to_local = np.linalg.inv(transforms[body])
        fixed = []
        cheeks = {}
        for p, g in zip(check.info, check.shapes):
            name = p["name"]
            if p["body"] == body and name == link_name(label, np.sign(g.bounding_box()[1])):
                cheeks[int(np.sign(g.bounding_box()[1]))] = g
            elif p["body"] in (body, previous) or (body == "wrist" and p["body"] == "hand"):
                if p["body"] == body and name == "fork_heads":
                    continue
                transform = to_local @ transforms[p["body"]]
                fixed.append((name, g.transform(transform[:3])))
        assert len(cheeks) == 2

        def clear(test, parts, sign, distance, label=label):
            bb = test.bounding_box()
            for k, piece in parts:
                b = piece.bounding_box()
                if any(b[j + 3] <= bb[j] + 1e-5 or b[j] >= bb[j + 3] - 1e-5 for j in range(3)):
                    continue
                vol = (test ^ piece).volume()
                if vol > 0.02:
                    raise ValueError(
                        f"{label} against {k}, {sign=}, {distance=}, overlap {vol:.4f} mm³"
                    )

        for sign, cheek in cheeks.items():
            for distance in np.linspace(40, 0, 161):
                clear(cheek.translate((0, sign * distance, 0)), fixed, sign, distance)
                steps += 1
            fixed.append((label, cheek))
        # Probe each head seat from outside, including the recessed wrist screws.
        for sign in (-1, 1):
            face = WRIST_CHEEK + PLATE
            pilots = [(x, z, HORN_SEAT, 2.2) for x, z in ((-7, 0), (0, -7), (7, 0), (0, 7))]
            for x, z in LUGS if length else ROLL_LUGS:
                pilots.append(((length or ROLL_X) + x, z, SOCKET_SEAT if length else face, 2.90))
            for x, z, start, radius in pilots:
                tool = Manifold.cylinder(95, radius, radius, 48).rotate((-90 * sign, 0, 0))
                clear(tool.translate((x, sign * (start + 0.01), z)), fixed, sign, 0.0)
                approaches += 1
    print(f"{steps} lateral fit samples and {approaches} screw paths clear.")


if __name__ == "__main__":
    inspect()
