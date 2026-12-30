"""Measure seats, thread starts and tip clearances on the exported Talon parts.

These are nominal distances on solid meshes. The real servo threads and
the clearance around the captured PCB need a separate fit test.
"""

from collections import Counter, defaultdict

import numpy as np

from deskarm.geometry import (
    ECC,
    FORE,
    PLATE,
    ROLL_X,
    TURNTABLE,
    UPPER,
    WRIST_CHEEK,
    link_name,
)

from .base import BOLT_R, HOLD, KEEP_SEAT, POST, STRAP_SEAT
from .channel import SOCKET_SEAT
from .claw import BACK, CX, ROOT
from .edge import BOLTS, LAND, PAD, POD_SEAT, POD_Z, REAR, SCREW_X, SEAT, THICK, WASHER
from .edge import POSTS as JACK_POSTS
from .hand import J5_LAND, POSTS
from .links import HORN_SEAT, LUGS, ROLL_LUGS
from .verify import Check


def inspect():
    check = Check()
    meshes = defaultdict(list)
    for name, mesh in zip(check.names, check.shapes):
        meshes[name].append(mesh)
    counts = Counter()

    def measure(part, receiver, origin, axis, length, expected):
        """Shoot parallel rays along the shank, from just outside the head seat."""
        v = np.array(axis, dtype=float)
        basis = np.eye(3)[v == 0]
        point = np.asarray(origin)
        horn = length == 6
        nut = receiver in ("base/saddle_nut", "base/pad_nut")
        size = (2 if horn else 3, length)

        def hits(name, offset):
            start = point + offset - v * 0.2
            end = start + v * 140.0
            return sorted(
                h.distance * 140.0 - 0.2 for m in meshes[name] for h in m.ray_cast(start, end)
            )

        contact_rays = 0
        for deg in range(0, 360, 45):
            phi = np.radians(deg + 9)
            r = np.array([np.cos(phi), np.sin(phi)]) @ basis
            # Sample inside the head's bearing ring, outside the clearance bore.
            face = hits(part, r * (1.58 if horn else 2.50 if part == "base/30_bus_lid" else 2.12))
            # Only the pod has an interrupted seat, with one slot and one
            # square step under the head to bridge without print support.
            if face and abs(face[0]) <= 0.025:
                contact_rays += 1
            face_heights = (0, 0.2, 0.4) if part == "base/30_bus_lid" else (0,)
            # The metal discs are clearance envelopes, without modelled threads.
            seat = hits(receiver, r * (1.58 if horn else 1.95 if nut else 1.42))
            # At the radiused rear corners of 11, the first fraction of the
            # thread is interrupted. Enforce the usable depth on every ray.
            entry_tol = 0.16 if receiver == "wrist/11_yoke" else 0.025
            if (
                not face
                or min(abs(face[0] - z) for z in face_heights) > 0.025
                or len(seat) < 2
                or abs(seat[0] - expected) > entry_tol
            ):
                raise ValueError((part, receiver, origin, deg, face, seat))
            if horn or nut:
                # A through bolt projects beyond the captured nut, into free
                # space in the saddle. Disc screws must stay inside the horn.
                spare = length - seat[1] if nut else seat[1] - length
                assert spare >= 0.74, (receiver, origin, spare)
            else:
                assert length - seat[0] >= 5.35 and seat[1] >= length - 0.03, (
                    receiver,
                    origin,
                    seat,
                )
                floor = hits(receiver, r * 0.15)
                if floor and floor[0] < length + 0.55:
                    raise ValueError((receiver, origin, "pilot bottoms", floor))
        assert contact_rays >= (4 if part == "base/30_bus_lid" else 8), (origin, contact_rays)
        counts[size] += 1

    for x, z in [(7, 0), (0, 7), (-7, 0), (0, -7)]:
        measure(
            "turret/04_turntable", "turret/J1_horn", (x, z, TURNTABLE + 3.5), (0, 0, -1), 6, 3.5
        )
        measure("wrist/11_yoke", "wrist/J5_horn", (J5_LAND - 3.5, ECC + x, z), (1, 0, 0), 6, 3.5)
        measure("hook/37_hook", "hook/J6_horn", (CX + x, ECC + z, ROOT + 3.5), (0, 0, -1), 6, 3.5)
        for s in (-1, 1):
            for part, disc in (
                ("upper/06_upper", "upper/J2_horn"),
                ("fore/07_forearm", "fore/J3_horn"),
                ("wrist/08_wrist", "wrist/J4_horn"),
            ):
                group, name = part.split("/")
                measure(
                    group + "/" + link_name(name, s),
                    disc,
                    (x, s * HORN_SEAT, z),
                    (0, -s, 0),
                    6,
                    3.55,
                )
    for x, y in BOLTS:
        measure("base/saddle_washer", "base/saddle_nut", (x, y, SEAT + 0.5), (0, 0, -1), 25, 21.8)
    for rot in POST:
        x, y = (rot @ [BOLT_R, 0, 0, 1])[:2]
        measure("base/02_ring", "base/01_deck", (x, y, KEEP_SEAT), (0, 0, -1), 10, 4.05)
    for s in (-1, 1):
        for x in HOLD:
            measure(
                "base/03_yaw_strap", "base/01_deck", (x, s * 16.6, STRAP_SEAT), (0, 0, -1), 10, 1.8
            )
        for body, plate, span in (("upper", "06_upper", UPPER), ("fore", "07_forearm", FORE)):
            for x, z in LUGS:
                measure(
                    body + "/" + link_name(plate, s),
                    body + "/09_socket",
                    (span + x, s * SOCKET_SEAT, z),
                    (0, -s, 0),
                    10,
                    4.6,
                )
        for x, z in ROLL_LUGS:
            measure(
                "wrist/08_wrist",
                "wrist/11_yoke",
                (ROLL_X + x, s * (WRIST_CHEEK + PLATE), z),
                (0, -s, 0),
                10,
                3.75,
            )
        measure(
            "base/30_bus_lid",
            "base/32_saddle",
            (REAR + 2.5 - POD_SEAT, s * 30, POD_Z),
            (1, 0, 0),
            25,
            16.9,
        )
    for y in JACK_POSTS:
        # The pressure assembly is bolted together first. The adjustment
        # nut, washer, free end and both riser cases are tested in edge_check.
        measure(
            "base/pad_head_washer",
            "base/pad_nut",
            (SCREW_X, y, -THICK - LAND + WASHER),
            (0, 0, -1),
            25,
            PAD - LAND + 2 * WASHER,
        )
    for y, z in POSTS:
        measure("hand/36_cradle", "hand/12_roll_cup", (BACK, y, z), (-1, 0, 0), 25, 18)
    return counts


if __name__ == "__main__":
    for (d, length), n in sorted(inspect().items()):
        print(f"{n} measured M{d} x {length} screw positions")
