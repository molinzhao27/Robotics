"""Check assembly order and driver access against actual oriented triangle meshes."""

from __future__ import annotations

import numpy as np
from manifold3d import Manifold

from deskarm.geometry import ECC

from .base import BOLT_R, HOLD, KEEP_SEAT, POST, STRAP_SEAT
from .edge import BOLTS, POD_SEAT, POD_Z, REAR
from .edge import SEAT as WASHER_SEAT
from .hand import MID_END, POSTS
from .verify import Check


def inspect():
    arm = Check()
    shapes = list(zip(arm.names, arm.shapes))
    skirt = dict(shapes)["base/30_bus_lid"]
    stack = [
        (k, s)
        for k, s in shapes
        if (k.startswith("base/") and s is not skirt)
        or k.startswith(("turret/04_", "turret/disc_head", "turret/J1_"))
    ]
    probes = 0

    def check(tool, parts):
        nonlocal probes
        probes += 1
        box = tool.bounding_box()
        for name, part in parts:
            other = part.bounding_box()
            if any(
                box[i + 3] <= other[i] + 1e-5 or other[i + 3] <= box[i] + 1e-5 for i in range(3)
            ):
                continue
            volume = (tool ^ part).volume()
            if volume > 0.02:
                raise ValueError(
                    f"assembly path blocked at probe {probes} by {name} ({volume:.3f} mm³)"
                )

    # Drive the straps vertically from the top before lowering the rotor.
    deck = [(k, s) for k, s in shapes if k == "base/01_deck"]
    for x, y in BOLTS:
        check(Manifold.cylinder(80, 3.5, 3.5, 72).translate([x, y, WASHER_SEAT + 0.01]), deck)
    straps = [(k, s) for k, s in shapes if k == "base/03_yaw_strap"]
    for y in (-16.6, 16.6):
        for x in HOLD:
            check(
                Manifold.cylinder(65, 2.9, 2.9, 64).translate([x, y, STRAP_SEAT + 0.01]),
                deck + straps,
            )
    rotor = dict(shapes)["turret/04_turntable"]
    ring = dict(shapes)["base/02_ring"]
    for z in np.arange(22, -1, -1):
        check(rotor.translate([0, 0, z]), deck)
    for z in np.arange(70, -1, -1):
        check(ring.translate([0, 0, z]), deck + [("rotor", rotor)])
    # Drop a full-length driver down the empty tower to each low J1 head.
    for x, y in ((0, -7), (0, 7), (-7, 0), (7, 0)):
        check(
            Manifold.cylinder(106, 2.2, 2.2, 64).translate([x, y, 67.51]),
            [("rotor", rotor), ("ring", ring)],
        )
    # Keeper screws must pass the entire sleeve, not just its round foot.
    # An 80 mm shaft keeps a 24 mm handle clear of the empty tower and fixed finger.
    handle = Manifold.cylinder(110, 12, 12, 72)

    for p in POST:
        x, y = (p @ [BOLT_R, 0, 0, 1])[:2]
        check(
            Manifold.cylinder(92, 2.86, 2.86, 64).translate((x, y, KEEP_SEAT + 0.01)),
            [("rotor", rotor), ("ring", ring)],
        )
        check(handle.translate((x, y, KEEP_SEAT + 80)), [("rotor", rotor), ("ring", ring)])
    cradle = dict(shapes)["hand/36_cradle"]
    for y, z in POSTS:
        check(
            handle.rotate((0, 90, 0)).translate((MID_END + 3.5 + 80, y, z)),
            [("cradle", cradle)],
        )
    # Insert the electronics cover from behind, before installing its pair of through screws.
    stack = [(n, g) for n, g in stack if n != "base/pod_screw"]
    for z in np.arange(84, -1, -1):
        check(skirt.translate([-z, 0, 0]), stack)
    # Check each optional controller screw can be installed after seating the lid.
    for y in (-30, 30):
        tool = Manifold.cylinder(68, 3.0, 3.0, 64).rotate((0, -90, 0))
        check(tool.translate((REAR + 2.5 - POD_SEAT - 0.01, y, POD_Z)), stack + [("lid", skirt)])
    # Pass a 3.1 mm driver into each yoke hole before fastening the
    # wrist cheeks. Test the hook/rear tie bolt paths in claw_check.
    for y, z in ((0, -7), (0, 7), (-7, 0), (7, 0)):
        driver = (
            Manifold.cylinder(52, 1.55, 1.55, 48).rotate([0, 90, 0]).translate([-28, ECC + y, z])
        )
        check(driver, [("yoke", dict(shapes)["wrist/11_yoke"])])
    return probes


if __name__ == "__main__":
    print(inspect(), "assembly probes passed")
