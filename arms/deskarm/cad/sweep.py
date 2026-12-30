"""Check the static rear cable exit and circular turning clearances on actual meshes."""

import numpy as np
from manifold3d import Manifold

from .common import rot
from .verify import Check


def yaw_clearance():
    assembly = Check()
    items = dict(zip(assembly.names, assembly.shapes))
    plate = items["base/01_deck"]
    ring = items["base/02_ring"]
    rotor = items["turret/04_turntable"]
    lid = items["base/30_bus_lid"]
    saddle = items["base/32_saddle"]
    # Two separate 7 mm straight route checks. Their paths end short of the
    # plugs. Bend radius, flexible loop and strain relief must be checked by hand.
    ports = []
    for y in (-4, 4):
        tool = Manifold.cylinder(45, 3.5, 3.5, 72).rotate([0, 90, 0]).translate([-63, y, 19.6])
        ports += [s.min_gap(tool, 4.0) for s in (plate, ring, lid, saddle)]
    # A separate rectangular plug gauge passes through the bare pedestal
    # before the controller is fitted. Check the real plug with its strain relief.
    plug = Manifold.cube([40, 11, 7]).translate([-61, -5.5, 16.0])
    plug_gap = min(plate.min_gap(plug, 4.0), saddle.min_gap(plug, 4.0))
    # Exclude the intended z=64 running faces. Probe radial clearance along
    # the actual cylindrical wall, and the axial and radial gaps at the lip.
    radial = Manifold.cylinder(6.4, 30.8, 30.8, 192).translate([0, 0, 64.2])
    wall = plate.trim_by_plane([0, 0, 1], 64.10).min_gap(radial, 4.0)
    shoulder = rotor.trim_by_plane([0, 0, 1], 71.01)
    skirt = np.inf
    foot = np.inf
    rub = 0
    for a in range(-82, 83):
        move = rot("z", a)[:3]
        disk = rotor.transform(move)
        skirt = min(skirt, ring.min_gap(disk, 3.0))
        foot = min(foot, ring.min_gap(shoulder.transform(move), 5.0))
        if (plate ^ disk).volume() > 0.02:
            rub += 1
    if rub:
        raise ValueError(f"rotor intersects deck at {rub} samples")
    return dict(exit=min(ports), plug=plug_gap, to_towers=wall, keeper=skirt, foot=foot)


if __name__ == "__main__":
    values = yaw_clearance()
    print("J1 minimum gaps (mm)", {k: round(x, 3) for k, x in values.items()})
    if min(values.values()) < 0.35:
        raise SystemExit(1)
