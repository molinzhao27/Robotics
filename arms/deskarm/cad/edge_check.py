"""Test the two-stud clamp as assembled and during installation.

Use exported meshes for the fixed parts, free pad and both riser modes.
The two wheels are also checked against a full circular sweep, so a scallop
cannot mask interference during adjustment. This is a geometry check only.
"""

from itertools import combinations

import numpy as np
from manifold3d import Manifold

from .edge import (
    ADJUSTERS,
    EDGE,
    JAW,
    MAXIMUM,
    MINIMUM,
    MOVING,
    POSTS,
    RIM_BEVEL,
    RISE,
    SCREW_X,
    SWITCH,
    THICK,
    WASHER,
    WHEEL_H,
    WHEEL_R,
)
from .verify import Check

RETRACTION = 1.2


def check_stack():
    parts = Check()
    fixed, slider, wheels, lift = [], [], [], []
    for shape, info in zip(parts.shapes, parts.info):
        if info["body"] != "base":
            continue
        name = info["name"]
        group = (
            slider
            if name in MOVING
            else wheels
            if name in ADJUSTERS
            else lift
            if name == "34_riser"
            else fixed
        )
        group.append((name, shape))
    assert {n for n, _ in slider} == MOVING and len(slider) == 10
    assert {n for n, _ in wheels} == ADJUSTERS and len(wheels) == 6 and len(lift) == 1
    assert abs(dict(fixed)["39_upper_liner"].bounding_box()[2]) < 0.005
    assert THICK < SWITCH
    count, setups = 0, 0
    margins = {k: np.inf for k in ("tail", "wheel", "nuts", "head")}

    def inspect(a, b):
        nonlocal count
        n, body = a
        m, other = b
        count += 1
        p, q = body.bounding_box(), other.bounding_box()
        if any(p[i + 3] < q[i] + 1e-5 or q[i + 3] < p[i] + 1e-5 for i in range(3)):
            return
        volume = (body ^ other).volume()
        if volume > 0.02:
            raise ValueError(f"{t:g} mm desk, overlap {n} / {m} = {volume:.3f} cubic mm")

    def raised(group, delta):
        return [(n, s.translate([0, 0, delta])) for n, s in group]

    # Both solid nuts and their washer faces are measured from the export.
    pad = dict(slider)["33_pad"].bounding_box()
    stub = dict(slider)["pad_stud"].bounding_box()
    locked = dict(slider)["pad_nut"].bounding_box()
    assert abs(stub[2] + THICK + 28.9) < 0.005
    assert abs(pad[2] - locked[5] - WASHER) < 0.005
    margins["head"] = pad[5] - stub[5]
    assert margins["head"] >= 0.64
    # The nut and washer support the wheel above the fixed jaw. Sweep
    # the turned profile, including the lower bevel. Test the rim at the
    # edge of the screw bore tolerance, with a little extra hex play.
    rim = Manifold.cylinder(RIM_BEVEL, WHEEL_R - RIM_BEVEL, WHEEL_R, 160)
    rim += Manifold.cylinder(WHEEL_H - RIM_BEVEL, WHEEL_R, WHEEL_R, 160).translate(
        [0, 0, RIM_BEVEL]
    )
    rim -= Manifold.cylinder(5, 2.925, 2.925, 80)
    rim -= Manifold.cylinder(2, 4, 4, 80).translate([0, 0, 2.6])
    jaw = dict(fixed)["32_saddle"]
    wheel = dict(wheels)["35_wheel"]
    centre = (
        np.asarray(wheel.bounding_box()[:2])
        + np.ptp(np.array(wheel.bounding_box()).reshape(2, 3), axis=0)[:2] / 2
    )
    # Sample the actual wheel STL before using a circular envelope.
    for z in (0.05, 0.5, 1.0, 1.5, 3.0):
        loops = wheel.slice(JAW + RISE + WASHER + z).to_polygons()
        radius = max(np.linalg.norm(v - centre, axis=1).max() for v in loops)
        nominal = WHEEL_R - max(0, RIM_BEVEL - z)
        assert abs(radius - nominal) < 0.03, (radius, nominal)
    offset_gap = min(rim.translate([SCREW_X - 0.7, y, JAW + 0.45]).min_gap(jaw, 1.0) for y in POSTS)
    assert offset_gap > 0.25, offset_gap
    for t in np.arange(MINIMUM, MAXIMUM + 0.01, 0.5):
        # Validate both options right at the crossover as well.
        for use_lift in [True, False] if t == SWITCH else [t < SWITCH]:
            setups += 1
            base = JAW + (RISE if use_lift else 0)
            support = fixed + (lift if use_lift else [])
            hardware = raised(wheels, 0 if use_lift else -RISE)
            jack = dict(hardware)["jack_nut"].bounding_box()
            assert abs(jack[2] - base - WASHER) < 0.005
            assert abs(dict(hardware)["jack_washer"].bounding_box()[2] - base) < 0.005
            desk = ("desk", Manifold.cube([600, 300, t]).translate([EDGE, -150, -t]))
            envelope = []
            for y in POSTS:
                envelope.append(("wheel sweep", rim.translate([SCREW_X, y, base + WASHER])))
            for n in support + hardware:
                inspect(n, desk)
            for a, b in combinations(hardware, 2):
                inspect(a, b)
            for a in hardware + envelope:
                for b in support:
                    inspect(a, b)
            for play in (0, RETRACTION):
                group = raised(slider, THICK - t - play)
                for item in group:
                    inspect(item, desk)
                    for obstacle in support + hardware + envelope:
                        inspect(item, obstacle)
                bottom = dict(group)["40_lower_liner"].bounding_box()
                assert abs(bottom[5] + t + play) < 0.005
                stud = dict(group)["pad_stud"].bounding_box()
                nut = dict(group)["pad_nut"].bounding_box()
                # Tail past the washer, positive gap between nuts, no hard tip
                # below the jaw. Measure the worst over both installation states.
                margins["tail"] = min(margins["tail"], base - stud[2])
                margins["nuts"] = min(margins["nuts"], nut[2] - jack[5])
                margins["wheel"] = min(
                    margins["wheel"], bottom[2] - dict(hardware)["35_wheel"].bounding_box()[5]
                )
                assert stud[2] > JAW - 20 + 1
            if t in (MINIMUM, SWITCH, MAXIMUM):
                # Assemble before fitting to the desk. Lower the free pad with
                # both threaded studs into the prepared guide holes from above.
                for dz in np.linspace(THICK - t - RETRACTION, base - stub[2] + 5.5, 32):
                    for a in raised(slider, dz):
                        for b in support + hardware + envelope:
                            inspect(a, b)
    assert setups == 42
    assert margins["tail"] >= 1.29 and margins["nuts"] >= 0.99 and margins["wheel"] >= 0.49, margins
    print(
        f"{count} pair checks in {setups} configurations, {MINIMUM:g} to {MAXIMUM:g} mm, {RETRACTION:g} mm insertion gap."
    )
    print("Minimum clearances in mm", {k: round(float(v), 3) for k, v in margins.items()})
    print(f"Worst rim to jaw gap with 0.7 mm shift and 0.45 mm washer: {offset_gap:.3f} mm.")
    return count, margins


if __name__ == "__main__":
    check_stack()
