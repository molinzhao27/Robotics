"""Scan all twenty machined arms for their most stressed gross neutral section.

sections.csv cuts four middle arms at one plane, Y = 7 mm. This walks each arm
from there towards the next seat or print. It applies the same separate 2 N tip
increments and uses linear beam bending on the actual cut, unsymmetric if needed.
No holes' stress concentration, shear, twist, contact, gravity or strength margin.
Run with python -m engineering.loads.arm_scan --out DIR.
"""
import argparse
import csv
from pathlib import Path

import numpy as np

from handcad import skeleton as sk

START, STEP, LOAD = 7., .5, 2.


def bending(xy, moment, axial, area, inertia):
    """Peak |stress| for sigma = N/A + b x + c z about the centroid (N, mm, MPa).

    A stress on face normal Y gives Mx = -int(z sigma) and Mz = int(x sigma).
    `inertia` holds int(x^2), int(z^2) and int(x z).
    """
    xx, zz, xz = inertia
    b, c = np.linalg.solve([[xx, xz], [xz, zz]], [moment[2], -moment[0]])
    return float(np.abs(axial/area + xy @ [b, c]).max())


def properties(cut):
    from OCP.BRepGProp import BRepGProp
    from OCP.GProp import GProp_GProps

    props = GProp_GProps()
    BRepGProp.SurfaceProperties_s(cut.wrapped, props)
    m = props.MatrixOfInertia()
    # The cut is planar in Y. Izz = int(x^2), Ixx = int(z^2), Ixz = -int(x z).
    centre = np.array(cut.Center().toTuple())
    points = np.array([v.toTuple() for v in cut.tessellate(.05, .2)[0]])
    return props.Mass(), centre, (m.Value(3, 3), m.Value(1, 1), -m.Value(1, 3)), points[:, [0, 2]] - centre[[0, 2]]


def scan(parts):
    import cadquery as cq
    from handcad.core import place

    named = {p.name: p for p in parts}
    frames = sk.frames()
    chains = {d: [j for j in sk.joints() if j.digit == d] for d in sk.DIGITS}
    for digit, chain in chains.items():
        distal = frames[chain[-1].child][:3, :3]
        for j, target in zip(chain, [*chain[1:], None]):
            found = [n for n in (f"{j.name}_yoke", f"{j.name}_arm") if n in named]
            if len(found) != 1 or named[found[0]].process != "machine":
                raise ValueError(f"Expected one machined arm on {j.name}, got {found}")
            local = np.linalg.inv(sk.drive_frame(j.name))
            tip = (local @ [*sk.tips()[digit], 1])[:3]
            shape = place(named[found[0]].shape, local)
            stop = shape.BoundingBox().ymax - .1
            if target and found[0].endswith("_yoke"):
                stop = min(stop, (local @ sk.drive_frame(target.name))[1, 3] - 11.3)
            for y in np.arange(START, max(stop, START) + 1e-9, STEP):
                plane = cq.Face.makePlane(90., 90., (0, y, 0), (0, 1, 0))
                cut = shape.intersect(plane)
                if cut.Area() < 1e-6:
                    continue
                area, centre, inertia, points = properties(cut)
                for case, direction in (("tip", distal[:, 2]), ("side", distal[:, 0])):
                    f = LOAD * local[:3, :3] @ direction
                    moment = np.cross(tip - centre, f)
                    yield dict(joint=j.name, part=found[0], case=case, y_mm=float(y), area_mm2=area,
                               pieces=len(cut.Faces()), Mx_Nmm=moment[0], twist_Nmm=moment[1],
                               Mz_Nmm=moment[2], bending_MPa=bending(points, moment, f[1], area, inertia))


def main():
    from handcad import fingers, thumb

    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--out", type=Path, default=Path(__file__).resolve().parent)
    args = cli.parse_args()
    rows = list(scan([*fingers.build(), *thumb.build()]))
    args.out.mkdir(parents=True, exist_ok=True)
    with (args.out / "arm_scan.csv").open("w", newline="") as f:
        writer = csv.DictWriter(f, rows[0], lineterminator="\n")
        writer.writeheader()
        writer.writerows({k: round(v, 5) if isinstance(v, float) else v for k, v in r.items()} for r in rows)
    for j in sk.JOINTS:
        for case in ("tip", "side"):
            r = max((r for r in rows if r["joint"] == j and r["case"] == case), key=lambda r: r["bending_MPa"])
            print(f"{r['part']:24} {case:4} y={r['y_mm']:5.1f} area={r['area_mm2']:6.2f} pieces={r['pieces']} {r['bending_MPa']:7.2f} MPa")


if __name__ == "__main__":
    main()
