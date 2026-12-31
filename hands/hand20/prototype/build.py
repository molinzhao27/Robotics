"""HAND20 passive bench joint. From hands/hand20 run python prototype/build.py."""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import sys
from dataclasses import asdict, dataclass
from itertools import combinations
from pathlib import Path

import cadquery as cq
import numpy as np
import trimesh

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))

from handcad import mounts, transmission
from handcad.skeleton import CONFIG


@dataclass(frozen=True)
class Fit:
    bore: float = 3.30
    pocket_af: float = 5.80
    cup_id: float = 14.20
    pin_hole: float = 1.90

    def check(self):
        if not (3.05 <= self.bore <= 3.6 and 5.55 <= self.pocket_af <= 6
                and 14 <= self.cup_id <= 14.30 and 1.80 <= self.pin_hole <= 2):
            raise ValueError("Outside design window. Recheck walls and retention first.")


def cyl(a, b, d, y=0., z=0.):
    return cq.Solid.makeCylinder(d / 2, b - a, (a, y, z), (1, 0, 0))


def hexagon(a, b, af):
    return (cq.Workplane("YZ", origin=(a, 0, 0)).polygon(6, 2 * af / math.sqrt(3))
            .extrude(b - a).val())


def tab():
    """Unmodified interface, with a proximal clamping tongue outside the bore."""
    handle = (cq.Workplane("YZ", origin=(-1.75, -21, 0))
              .rect(24, 11).extrude(2.5).edges("|X and <Y").fillet(2).val())
    return mounts.seat().fuse(handle).clean()


def mechanism(f: Fit):
    """Return the fixed and moving subsets in drive coordinates. X points out."""
    f.check()
    i = CONFIG["interface"]
    assert i["arm_x"] == [11.05, 12.65] and i["stator_ear_x"] == [.75, 2.25]
    lugs = (cq.Workplane("YZ", origin=(.75, 0, 0)).rect(16.6, 16.6)
            .extrude(1.5).edges("|X").fillet(1.6).val())
    rear = cyl(-9.55, .75, 16).fuse(lugs).cut(
        cyl(-10, 3, f.bore), cyl(-10, -5.95, 6.4),
        *[cyl(.6, 2.4, f.pin_hole, *p) for p in mounts.EAR_YZ])
    cup = cyl(2.25, 9.45, 16).cut(cyl(2, 10, f.bore), cyl(3.65, 10, f.cup_id))
    rotor = cyl(3.65, 9.55, 13.4).cut(
        cyl(3, 10, f.bore), hexagon(5.25, 10, f.pocket_af),
        *[cyl(3, 10, f.pin_hole, *p) for p in mounts.ROTOR_YZ])
    # Major envelopes. The screw and nut follow the rotor. The thread tip
    # extends into the adapter relief. No axial shim or preload in this model.
    fastener = cyl(-8.95, -5.95, 5.5).fuse(cyl(-5.95, 10.05, 3))
    nut = hexagon(5.25, 9.25, 5.5).cut(cyl(5, 10, 3))
    fixed = {"body": rear, "cup": cup}
    moving = {"rotor": rotor, "adapter": transmission.adapter(),
              "screw": fastener, "locknut": nut}
    for n, p in enumerate(mounts.EAR_YZ):
        fixed[f"ear_pin_{n}"] = cyl(-1.75, 2.25, 1.75, *p)
    for n, p in enumerate(mounts.ROTOR_YZ):
        moving[f"face_pin_{n}"] = cyl(4.65, 12.65, 1.75, *p)
    return fixed, moving


def write_step(shape, path):
    shape.exportStep(str(path))
    # OCCT leaves padding at line ends even outside string literals.
    path.write_bytes(b"\n".join(line.rstrip() for line in path.read_bytes().splitlines()) + b"\n")


def mesh_and_step(folder, name, shape, down):
    """One bed-oriented, positive octant, single-body print in millimetres."""
    rot = {"+x": ((0, 1, 0), 90), "-x": ((0, 1, 0), -90),
           "+y": ((1, 0, 0), -90), "-y": ((1, 0, 0), 90),
           "+z": ((1, 0, 0), 180), "-z": ((1, 0, 0), 0)}
    bed = shape.rotate((0, 0, 0), *rot[down])
    b = bed.BoundingBox()
    bed = bed.translate((-b.xmin, -b.ymin, -b.zmin))
    assert len(bed.Solids()) == 1 and bed.isValid(), name
    step, stl = (folder / f"{name}.{ext}" for ext in ("step", "stl"))
    write_step(bed, step)
    restored = cq.importers.importStep(str(step)).val()
    volume = bed.Volume()
    assert restored.isValid() and len(restored.Solids()) == 1, name
    assert np.isclose(restored.Volume(), volume, rtol=1e-5), name
    bed.exportStl(str(stl), tolerance=.016, angularTolerance=.12, relative=False, parallel=False)
    mesh = trimesh.load_mesh(stl)
    assert mesh.is_volume and mesh.body_count == 1 and np.isclose(
        mesh.volume, volume, rtol=.005), name
    assert np.max(mesh.extents) <= 236 and abs(mesh.bounds[0, 2]) < .002, name
    bed_faces = (mesh.triangles[:, :, 2] < .002).all(axis=1)
    contact = mesh.area_faces[bed_faces].sum()
    assert contact > 5, name
    return dict(name=name, stl=stl.name, step=step.name, material="PETG",
                color="#606060", printable=True, process="print",
                stl_sha256=hashlib.sha256(stl.read_bytes()).hexdigest(),
                volume_mm3=round(volume, 4), down_in_source=down,
                contact_mm2=round(float(contact), 3), size_mm=mesh.extents.round(3).tolist())


def manifest(out, parts, variant):
    out.mkdir(exist_ok=True, parents=True)
    rows = [mesh_and_step(out, name, *pair) for name, pair in parts.items()]
    data = dict(schema="hand20.export.v1", module="prototype", variant=variant, units="mm",
                pose="neutral", diagnostic=False, errors=[], parts=rows, physical_test=False)
    (out / "manifest.json").write_text(json.dumps(data, indent=2) + "\n")


def check_proof(fixed, moving):
    """Exact B-rep intersections, including all intended contact and pin pairs."""
    count = 0
    names = fixed | moving
    for a, b in combinations(names, 2):
        count += 1
        v = names[a].intersect(names[b]).Volume()
        assert v < 1e-6, (a, b, v)
    angles = [0, -5, *range(5, 96, 5)]
    for angle in angles[1:]:
        for a, a_shape in moving.items():
            rotated = a_shape.rotate((0, 0, 0), (-1, 0, 0), angle)
            for b, b_shape in fixed.items():
                count += 1
                v = rotated.intersect(b_shape).Volume()
                assert v < 1e-6, (a, b, angle, v)
    pairs = [("body", "seat"), ("body", "cup"), ("rotor", "cup"), ("rotor", "adapter"),
             ("adapter", "arm"), ("screw", "body"), ("locknut", "rotor")]
    for a, b in pairs:
        assert names[a].distance(names[b]) < 1e-6, (a, b)
    return dict(angles_deg=angles, boolean_pairs=count, interference_limit_mm3=1e-6,
                contacts_verified=pairs, axis="-X", physical_test=False)


def proof(out, fit):
    fixed, moving = mechanism(fit)
    fixed["seat"] = tab()
    # Freeze the original flat V1 pattern as the support-free bench paddle.
    # Later slim arms have an inward return and cannot be printed this way.
    blank = (cq.Workplane(obj=mounts.arm(18.25, 10.)).edges("|X and >Y")
             .fillet(1.55).val())
    tools = []
    for z in (-2.25, 2.25):
        hole = cyl(10.95, 12.75, 2.2, 15.30, z)
        countersink = cq.Solid.makeCone(1., 2.1, 1.1, (11.67, 15.30, z), (1, 0, 0))
        tools.append(hole.fuse(countersink))
    moving["arm"] = blank.cut(*tools).clean().Solids()[0]
    down = {"body": "+x", "cup": "-x", "rotor": "-x", "adapter": "-x",
            "seat": "-x", "arm": "-x"}
    all_parts = fixed | moving
    manifest(out, {n: (all_parts[n], d) for n, d in down.items()}, "passive_joint")
    model = out / "assembled.step"
    write_step(cq.Compound.makeCompound(list(all_parts.values())), model)
    check = cq.importers.importStep(str(model)).val()
    assert check.isValid() and len(check.Solids()) == len(all_parts)
    result = check_proof(fixed, moving) | dict(fit_mm=asdict(fit), solids=len(all_parts))
    (out / "checks.json").write_text(json.dumps(result, indent=2) + "\n")
    print(f"{out}: {len(all_parts)} solids, {result['boolean_pairs']} pair checks")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=HERE / "joint")
    for field, value in asdict(Fit()).items():
        parser.add_argument("--" + field.replace("_", "-"), type=float, default=value)
    args = vars(parser.parse_args())
    output = args.pop("out")
    proof(output, Fit(**args))
