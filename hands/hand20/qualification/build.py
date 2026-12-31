"""HAND20 dry fit kit. Python 3.12, CadQuery 2.8, Shapely 2, Trimesh 4+."""

from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

import cadquery as cq
import numpy as np
import shapely as sh
import trimesh

HERE = Path(__file__).resolve().parent
HAND20 = HERE.parent
if str(HAND20) not in sys.path:
    sys.path.insert(0, str(HAND20))

from qualification import oem  # noqa: E402
PLATE = 4
PIVOT = (17, 17)
SEAT = (67, 17)
RADIUS = 50
ROWS = (3.0, 2.0, 1.6, 1.0)
GAPS = (0.6, 0.8, 1.0, 1.5, 2.0)
COLS = (10.5, 19.25, 28, 36.75, 45.5)
PEG = 7
PEG_LENGTH = 4


def require(condition, message):
    if not condition:
        raise ValueError(message)


def read(path):
    return json.loads(Path(path).read_text())


def bounded(value, lo, hi, name):
    require(
        type(value) in (int, float) and lo <= value <= hi,
        f"{name} must be a number in [{lo}, {hi}] mm",
    )


def dimensions(p):
    d, length = p["diameter_mm"], p["length_mm"]
    near, far = p["ear_band_from_output_mm"]
    w, h = p["ear_box_mm"]
    seat = p["seat_diametral_clearance_mm"]
    peg = p["peg_diametral_clearance_mm"]
    pivot = p["pivot_diametral_clearance_mm"]
    pcd, hole = p["stator_witness_pcd_mm"], p["stator_witness_hole_mm"]
    for number, low, high, key in [
        (d, 13, 21, "barrel"),
        (length, 13, 34, "length"),
        (w, 12, 23, "ear width"),
        (h, 12, 23, "ear height"),
        (near, 3, 18, "near station"),
        (far, 6, 23, "far station"),
        (seat, 0.1, 1.2, "seat clearance"),
        (peg, 0.1, 1.0, "peg clearance"),
        (pivot, 0.1, 0.8, "pivot clearance"),
        (hole, 1.6, 2.4, "witness"),
        (p["rear_keepout_mm"], 0, 30, "rear reserve"),
    ]:
        bounded(number, low, high, key)
    require(
        far - near >= 0.96 and length - far >= PLATE + 1,
        "Allow >=0.96 ear thickness and >=5 rear barrel for retrieval",
    )
    bore = d + seat
    sweep = math.hypot(w, h)
    require(sweep - bore >= 2, "Too little ear overhang for this seat")
    web = None
    if pcd is not None:
        bounded(pcd, 15, 26, "stator witness PCD")
        web = (pcd - bore - hole) / 2
        require(
            web >= 0.4 - 1e-8,
            "Witness web below 0.4 mm. Set stator_witness_pcd_mm to null "
            "to omit the pattern, or supply confirmed dimensions.",
        )
    u = p["uncertainty_mm"]
    require(
        set(u)
        == {"diameter", "length", "ear_box_each_span", "each_band_station", "seat_print_diameter"},
        "Keep all five uncertainty fields, use null for unknown",
    )
    for k, v in u.items():
        if v is not None:
            bounded(v, 0, 10, k)

    def interval(nominal, *fields):
        # Add independent absolute bounds, including both ends of a difference.
        if any(u[field] is None for field in fields):
            return None
        delta = sum(u[field] for field in fields)
        return [round(nominal - delta, 6), round(nominal + delta, 6)]

    stack = length + p["rear_keepout_mm"]
    gap = interval(seat, "diameter", "seat_print_diameter")
    box_err = u["ear_box_each_span"]
    worst_sweep = None if box_err is None else math.hypot(w + box_err, h + box_err)
    return {
        "bore": bore,
        "front": far,
        "rear": length - far,
        "band": far - near,
        "ear_sweep": sweep,
        "peg_bore": PEG + peg,
        "pivot": 2 + pivot,
        "protrusion": length - far - PLATE,
        "rear_stack": stack,
        "rear_stack_interval": interval(stack, "length"),
        "band_interval": interval(far - near, "each_band_station", "each_band_station"),
        "rear_interval": interval(length - far, "length", "each_band_station"),
        "ear_sweep_max": worst_sweep,
        "witness_web": web,
        "seat_diametral_gap_interval": gap,
    }


def slab(x, y, h, radius=0):
    wp = cq.Workplane().box(x, y, h, centered=(False, False, False))
    return (wp.edges("|Z").fillet(radius) if radius else wp).val()


def cylinder(x, y, diameter, height, z=0):
    return cq.Solid.makeCylinder(diameter / 2, height, (x, y, z))


def drill(x, y, diameter, depth=PLATE):
    return cylinder(x, y, diameter, depth + 2, -1)


def lettering(x, y, label):
    """Recessed 0.64 mm strokes, union in 2D to keep the kit font independent."""
    segments = [
        (0, 1.5, 1.8, 1.5),
        (1.8, 0, 1.8, 1.5),
        (1.8, -1.5, 1.8, 0),
        (0, -1.5, 1.8, -1.5),
        (0, -1.5, 0, 0),
        (0, 0, 0, 1.5),
        (0, 0, 1.8, 0),
    ]
    codes = [
        "012345",
        "12",
        "01643",
        "01623",
        "5612",
        "05623",
        "054326",
        "012",
        "0123456",
        "012356",
    ]
    strokes = []
    for char in label:
        if char == ".":
            strokes.append(sh.box(x - 0.45, y - 1.82, x + 0.35, y - 1.02))
            x += 1.5
            continue
        for i in codes[int(char)]:
            a, b, c, d = segments[int(i)]
            strokes.append(sh.box(x + a - 0.32, y + b - 0.32, x + c + 0.32, y + d + 0.32))
        x += 3.2
    for polygon in sh.get_parts(sh.union_all(strokes)):

        def wire(ring):
            return cq.Wire.makePolygon(
                [(a, b, PLATE - 0.48) for a, b in ring.coords[:-1]], close=True
            )

        yield cq.Solid.extrudeLinear(
            wire(polygon.exterior), [wire(r) for r in polygon.interiors], (0, 0, 1)
        )


def ladder():
    # Back edge slots, engraved slot widths, four hole rows, column increments.
    plus = slab(3.8, 0.7, 1).translate((2.4, 2.65, PLATE - 0.48))
    cuts = [plus.fuse(slab(0.7, 3.8, 1).translate((3.95, 1.1, PLATE - 0.48))).clean()]
    for i, (x, gap) in enumerate(zip(COLS, GAPS)):
        cuts.extend(lettering(x - 2.35, 3, f".{i}"))
        cuts.extend(lettering(x - 3.25, 32, f"{gap:.1f}"))
        cuts.append(slab(gap, 7, 6).translate((x - gap / 2, 35, -1)))
    for j, nominal in enumerate(ROWS):
        y = 8.5 + j * 6
        cuts.extend(lettering(1.4, y, f"{nominal:.1f}"))
        cuts.extend(drill(x, y, nominal + i / 10) for i, x in enumerate(COLS))
    return slab(50, 41, PLATE, 2).cut(*cuts).clean()


def mark(diameter):
    value = round(diameter, 2)
    require(
        abs(value - diameter) < 1e-7, "Engraved seat and pivot diameters need 0.01 mm increments"
    )
    return f"{value:.2f}" if abs(value - round(value, 1)) > 1e-7 else f"{value:.1f}"


def fixture(p, dims):
    holes = [drill(*PIVOT, dims["pivot"]), drill(*SEAT, dims["bore"])]
    if (pcd := p["stator_witness_pcd_mm"]) is not None:
        offset = pcd / math.sqrt(8)
        holes.extend(
            drill(SEAT[0] + i * offset, SEAT[1] + j * offset, p["stator_witness_hole_mm"])
            for i in (-1, 1)
            for j in (-1, 1)
        )
    # Two transverse lines bound the clamp land.
    grooves = [slab(0.8, 34, 1).translate((x - 0.4, 0, PLATE - 0.48)) for x in (32, 52)]
    grooves.extend(lettering(12, 7.5, mark(dims["pivot"])))
    grooves.extend(lettering(60, 3.2, mark(dims["bore"])))
    return slab(84, 34, PLATE, 4).cut(*holes, *grooves).clean()


def parts(p, dims):
    w, h = p["ear_box_mm"]
    d = p["diameter_mm"]
    # Print with the ear band down. Entire OD continues to the projection plane.
    ear = slab(w, h, dims["band"]).translate((-w / 2, -h / 2, 0))
    front = cylinder(0, 0, d, dims["front"]).fuse(ear).clean()
    front = front.cut(drill(0, 0, dims["peg_bore"], dims["front"]))
    rear = cylinder(0, 0, d, dims["rear"]).fuse(cylinder(0, 0, PEG, PEG_LENGTH, dims["rear"]))
    rear = rear.cut(drill(0, 0, 3, dims["rear"] + PEG_LENGTH))
    arm = slab(62, 12, PLATE, 5).cut(
        drill(6, 6, dims["pivot"]),
        drill(6 + RADIUS, 6, 2),
        *lettering(10, 6, mark(dims["pivot"])),
        *lettering(28, 6, str(RADIUS)),
    )
    return {
        "01_ladder": ladder(),
        "02_front": front,
        "03_rear": rear,
        "04_seat": fixture(p, dims),
        "05_arm": arm,
    }


def check_fits(solids, dims):
    plate = solids["04_seat"]
    front = solids["02_front"].translate((*SEAT, PLATE))
    back = solids["03_rear"].translate((*SEAT, PLATE - dims["rear"]))
    arm = solids["05_arm"].translate((PIVOT[0] - 6, PIVOT[1] - 6, PLATE))
    pin = cylinder(*PIVOT, 2, 12)
    for a, b in [(plate, front), (plate, back), (front, back), (plate, pin), (pin, arm)]:
        require(a.intersect(b).Volume() < 1e-6, "CAD interference at dry fit")
    require(
        front.distance(plate) < 1e-6 and front.distance(back) < 1e-6, "Dummy shoulder did not seat"
    )
    for angle in (135, 180, 225):
        pivoted = arm.rotate((*PIVOT, 0), (*PIVOT, 1), angle)
        require(
            pivoted.intersect(plate).Volume() < 1e-6 and pivoted.BoundingBox().xmax < 32,
            "Arm crosses clamp or plate",
        )
    return {
        "seated_dummy": "touching shoulders, no solid interference",
        "pin_mm": [2, 12],
        "unloaded_arm_angles_deg_from_positive_x": [135, 180, 225],
        "pin_and_arm": "no interference with plate, pin or clamp land in checked poses",
    }


def export(name, solid, out, bed):
    require(solid.isValid() and len(solid.Solids()) == 1, f"Invalid solid {name}")
    path = out / f"{name}.step"
    solid.exportStep(str(path))
    # OCCT pads continuation lines. Keep the checked-in ASCII export diff-clean.
    path.write_text("".join(line.rstrip() + "\n" for line in path.read_text().splitlines()))
    step = cq.importers.importStep(str(path)).val()
    vol = solid.Volume()
    require(
        step.isValid() and len(step.Solids()) == 1 and abs(step.Volume() - vol) < 1e-4,
        f"STEP round-trip failed {name}",
    )
    path = out / f"{name}.stl"
    solid.exportStl(str(path), tolerance=0.01, angularTolerance=0.12, relative=False)
    mesh = trimesh.load_mesh(path, process=True)
    require(
        mesh.is_volume
        and mesh.is_winding_consistent
        and mesh.body_count == 1
        and mesh.is_watertight
        and np.all(mesh.area_faces > 1e-10),
        f"Mesh defect {name}",
    )
    error = abs(mesh.volume / vol - 1)
    require(error < 0.002, f"Excess volume loss {name}")
    down = mesh.face_normals[:, 2] < -0.01
    floor = mesh.triangles[:, :, 2].max(axis=1) < 1e-5
    require(
        abs(mesh.bounds[0, 2]) < 1e-5 and not (down & ~floor).any(),
        f"Overhang or wrong Z datum {name}",
    )
    require(np.all(mesh.extents + [6, 6, 0] <= bed), f"Bed overflow {name}")
    return {
        "name": name,
        "stl": path.name,
        "step": path.with_suffix(".step").name,
        "size_mm": mesh.extents.round(4).tolist(),
        "volume_mm3": round(vol, 3),
        "triangles": len(mesh.faces),
        "bed_contact_mm2": round(float(mesh.area_faces[floor].sum()), 2),
        "mesh_volume_error_pct": round(float(100 * error), 5),
        "step_roundtrip": True,
        "single_valid_solid": True,
        "watertight_oriented_single_mesh": True,
        "downward_faces_above_bed": 0,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--profile", type=Path, default=HERE / "profile.json")
    parser.add_argument("--out", type=Path, default=HERE / "exports")
    parser.add_argument("--actuator", type=Path, help="Read reference OD, length and ear stations")
    parser.add_argument(
        "--sensitivity",
        action="store_true",
        help="Use the invented sensitivity barrel from --actuator, omit witnesses",
    )
    parser.add_argument("--printer", type=Path, help="Read Kobra X bed dimensions")
    parser.add_argument(
        "--non-oem", metavar="REASON", help="Build a profile that disagrees with the J1506 drawing"
    )
    args = parser.parse_args()
    if args.sensitivity and not args.actuator:
        parser.error("--sensitivity requires --actuator")
    p = read(args.profile)
    if args.actuator:
        a = read(args.actuator)
        for key in ("diameter_mm", "length_mm", "ear_band_from_output_mm"):
            p[key] = a[key]
        p["basis"] = a["status"]
        if args.sensitivity:
            cases = [
                item for item in a["alternative_sizes_mm"] if "sensitivity" in item["basis"].lower()
            ]
            require(len(cases) == 1, "Expected one explicitly marked sensitivity case")
            case = cases[0]
            p.update(
                diameter_mm=case["diameter"],
                length_mm=case["length"],
                basis=case["basis"],
                stator_witness_pcd_mm=None,
            )
    dims = dimensions(p)
    match = oem.profile(p)
    reason = args.non_oem or (p["basis"] if args.sensitivity else None)
    if match["mismatched"] and not reason:
        parser.exit(2, f"{oem.text(match)}. Nothing written. Use --non-oem REASON if intended.\n")
    match["non_oem_reason"] = reason if match["mismatched"] else None
    bed = read(args.printer)["volume_mm"]["nominal"] if args.printer else [260] * 3
    solids = parts(p, dims)
    report = {
        "units": "mm",
        "cadquery": cq.__version__,
        "trimesh": trimesh.__version__,
        "bed_mm": bed,
        "profile": p,
        "derived_mm": {k: round(v, 6) if isinstance(v, float) else v for k, v in dims.items()},
        "checks": check_fits(solids, dims),
    }
    args.out.mkdir(parents=True, exist_ok=True)
    report["parts"] = [export(name, s, args.out, bed) for name, s in solids.items()]
    (args.out / "report.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
    (args.out / "compatibility.json").write_text(json.dumps(match, indent=2) + "\n")
    print(f"{len(solids)} parts are self-consistent in {args.out}. They were checked against each other only.")
    print(oem.text(match))


if __name__ == "__main__":
    main()
