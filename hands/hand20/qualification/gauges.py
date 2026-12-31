"""Unpowered J1506 gauges. Run python gauges.py --out gauges

G1 repeats the published outside form, hole pattern and clocking. G2 centres a
Ø13.2 adapter and arm root on the fixed Ø16 barrel while screws are started.
Masters use the drive frame in oem.json. Prints are cut, eased and laid flat.
"""

import argparse
import copy
import hashlib
import json
import math
import re
import sys
from pathlib import Path

import cadquery as cq
import numpy as np
import trimesh

HAND20 = Path(__file__).resolve().parents[1]
if str(HAND20) not in sys.path:
    sys.path.insert(0, str(HAND20))

from qualification.build import require  # noqa: E402
from qualification.oem import HERE, OEM  # noqa: E402

BACK, FRONT, SHOULDER = -9.55, 9.55, 9.45
EAR = (0.75, 2.25)
RESERVE = (-12.7, -9.55)  # HAND20 wiring space, not part of the drive
FORM = {
    "barrel": 16.0,
    "ear_shift": 0.0,
    "ear_pcd": 19.2,
    "ear_angles": OEM["geometry"]["ear_angles_deg"],
    "ear_square": False,
    "output_od": 13.4,
    "output_pcd": 10.2,
    "output_angles": OEM["geometry"]["output_angles_deg"],
    "depth": 2.2,
    "projection": True,
}
# Diameters. A 0.4 nozzle needs the smaller ear hole to keep one 0.42 line outside it.
HOLES = {
    "master": {"ear": 1.25, "output": 1.60},
    "print": {"ear": 1.40, "output": 1.80},
}
CUP = {"barrel_bore": 16.05, "land_bore": 13.25, "slot": 11.6}
TRIAL = {"barrel_bore": 16.20, "land_bore": 13.40, "slot": 11.6}
CUP_X = (2.75, 9.95, 12.55)  # open rim, start of land, arm end
LAYERS = (0.10, 0.16)
FIRST = 0.20


def rod(x0, x1, diameter, y=0.0, z=0.0):
    return cq.Solid.makeCylinder(diameter / 2, x1 - x0, (x0, y, z), (1, 0, 0))


def taper(x0, x1, d0, d1):
    return cq.Solid.makeCone(d0 / 2, d1 / 2, x1 - x0, (x0, 0, 0), (1, 0, 0))


def circle(pcd, angles):
    return [
        (pcd / 2 * math.cos(math.radians(a)), pcd / 2 * math.sin(math.radians(a))) for a in angles
    ]


def ears(f):
    """Four tip arcs blended into the barrel by R1.5 fillets, as in the vendor STEP."""
    x0, x1 = (x + f["ear_shift"] for x in EAR)
    if f["ear_square"]:
        return cq.Workplane("YZ", origin=(x0, 0, 0)).rect(16, 16).extrude(x1 - x0).val()
    g = OEM["geometry"]
    c, r, blend = g["ear_tip_centre"], g["ear_tip_radius"], g["ear_fillet_radius"]
    fy, fz = g["ear_fillet_centre"]
    q = np.array([fy, fz])
    t = q * 8 / math.hypot(fy, fz)  # tangent to the Ø16 barrel
    u = (q * r + np.array([c, c]) * blend) / (r + blend)
    chord = (t + u) / 2 - q
    m = q + chord * blend / math.hypot(*chord)
    tip = c + r / math.sqrt(2)
    lug = (
        cq.Workplane("YZ", origin=(x0, 0, 0))
        .lineTo(*t)
        .threePointArc(tuple(m), tuple(u))
        .threePointArc((tip, tip), tuple(u[::-1]))
        .threePointArc(tuple(m[::-1]), tuple(t[::-1]))
        .close()
        .extrude(x1 - x0)
        .val()
    )
    return lug.fuse(*[lug.rotate((0, 0, 0), (1, 0, 0), 90 * i) for i in (1, 2, 3)])


def form(holes, f=FORM):
    """One solid, output +X. Holes are plain gauge bores without threads."""
    end = FRONT if f["projection"] else SHOULDER
    # Rear edge break, a little steeper than 45° so it prints without support.
    body = rod(BACK + 0.6, SHOULDER, f["barrel"]).fuse(taper(BACK, BACK + 0.6, f["barrel"] - 1, f["barrel"]))
    body = body.fuse(ears(f))
    if f["projection"]:
        body = body.fuse(rod(SHOULDER - 1, FRONT, f["output_od"]))
    d, depth = OEM["geometry"]["centre_recess"]
    cuts = [rod(FRONT - depth, FRONT + 1, d)]
    cuts += [
        rod(end - f["depth"], end + 1, holes["output"], *p)
        for p in circle(f["output_pcd"], f["output_angles"])
    ]
    cuts += [
        rod(EAR[0] + f["ear_shift"] - 1, EAR[1] + f["ear_shift"] + 0.4, holes["ear"], *p)
        for p in circle(f["ear_pcd"], f["ear_angles"])
    ]
    return body.cut(*cuts).clean().Solids()[0]


def split(f=FORM):
    """Break the form at the ear seating face so neither half needs support."""
    whole, seat = form(HOLES["print"], f), EAR[0]
    front = whole.intersect(cq.Solid.makeBox(20, 40, 40, (seat, -20, -20)))
    socket = rod(seat - 1, seat + 3.2, 7.4).fuse(taper(seat + 3.2, seat + 6.7, 7.4, 1.0))
    peg = cq.Workplane(obj=rod(seat - 1, seat + 3, 7)).faces(">X").edges().chamfer(0.4).val()
    rear = whole.intersect(cq.Solid.makeBox(20, 40, 40, (seat - 20, -20, -20))).fuse(peg)
    return front.cut(socket).clean().Solids()[0], rear.clean().Solids()[0]


def cup(c):
    """Bottoms on the fixed rim. The step keeps clear of the turning Ø13.4 face."""
    rim, land, end = CUP_X
    half = c["slot"] / 2
    cuts = [
        rod(rim - 1, SHOULDER, c["barrel_bore"]),
        taper(rim, rim + 0.4, c["barrel_bore"] + 0.8, c["barrel_bore"]),
        rod(SHOULDER - 1, land, 14.2),
        taper(land, land + (14.2 - c["land_bore"]) / 2, 14.2, c["land_bore"]),
        rod(land, end + 1, c["land_bore"]),
        cq.Solid.makeBox(20, 20, c["slot"], (0, 0, -half)),
    ]
    return rod(rim, end, 20).cut(*cuts).clean().Solids()[0]


def lay(shape, up):
    """Rotate only, so handed patterns stay handed. Return the bed to drive matrix."""
    solid = shape.rotate((0, 0, 0), (0, 1, 0), -90 if up else 90)
    drop = solid.BoundingBox().zmin
    solid = solid.translate((0, 0, -drop))
    if up:  # bed (x, y, z) = drive (-Z, Y, X)
        m = [[0, 0, 1, drop], [0, 1, 0, 0], [-1, 0, 0, 0], [0, 0, 0, 1]]
    else:  # bed (x, y, z) = drive (Z, Y, -X)
        m = [[0, 0, -1, -drop], [0, 1, 0, 0], [1, 0, 0, 0], [0, 0, 0, 1]]
    return solid, [[round(v, 6) + 0.0 for v in row] for row in m]


def printed(z, layer):
    """Top of the last layer whose middle lies below z."""
    if z <= FIRST / 2:
        return 0.0
    n = math.ceil((z - FIRST - layer / 2) / layer - 1e-6)
    return round(FIRST + layer * max(n, 0), 3)


def export(name, solid, out, matrix):
    require(solid.isValid() and len(solid.Solids()) == 1, f"Invalid solid {name}")
    step, stl = out / f"{name}.step", out / f"{name}.stl"
    solid.exportStep(str(step))
    text = "".join(line.rstrip() + "\n" for line in step.read_text().splitlines())
    # A fixed header keeps rebuilds comparable and free of local details.
    text = re.sub(r"FILE_NAME\(.*?\);", f"FILE_NAME('{name}','',(''),(''),'','','');", text, count=1, flags=re.S)
    step.write_text(text)
    back = cq.importers.importStep(str(step)).val()
    volume = solid.Volume()
    require(
        back.isValid() and len(back.Solids()) == 1 and abs(back.Volume() - volume) < 1e-3,
        f"STEP round trip failed {name}",
    )
    solid.exportStl(str(stl), tolerance=0.005, angularTolerance=0.1, relative=False)
    mesh = trimesh.load_mesh(stl, process=True)
    require(mesh.is_volume and mesh.body_count == 1, f"Mesh defect {name}")
    require(abs(mesh.volume / volume - 1) < 0.003, f"Mesh volume {name}")
    row = {
        "name": name,
        "stl": stl.name,
        "step": step.name,
        "stl_sha256": hashlib.sha256(stl.read_bytes()).hexdigest(),
        "volume_mm3": round(volume, 4),
        "size_mm": mesh.extents.round(3).tolist(),
        "printable": matrix is not None,
        "process": "machine" if matrix is None else "print",
        "material": "machinist's choice" if matrix is None else "PETG",
        "color": "#808080",
        "stl_to_drive": matrix or np.eye(4).tolist(),
    }
    if matrix is not None:
        floor = mesh.triangles[:, :, 2].max(axis=1) < 1e-4
        steep = mesh.face_normals[:, 2] < -math.cos(math.radians(43))
        bridge = float(mesh.area_faces[steep & ~floor].sum())
        require(abs(mesh.bounds[0, 2]) < 1e-4 and bridge < 1, f"Overhang {name}")  # Ø1 socket roof
        row["bed_contact_mm2"] = round(float(mesh.area_faces[floor].sum()), 2)
    return row


def shapes():
    front, rear = split()
    return {
        "g1_master": (form(HOLES["master"]), None),
        "g2_master": (cup(CUP), None),
        "g1_front": lay(front, True),
        "g1_rear": lay(rear, True),
        "g1_reserve": lay(rod(*RESERVE, 12.9), True),
        "g2_trial": lay(cup(TRIAL), False),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=HERE / "gauges")
    parser.add_argument("--barrel-bore", type=float, default=TRIAL["barrel_bore"], help="G2 trial bore")
    parser.add_argument("--land-bore", type=float, default=TRIAL["land_bore"], help="G2 trial land")
    args = parser.parse_args()
    require(
        15.8 <= args.barrel_bore <= 16.6 and 13.0 <= args.land_bore <= 13.8,
        "Trial bores outside 15.8 to 16.6 and 13.0 to 13.8",
    )
    trial = TRIAL | {"barrel_bore": args.barrel_bore, "land_bore": args.land_bore}
    parts = shapes() | {"g2_trial": lay(cup(trial), False)}
    args.out.mkdir(parents=True, exist_ok=True)
    rows = [export(n, s, args.out, m) for n, (s, m) in parts.items()]
    stations = {
        "ear_front_1.50": 1.5,
        "output_floor_6.60": 6.6,
        "housing_shoulder_8.70": 8.7,
        "output_face_8.80": 8.8,
        "rear_joint_10.30": 10.3,
        "reserve_3.15": 3.15,
    }
    data = {
        "schema": "hand20.export.v1",
        "module": "qualification",
        "variant": "gauges",
        "units": "mm",
        "pose": "neutral",
        "diagnostic": False,
        "errors": [],
        "reference": OEM["part"],
        "form_mm": copy.deepcopy(FORM),
        "holes_mm": HOLES,
        "cup_mm": {"master": CUP, "trial": trial},
        "height_on_layers_mm": {
            f"{t:.2f}": {k: printed(z, t) for k, z in stations.items()} for t in LAYERS
        },
        "physical_test": False,
        "hardware_fit": "unverified",
        "parts": rows,
    }
    (args.out / "manifest.json").write_text(json.dumps(data, indent=2) + "\n")
    print(f"{len(rows)} gauge solids exported to {args.out}. Published nominals only, hardware fit unverified")


if __name__ == "__main__":
    main()
