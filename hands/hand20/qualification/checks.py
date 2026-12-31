"""Independent checks on the exported meshes. Run python checks.py [exports]."""

import json
import sys
from pathlib import Path

import numpy as np
import trimesh
from shapely import LineString, Polygon

HAND20 = Path(__file__).resolve().parents[1]
if str(HAND20) not in sys.path:
    sys.path.insert(0, str(HAND20))

from qualification import oem  # noqa: E402
from qualification.build import read, require  # noqa: E402


def slices(path, z=0.71):
    mesh = trimesh.load_mesh(path, process=True)
    loops = mesh.section([0, 0, 1], [0, 0, z]).discrete
    return sorted((Polygon(ring[:, :2]) for ring in loops), key=lambda p: -p.area)


def holes(loops, expected):
    require(len(loops) == len(expected) + 1, "Missing or merged contour")
    for x, y, diameter in expected:
        target = np.array([x, y])
        matches = [
            ring
            for ring in loops[1:]
            if np.linalg.norm(np.array(ring.centroid.coords[0]) - target) < 0.01
        ]
        require(len(matches) == 1, f"Missing hole at {x} {y}")
        points = np.array(matches[0].exterior.coords)
        error = np.abs(np.linalg.norm(points - target, axis=1) - diameter / 2)
        require(error.max() < 0.01, f"Diameter mismatch at {x} {y}")


def check(out):
    report = read(out / "report.json")
    p = report["profile"]
    cols = (10.5, 19.25, 28, 36.75, 45.5)
    ladder = slices(out / "01_ladder.stl")
    holes(
        ladder,
        [
            (x, y, d + i / 10)
            for i, x in enumerate(cols)
            for y, d in [(8.5, 3), (14.5, 2), (20.5, 1.6), (26.5, 1)]
        ],
    )
    line = LineString([(0, 38), (50, 38)])
    stock = ladder[0].intersection(line)
    voids = line.difference(stock)
    require(len(voids.geoms) == 5, "Expected five open edge slots")
    for slot, x, gap in zip(voids.geoms, cols, [0.6, 0.8, 1.0, 1.5, 2.0]):
        require(
            abs(slot.centroid.x - x) < 0.01 and abs(slot.length - gap) < 0.01, f"Wrong slot at {x}"
        )
    pivot = 2 + p["pivot_diametral_clearance_mm"]
    seat = [(17, 17, pivot), (67, 17, p["diameter_mm"] + p["seat_diametral_clearance_mm"])]
    if (pcd := p["stator_witness_pcd_mm"]) is not None:
        a = pcd / (2 * np.sqrt(2))
        seat += [(67 + x, 17 + y, p["stator_witness_hole_mm"]) for x in (-a, a) for y in (-a, a)]
    holes(slices(out / "04_seat.stl"), seat)
    holes(slices(out / "05_arm.stl"), [(6, 6, pivot), (56, 6, 2)])
    holes(slices(out / "02_front.stl"), [(0, 0, 7 + p["peg_diametral_clearance_mm"])])
    holes(slices(out / "03_rear.stl"), [(0, 0, 3)])
    print(
        f"STL section z=0.71 passed, 5 slots and {24 + len(seat)} bores. "
        "Self-consistency only, no print or toolpath measurements."
    )
    match = oem.profile(p)
    saved = out / "compatibility.json"
    require(saved.exists(), "Missing compatibility.json, rebuild this kit")
    require(
        all(read(saved)[k] == v for k, v in json.loads(json.dumps(match)).items()),
        "compatibility.json does not belong to this profile",
    )
    print(oem.text(match))


if __name__ == "__main__":
    check(Path(sys.argv[1]) if len(sys.argv) > 1 else Path(__file__).parent / "exports")
