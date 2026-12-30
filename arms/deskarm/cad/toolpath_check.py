"""Re-slice every distributed Kobra X project. No printer connection or retained G-code.

Inspect actual extrusion paths, including those that a mesh-only island test
misses. Distances use the slicer's declared bead widths, not printer tolerances.
"""

import hashlib
import json
import math
import re
import shutil
from collections import Counter, defaultdict
from itertools import combinations
from pathlib import Path
from tempfile import TemporaryDirectory
from zipfile import ZipFile

import numpy as np
import trimesh

from deskarm.geometry import ROOT
from scripts.kobra_projects import run
from scripts.slice_estimates import KOBRA, material_for, summarize

from .plates import ALTERNATES, LAYOUTS, place
from .project_check import check_projects
from .verify import solid

# Print-facing counterbore diameter, roof height on the 0.2 mm grid,
# required screw OD and largest head OD. The hook's 2.05 mm rounds to 2.0.
M2 = (4.60, 2.2, 2, 3.8)
M3 = (6.45, 2.6, 3, 5.7)
SEATS = {
    **{f"06_upper_{side}": [(4.60, 6.4, 2, 3.8), (6.45, 6.8, 3, 5.7)] for side in "LR"},
    **{f"07_forearm_{side}": [M2, M3] for side in "LR"},
    "08_wrist": [(4.60, 6.4, 2, 3.8)],
    "37_hook": [(5.20, 2.0, 2, 3.8)],
}
COORD = re.compile(r"([XYE])(-?[.0-9]+)")


def holes(name, diameter):
    """Locate the holes in the print-oriented STL, independent of servo CAD coordinates."""
    loops = solid(f"print/stl/{name}.stl").slice(0.7).to_polygons()
    return [
        (p.max(0) + p.min(0)) / 2
        for p in loops
        if np.allclose(np.ptp(p, axis=0), diameter, atol=0.02)
    ]


def check_seats(name, xy, tracks):
    # Project each bore centre onto the closest point of each extrusion
    # segment. Include long lines whose two endpoints both miss the hole.
    if name not in SEATS and name != "12_roll_cup":
        return 0
    paths = np.asarray(tracks)
    z, width, support, bridge = paths[:, :4].T
    delta = paths[:, 6:8] - paths[:, 4:6]
    length2 = (delta * delta).sum(1)

    def clearance(centre):
        a = paths[:, 4:6] - (centre + xy)
        t = np.clip(-(a * delta).sum(1) / length2, 0, 1)
        return a, np.linalg.norm(a + t[:, None] * delta, axis=1) - width / 2

    if name == "12_roll_cup":
        centres = holes(name, 2.62)
        if len(centres) != 4 or not np.any(z == 7.6):
            raise ValueError("Missing roll cup pilot holes")
        for centre in centres:
            _, distance = clearance(centre)
            if np.min(distance[z <= 7.6]) < 1.20:
                raise ValueError(f"Obstructed M3 pilot at {centre}")
        return 0
    count = 0
    for diameter, roof, screw, head in SEATS[name]:
        centres = holes(name, diameter)
        if len(centres) != (1 if screw == 3 else 4):
            raise ValueError(f"Unexpected {name} recesses at {diameter:g} mm")
        for centre in centres:
            a, distance = clearance(centre)
            if np.any((support > 0) & (distance < diameter / 2)):
                raise ValueError(f"{name} support in screw pocket {centre}")
            if np.min(distance[z <= roof]) < head / 2 + 0.1:
                raise ValueError(f"{name} head obstruction {centre}")
            if np.min(distance[z > roof]) < screw / 2 + 0.075:
                raise ValueError(f"{name} shank obstruction {centre}")
            spans = (bridge > 0) & np.isclose(z, roof + 0.2) & (distance < head / 2)
            # Both sides of the first layer above the head must carry plastic.
            normal = np.linalg.norm(delta[spans], axis=1)
            directions = delta[spans] / normal[:, None]
            if len(directions) < 2:
                raise ValueError(f"{name} missing bridge at {centre}")
            dx, dy = directions[np.argmax(normal)]
            side = a[spans, 0] * dy - a[spans, 1] * dx
            if side.min() >= -screw / 2 or side.max() <= screw / 2:
                raise ValueError(f"{name} bridge on only one side of {centre}")
            count += 1
    return count


def inspect(gcode, items, meshes, *, packing=False):
    """Check all model layers and the bed envelope, including support paths."""
    labels = {}
    envelopes = defaultdict(lambda: [260.0, 260.0, 0.0, 0.0])
    layers = defaultdict(set)
    near = defaultdict(list)
    key = None
    typ = ""
    z = x = y = 0.0
    width = 0.5
    # A transition is the XY travel between two distinct object instances.
    # Sum the path after any wipe. A split wipe can retract in several G1s.
    previous = None
    travel = pulled = 0.0
    jumps, depths = [], []
    margin = 260.0
    cutoff = {n: max(v[1] for v in dims) + 0.6 for n, dims in SEATS.items()}
    cutoff["12_roll_cup"] = 7.6
    for line in gcode.open():
        if line.startswith("EXCLUDE_OBJECT_DEFINE"):
            uid, coord = line.split()[1:3]
            centre = np.array([float(v) for v in coord[7:].split(",")])
            matches = [
                (name, (cx, cy))
                for name, cx, cy in items
                if abs(centre[0] - cx) + abs(centre[1] - cy) < 0.05
            ]
            if len(matches) != 1:
                raise ValueError(f"Unexpected object at {centre}")
            labels[uid[5:]] = matches[0]
        elif line.startswith("EXCLUDE_OBJECT_START"):
            key = line.split()[1][5:]
        elif line.startswith("EXCLUDE_OBJECT_END"):
            key = None
        elif line.startswith(";TYPE:"):
            typ = line[6:].strip()
        elif line.startswith(";Z:"):
            z = float(line[3:])
        elif line.startswith(";WIDTH:"):
            width = float(line[7:])
        elif z and line.startswith(("G2 ", "G3 ")):
            raise ValueError("Unexpected arc command. Check the arc-fitting preset.")
        elif (
            z and line.startswith(("G0 ", "G1 ")) and (" X" in line or " Y" in line or " E" in line)
        ):
            a, b = x, y
            coords = {k: float(v) for k, v in COORD.findall(line.split(";")[0])}
            x, y = coords.get("X", a), coords.get("Y", b)
            e = coords.get("E", 0)
            if e < 0:
                pulled -= e
                continue
            if x == a and y == b:
                continue
            if e == 0:
                travel += math.hypot(x - a, y - b)
                continue
            if key and previous and key != previous:
                jumps.append(travel)
                depths.append(pulled)
            previous, travel, pulled = key, 0.0, 0.0
            if not key:
                continue
            margin = min(margin, min(x, y, a, b, 260 - x, 260 - y, 260 - a, 260 - b) - width / 2)
            if packing:
                # Include the bead width on model, bridge and support paths.
                # Disjoint axis-aligned boxes are stricter than disjoint hulls.
                bounds = envelopes[key]
                r = width * 0.5
                bounds[0] = min(bounds[0], min(a, x) - r)
                bounds[1] = min(bounds[1], min(b, y) - r)
                bounds[2] = max(bounds[2], max(a, x) + r)
                bounds[3] = max(bounds[3], max(b, y) + r)
            name, _ = labels[key]
            support = typ.startswith("Support")
            if support and name not in ("00g_tip_fit", "36_cradle", "37_hook"):
                raise ValueError(f"Trapped support in {name}")
            if not support:
                layers[key].add(z)
            if z <= cutoff.get(name, 0):
                near[key].append((z, width, support, typ == "Bridge", a, b, x, y))
    if Counter(labels.values()) != Counter((n, (x, y)) for n, x, y in items) or margin < 2:
        raise ValueError(f"Check layout or bed edge clearance ({margin:.2f} mm)")
    extra = {}
    if packing:
        if margin < 7.5:
            raise ValueError(f"Extrusion too close to bed edge ({margin:.2f} mm)")
        minimum = None
        if set(envelopes) != set(labels):
            raise ValueError("Missing deposition envelope")
        for key, other in combinations(envelopes, 2):
            left, bottom, right, top = envelopes[key]
            x0, y0, x1, y1 = envelopes[other]
            gap = max(left - x1, bottom - y1, x0 - right, y0 - top)
            if gap < 4.0 - 1e-6:
                raise ValueError(("Insufficient extrusion gap", key, other, gap))
            minimum = gap if minimum is None else min(minimum, gap)
        extra["deposition_gap_mm"] = round(minimum, 2) if minimum is not None else None
    checked = 0
    counts = defaultdict(list)
    for uid, (name, xy) in labels.items():
        zs = sorted(layers[uid])
        if (
            not zs
            or abs(zs[-1] - meshes[name].extents[2]) > 0.105
            or not np.allclose(zs, np.arange(1, len(zs) + 1) * 0.2, atol=0.001)
        ):
            raise ValueError(f"{uid} has a missing or unexpected layer")
        counts[name].append(len(zs))
        checked += check_seats(name, xy, near[uid])
    return dict(
        **extra,
        objects=len(labels),
        model_layers=sum(map(len, layers.values())),
        layers_per_object=dict(sorted(counts.items())),
        transitions=dict(
            count=len(jumps),
            travel_mm=round(sum(jumps), 2),
            long_over_100mm=sum(j > 100 for j in jumps),
            longest_mm=round(max(jumps, default=0), 2),
            min_retraction_mm=round(min(depths), 3) if depths else None,
            max_retraction_mm=round(max(depths), 3) if depths else None,
            unretracted=sum(d < 0.01 for d in depths),
        ),
        edge_clearance_mm=round(margin, 2),
        bridged_seats=checked,
        clear_pilots=4 * sum(n == "12_roll_cup" for n, _, _ in items),
    )


def audit():
    check_projects(ROOT)
    ref = json.loads((ROOT / "sim/slice.json").read_text())
    meshes = {f.stem: trimesh.load_mesh(f) for f in (ROOT / "print/stl").glob("*.stl")}
    results = {}
    for project in sorted((ROOT / "print/Kobra-X").rglob("*.3mf")):
        name = project.stem
        items = place(LAYOUTS[name], meshes)
        with ZipFile(project) as archive:
            cfg = json.loads(archive.read("Metadata/project_settings.config"))
        if (
            cfg["printer_settings_id"] != KOBRA
            or cfg["nozzle_diameter"] != ["0.4"]
            or cfg["filament_type"] != [material_for(name).split()[0]]
        ):
            raise ValueError(f"Wrong machine, nozzle or material on {name}")
        with TemporaryDirectory(prefix="talon-audit-") as tmp:
            folder = Path(tmp)
            shutil.copyfile(project, folder / project.name)
            run(folder, ["--slice", "0", project.name])
            gcode = folder / "plate_1.gcode"
            info, masses = summarize(gcode, items, float(cfg["filament_density"][0]))
            row = inspect(gcode, items, meshes)
            if any(abs(weight - ref["grams_per_part"][k]) > 0.1 for k, weight in masses.items()):
                raise ValueError(f"Check object masses on {name}")
            expected = ref["plates"][name]
            for metric in ("grams", "support_g"):
                if abs(expected.get(metric, 0) - info.get(metric, 0)) > 0.05:
                    raise ValueError(f"{name} changed {metric}")
            with gcode.open() as f:
                slicer = (
                    next(line for line in f if line.startswith("; generated by "))
                    .removeprefix("; generated by ")
                    .split(" on ")[0]
                )
            row.update(
                sha256=hashlib.sha256(project.read_bytes()).hexdigest(), slicer=slicer, **info
            )
            results[name] = row
            print(name, row["objects"], "parts,", row["bridged_seats"], "bridged seats", flush=True)
    main = [v for k, v in results.items() if k not in ALTERNATES]
    if set(results) != set(LAYOUTS) or sum(r["bridged_seats"] for r in main) != 32:
        raise ValueError("Incomplete set of projects or screw seats")
    (ROOT / "sim/print-check.json").write_text(json.dumps(results, indent=2) + "\n")


if __name__ == "__main__":
    audit()
