"""Measure gauge meshes in the drive frame. Nothing here imports the gauge builder.

DRAWING was transcribed separately from J01506-00000 V1.0. STEP_ONLY has no callout
on that drawing. Values are mm, +X output, +Z the output station without a hole.
"""

import numpy as np
import trimesh
from shapely import LineString, Point, Polygon, box, union_all

DRAWING = {
    "barrel": 16.0,
    "ear_circle": 19.2,
    "ear_from_plus_z_deg": (-45, 45, 135, 225),
    "output_circle": 10.2,
    "output_from_plus_z_deg": (-60, 60, 120, 180, 240),
    "output_face": 13.4,
    "overall": 19.1,
    "projection": 0.1,
    "shoulder_to_ear": 7.2,
    "ear_thickness": 1.5,
    "max_thread_depth": 2.2,
}
STEP_ONLY = {"tip_radius": 1.3726, "tip_centre": 6.6274, "blend": 1.5, "recess": (3.8, 0.6)}
TOL = 0.02


def section(mesh, x):
    """Solid region at drive X as (Y, Z) polygons, holes kept."""
    cut = mesh.section([1, 0, 0], [x, 0, 0])
    if cut is None:
        return Polygon()
    region = Polygon()
    for ring in sorted((Polygon(p[:, 1:]) for p in cut.discrete), key=lambda p: -p.area):
        region = region.symmetric_difference(ring)
    return region


def rings(region):
    parts = getattr(region, "geoms", [region])
    found = []
    for part in parts:
        for ring in part.interiors:
            p = Polygon(ring)
            r = np.hypot(*(np.array(ring.coords)[:-1] - [p.centroid.x, p.centroid.y]).T)
            found.append((p.centroid.x, p.centroid.y, 2 * r.max(), 2 * r.min()))
    return found


def stations(diameter, from_z):
    a = np.radians(from_z)
    return np.c_[np.sin(a), np.cos(a)] * diameter / 2


def outline():
    """Ear band rebuilt with offset operations, a different route from the CAD arcs."""
    c, r, b = STEP_ONLY["tip_centre"], STEP_ONLY["tip_radius"], STEP_ONLY["blend"]
    barrel = Point(0, 0).buffer(8, 512)
    lugs = [Point(i * c, j * c).buffer(r, 512) for i in (-1, 1) for j in (-1, 1)]
    webs = [LineString([(0, 0), (i * c, j * c)]) for i in (-1, 1) for j in (-1, 1)]
    body = union_all([barrel, *lugs, *webs]).buffer(0)
    return body.buffer(b, 512).buffer(-b, 512)


def match_holes(found, expected, diameter, label):
    errors = []
    if len(found) != len(expected):
        errors.append(f"{label}: {len(found)} holes, expected {len(expected)}")
    for y, z in expected:
        near = [h for h in found if np.hypot(h[0] - y, h[1] - z) < TOL]
        if not near:
            errors.append(f"{label}: no hole at Y {y:.3f} Z {z:.3f}")
        elif max(abs(near[0][2] - diameter), abs(near[0][3] - diameter)) > TOL:
            errors.append(f"{label}: hole diameter {near[0][2]:.3f}, expected {diameter}")
    return errors


def round_section(region, diameter, label):
    if region.is_empty:
        return [f"{label}: missing"]
    r = np.hypot(*np.array(region.geoms[0].exterior.coords if hasattr(region, "geoms") else region.exterior.coords).T)
    if abs(2 * r.max() - diameter) > TOL or abs(2 * r.min() - diameter) > TOL:
        return [f"{label}: diameter {2 * r.min():.3f} to {2 * r.max():.3f}, expected {diameter}"]
    return []


def form_errors(mesh, ear_hole, output_hole):
    """Every disagreement between a drive-frame mesh and the published outline."""
    d, errors = DRAWING, []
    front = d["overall"] / 2
    shoulder = front - d["projection"]
    near = shoulder - d["shoulder_to_ear"]
    far = near - d["ear_thickness"]
    lo, hi = mesh.bounds[:, 0]
    if abs(lo + front) > TOL or abs(hi - front) > TOL:
        errors.append(f"length: X {lo:.3f} to {hi:.3f}, expected ±{front}")
    for x in (-front + 1, far - 0.03, near + 0.03, shoulder - 0.03):
        errors += round_section(section(mesh, x), d["barrel"], f"barrel at X {x:.2f}")
    errors += round_section(section(mesh, shoulder + 0.05), d["output_face"], "output face")
    ear_points = stations(d["ear_circle"], d["ear_from_plus_z_deg"])
    out_points = stations(d["output_circle"], d["output_from_plus_z_deg"])
    for x in (far + 0.03, (near + far) / 2, near - 0.03):
        cut = section(mesh, x)
        if cut.is_empty:
            errors.append(f"ears at X {x:.2f}: missing")
            continue
        solid = union_all([Polygon(p.exterior) for p in getattr(cut, "geoms", [cut])])
        gap = solid.symmetric_difference(outline()).area
        if gap > 0.15:
            errors.append(f"ears at X {x:.2f}: outline differs by {gap:.2f} mm2")
        outer = [h for h in rings(cut) if np.hypot(h[0], h[1]) > 8]
        errors += match_holes(outer, ear_points, ear_hole, f"ears at X {x:.2f}")
    bottom = front - d["max_thread_depth"]
    recess, depth = STEP_ONLY["recess"]
    for x in (front - 0.03, front - depth + 0.03):
        found = rings(section(mesh, x))
        errors += match_holes(
            [h for h in found if np.hypot(h[0], h[1]) < 0.5], [(0, 0)], recess, f"recess at X {x:.2f}"
        )
    for x in (front - 0.03, bottom + 0.03):
        found = [h for h in rings(section(mesh, x)) if np.hypot(h[0], h[1]) > 0.5]
        errors += match_holes(found, out_points, output_hole, f"output at X {x:.2f}")
    below = section(mesh, bottom - 0.03)
    if any(not below.contains(Point(p)) for p in out_points):
        errors.append(f"output holes pass the {d['max_thread_depth']} depth stop")
    return errors


def place(path, matrix):
    mesh = trimesh.load_mesh(path, process=True)
    if not mesh.is_volume:
        raise ValueError(f"{path} is not a closed solid")
    return mesh.apply_transform(np.array(matrix))


def cup_errors(mesh, barrel_bore, land_bore, slot):
    errors = []
    window = box(0, -slot / 2, 30, slot / 2)
    for x, d in ((4.0, barrel_bore), (9.4, barrel_bore), (9.7, 14.2), (10.7, land_bore), (12.5, land_bore)):
        want = Point(0, 0).buffer(10, 512).difference(Point(0, 0).buffer(d / 2, 512)).difference(window)
        gap = section(mesh, x).symmetric_difference(want).area
        if gap > 0.25:
            errors.append(f"G2 at X {x}: section differs by {gap:.2f} mm2")
    return errors
