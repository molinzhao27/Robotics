"""Neutral little-finger service path, using the released A2 meshes. Lengths in mm.

Diagnostic only. Opening is a prescribed displacement, not a material law. The
motion proofs, dimensional checks and manufacturing holds remain independent.
Run python -m tools.working_finish.fit EXPORT OUT_JSON from the hand20 root.
"""
from __future__ import annotations

import argparse
from hashlib import sha256
from pathlib import Path

import fcl
import manifold3d as mf
import numpy as np
import trimesh
from OCP.BRepExtrema import BRepExtrema_DistShapeShape

from handcad.core import place
from slim import links, mechanical_digits as md
from slim.tipshape import LONG_L3
from . import core, cup, motion, step_text

PAD, TIP, ROOT = cup.RELIEVED, cup.CORE, cup.LINK + "_link"
SCREWS = tuple(f"{TIP}_screw_{i}" for i in (1, 2))
STROKE, OPENING, LIMIT = 22., .08, 2.
Y = np.array([0., 1., 0.])


def require(ok, message):
    if not ok:
        raise core.FinishError(message)


def box_distance(a, b):
    return float(np.linalg.norm(np.maximum(0., np.maximum(a[0] - b[1], b[0] - a[1]))))


def bounds(vertices):
    return np.stack((vertices.min(axis=0), vertices.max(axis=0)))


def model(mesh):
    m = fcl.BVHModel()
    m.beginModel(len(mesh.faces), len(mesh.vertices))
    m.addSubModel(np.ascontiguousarray(mesh.vertices, dtype=np.float64), np.ascontiguousarray(mesh.faces, dtype=np.int32))
    m.endModel()
    return fcl.CollisionObject(m)


def solid(mesh):
    v, f = np.array(mesh.vertices, np.float32), np.array(mesh.faces, np.uint32)
    s = mf.Manifold(mf.Mesh(v, f))
    require(s.status() == mf.Error.NoError and s.volume() > 0., "invalid solid in intersection test")
    return s


def scene(export: Path):
    """Read all 416 meshes. Keep vertices only inside a generous work region about the local tip."""
    manifest = core.read(export / "manifest.json")
    finish = core.read(export / "finish.json")
    require(manifest["variant"] == core.VARIANT and manifest["pose"] == "neutral" and
            finish["manifest_sha256"] == core.sha(export / "manifest.json") and
            finish["provenance"]["stock_416_manifest_sha256"] == core.STOCK_SHA256,
            "wrong A2 manifest or parent")
    rows = core._rows(manifest)
    require(len(rows) == len(manifest["parts"]) == 416, "incomplete hand")
    back = np.linalg.inv(np.array(rows[PAD]["world_from_stl"]))
    area = np.array([[-12., 2., -12.], [12., 51., 49.]])
    meshes = {}
    for name, row in rows.items():
        raw = (export / row["stl"]).read_bytes()
        require(sha256(raw).hexdigest() == row["stl_sha256"], f"{name}: mesh differs from manifest")
        t = back @ np.array(row["world_from_stl"])
        points = motion.tris(raw).reshape(-1, 3) @ t[:3, :3].T + t[:3, 3]
        if box_distance(area, bounds(points)) < LIMIT:
            v, f = np.unique(points, axis=0, return_inverse=True)
            meshes[name] = trimesh.Trimesh(v, f.reshape(-1, 3), process=False)
    require(all(k in meshes for k in (PAD, TIP, ROOT, *SCREWS)), "local work region missed a tip component")
    return finish, meshes, area


def sweep(mesh, neighbors, region, *, offset=None, finish=None):
    """Continuous rigid translation or linear vertex motion, in either direction.

    Distance to any static shape is 1-Lipschitz in maximum point displacement.
    Every triangle moves at most its fastest vertex. Cover the stroke by closed
    intervals, each certified with the worst case displacement from its midpoint.
    Distances above LIMIT are clipped, a lower bound also for omitted AABBs.
    """
    v = np.asarray(mesh.vertices)
    if finish is None:
        obj, delta = model(mesh), np.asarray(offset)
        speed = float(np.linalg.norm(delta))
    else:
        delta = np.asarray(finish.vertices) - v
        speed = float(np.linalg.norm(delta, axis=1).max())
    envelope = bounds(np.vstack((v, v + delta)))
    require(np.all(envelope[0] >= region[0]) and np.all(envelope[1] <= region[1]), "probe outside work region")
    near = [(k, m.bounds, model(m)) for k, m in neighbors.items() if box_distance(envelope, m.bounds) < LIMIT]
    minimum, calls, best = (LIMIT, None, None), 0, LIMIT

    def sample(t):
        nonlocal calls, minimum
        calls += 1
        if finish is None:
            cur, box = obj, mesh.bounds + t * delta
            cur.setTransform(fcl.Transform(np.eye(3), np.array(t * delta)))
        else:
            x = v + t * delta
            cur, box = model(trimesh.Trimesh(x, mesh.faces, process=False)), bounds(x)
        low, other = LIMIT, None
        for name, bb, ob in near:
            if box_distance(box, bb) < low:
                d = fcl.distance(cur, ob, fcl.DistanceRequest(), fcl.DistanceResult())
                require(np.isfinite(d), "invalid distance")
                if d < low:
                    low, other = max(0., float(d)), name
                    if not low:
                        break
        if low < minimum[0]:
            minimum = (low, other, t)
        return low

    sample(0.)
    if speed:
        sample(1.)
    if not speed:
        best = minimum[0]
    todo = [(0., 1.)] if speed else []
    while todo and minimum[0] > 0.:
        lo, hi = todo.pop()
        mid = (lo + hi) / 2
        lower = sample(mid) - speed * (hi - lo) / 2
        if lower > 1.e-7:
            best = min(best, lower)
        else:
            require(hi - lo >= 2. ** -20, "unresolved narrow interval")
            todo.extend(((lo, mid), (mid, hi)))
    d, name, at = minimum
    return dict(clear=d > 0., closest=name, sampled_min_mm=d, lower_bound_mm=best if d > 0. else 0.,
                at_fraction=at, samples=calls, max_vertex_travel_mm=speed, possible_neighbors=[k for k, _, _ in near])


def min_area_ratio(a, b):
    """Minimum signed area along the original face normal over a linear vertex path.

    Projecting the two moving edge vectors' cross product gives a quadratic
    in path time. Check both endpoints and every interior minimum.
    """
    p, q = a.triangles, b.triangles
    d = q - p
    e = d[:, 1] - d[:, 0]
    f = d[:, 2] - d[:, 0]
    original = a.triangles_cross
    den = np.sum(original ** 2, axis=1)
    require(np.all(den > 0.), "collapsed source triangle")
    end = np.sum(original * b.triangles_cross, axis=1) / den
    c = np.sum(original * np.cross(e, f), axis=1) / den
    linear = end - 1. - c
    inside = (c > 0.) & (linear < 0.) & (-linear < 2. * c)
    low = min(1., float(end.min()))
    if np.any(inside):
        low = min(low, float(np.min(1. - linear[inside] ** 2 / (4. * c[inside]))))
    return low


def flare(pad, opening):
    """Dilation of each transverse section with compensating axial shortening.

    With w a smooth window, axial stretch is 1-beta*w. Both transverse
    stretches equal its inverse square root. The prescribed continuum end
    state preserves volume. Mesh vertices travel linearly to those positions.
    """
    v = np.array(pad.vertices)
    _, p, d, _ = links._tip_sizes(LONG_L3["little"])
    z0, y = .5 * (d - p), v[:, 1]
    a, b, c, end = 8., 12., 13.65, 17.65
    left = np.clip((y - a) / (b - a), 0., 1.)
    right = np.clip((end - y) / (end - c), 0., 1.)
    t = np.minimum(left, right)
    w = t ** 2 * (3. - 2. * t)
    beta = 1. - (1. + opening) ** -2

    def primitive(s):
        return s ** 3 - .5 * s ** 4

    # Integrate the shortening back from the undisturbed nose. A whole
    # planar station moves together, including the long triangles of the lip.
    shortening = beta * ((b-a) * (.5 - primitive(left)) + np.clip(c-y, 0., c-b) + (end-c) * primitive(right))
    scale = (1. - beta * w) ** -.5
    radial = (v[:, [0, 2]] - [0., z0]) * (scale - 1.)[:, None]
    v[:, [0, 2]] += radial
    v[:, 1] += shortening
    m = trimesh.Trimesh(v, pad.faces, process=False)
    projected = min_area_ratio(pad, m)
    require(m.is_volume and projected > 0., "invalid flare")
    stretch = m.edges_unique_length / pad.edges_unique_length
    return m, dict(transverse_expansion=opening, center_z_mm=z0, full_y_mm=[b, c], taper_ends_mm=[a, end],
                   radial_displacement_max_mm=float(np.linalg.norm(radial, axis=1).max()),
                   axial_displacement_max_mm=float(shortening.max()), triangle_count=len(m.faces),
                   min_projected_area_ratio_over_opening=projected,
                   edge_length_ratio=[float(stretch.min()), float(stretch.max())],
                   volume_ratio=float(m.volume / pad.volume), unchanged_tip_y_mm=float(m.bounds[1, 1]))


def pin(x, y, z1, z2, diameter, *, outer=True):
    n = 128
    radius = .5 * diameter / (np.cos(np.pi / n) if outer else 1.)
    return trimesh.creation.cylinder(radius=radius, height=z2-z1, sections=n).apply_translation([x, y, .5*(z1+z2)])


def seat(export: Path):
    """Independent solid witnesses at the closest fit, where mesh error matters most."""
    rows = core._rows(core.read(export / "manifest.json"))
    tip = cup.load(step_text.single((export / "assembly.step").read_bytes(), TIP))
    core._fits_row(tip, rows[TIP])
    tip = place(tip, np.linalg.inv(np.asarray(rows[PAD]["world_from_stl"])))
    pad = cup.load((export / core.PART / f"{PAD}.step").read_bytes())
    calc = BRepExtrema_DistShapeShape()
    calc.SetMultiThread(False)
    calc.LoadS1(pad.wrapped)
    calc.LoadS2(tip.wrapped)
    calc.Perform()
    require(calc.IsDone() and calc.NbSolution() > 0, "solid gap unresolved")
    overlaps = {}
    for y in (0., .7, -.15):
        overlap = cup._common(pad.translate((0., y, 0.)), tip)
        require(not overlap.isNull() and overlap.isValid(), "invalid STEP overlap")
        overlaps[str(y)] = sum(s.Volume(1.e-6) for s in overlap.Solids())
    require(calc.Value() > 0. and overlaps["0.0"] == 0. and min(overlaps["0.7"], overlaps["-0.15"]) > .001,
            f"unexpected solid fit or rigid withdrawal: {overlaps}")
    return dict(occt_distance_mm=calc.Value(), pad_point_mm=list(calc.PointOnShape1(1).Coord()),
                core_point_mm=list(calc.PointOnShape2(1).Coord()), overlap_mm3_by_y_offset_mm=overlaps)


def measure(export: Path, opening=OPENING):
    finish, meshes, area = scene(export)

    def apart(*absent):
        return {n: m for n, m in meshes.items() if n not in absent}

    def stroke(m, obs):
        return sweep(m, obs, area, offset=STROKE * Y)

    def stationary(m, obs):
        return sweep(m, obs, area, offset=np.zeros(3))

    pad, tip = meshes[PAD], meshes[TIP]
    core_path = stroke(tip, apart(TIP, PAD, *SCREWS))
    require(core_path["clear"], f"core slides into the link: {core_path}")
    tool = {}
    for screw in SCREWS:
        m = meshes[screw]
        x, y = m.bounds.mean(axis=0)[:2]
        require(abs(abs(x) - links.TIP_SCREW_X) < .01 and
                abs(y - links._tip_screw_y(LONG_L3["little"])) < .01, "screw off axis")
        z = m.bounds[1, 2]
        good = pin(x, y, z, z + 40., 2.5)
        # A slightly undersized polygon for a definite obstruction at oversize.
        bad = pin(x, y, z, z + 40., 3.1, outer=False)
        shank = pin(x, y, links.TONGUE_Z, links.TONGUE_Z + links.SLIDE + 1.48, 1.6)
        z_axis = np.array([0., 0., 1.])
        free = links.TONGUE_Z - float(m.bounds[0, 2]) + .10

        def back_out(start, end, keep):
            return sweep(m.copy().apply_translation(start * z_axis), keep, area, offset=(end - start) * z_axis)

        # At the seat the screw underside intentionally touches its land. The
        # root tap is drawn as a major-diameter cylinder. Separate that engagement
        # from actual free travel and check the printed core throughout.
        cases = dict(axis_mm=[float(x), float(y)], head_top_z_mm=float(z),
                     withdrawal_z_mm=[.05, free, STROKE],
                     unthreading_except_tap=back_out(.05, free, apart(screw, PAD, ROOT)),
                     free_travel=back_out(free, STROKE, apart(screw, PAD)),
                     driver_2p5=stationary(good, apart(screw, PAD)),
                     driver_2p5_plus_0p20_radial=stationary(pin(x, y, z, z + 40., 2.9), apart(screw, PAD)),
                     driver_3p1=stationary(bad, apart(screw, PAD)),
                     cover_on=stationary(pin(x, y, z, z+40., 2.5, outer=False), apart(screw)),
                     shank_1p6_through_core=stationary(shank, {TIP: tip}),
                     shank_1p6_plus_0p20_radial=stationary(pin(x, y, links.TONGUE_Z,
                                                             links.TONGUE_Z + links.SLIDE + 1.48,
                                                             2., outer=False), {TIP: tip}))
        require(cases["driver_2p5"]["clear"] and cases["shank_1p6_through_core"]["clear"] and
                cases["unthreading_except_tap"]["clear"] and cases["free_travel"]["clear"] and
                not cases["cover_on"]["clear"] and not cases["driver_3p1"]["clear"], f"driver test: {cases}")
        tool[screw] = cases
    rigid = solid(pad)
    nose = solid(tip)
    overlaps = {}
    for offset in (0., .7, -.15):
        overlap = rigid.translate((0., offset, 0.)) ^ nose
        require(overlap.status() == mf.Error.NoError, "boolean failed")
        overlaps[str(offset)] = float(overlap.volume())
    require(overlaps["0.0"] < 1e-6 and min(overlaps["0.7"], overlaps["-0.15"]) > 1.e-3,
            f"unexpected core interference volumes: {overlaps}")
    checks = {"seated": stationary(pad, apart(PAD))}
    require(checks["seated"]["clear"], "cup not clear at seat")
    opened, strain = flare(pad, opening)
    checks["open_at_seat"] = sweep(pad, apart(PAD), area, finish=opened)
    checks["axial_with_opening"] = stroke(opened, apart(PAD))
    checks["close_off_tip"] = sweep(opened.copy().apply_translation(STROKE * Y), apart(PAD), area,
                                    finish=pad.copy().apply_translation(STROKE * Y))
    # Independent, real contact witnesses. The nominal core/link clearance and
    # screw path do not allow both mating parts a full 0.20 mm inward error.
    shoulder = solid(meshes[ROOT])
    against = {}
    for amount in (0., .15, .25):
        overlap = nose.translate((0., -amount, 0.)) ^ shoulder
        require(overlap.status() == mf.Error.NoError, "shoulder boolean failed")
        against[str(amount)] = float(overlap.volume())
    require(against["0.0"] < 1.e-6 and against["0.25"] > 1.e-3, f"shoulder counterexample: {against}")
    return dict(schema="hand20.working_finish.neutral_service.v1", mesh_count=416,
                step_core_and_cup=seat(export),
                program_sha256=core.sha(__file__), manifest_sha256=finish["manifest_sha256"],
                variant=core.VARIANT, pose="neutral", frame=cup.LINK,
                out_axis="+Y", travel_mm=STROKE, driver_axis="+Z", driver_length_mm=40.,
                bead_y_mm=list(md.BEAD), bead_depth_mm=.25, process=md.CUP_PROCESS, local_region_mm=area.tolist(),
                rigid_cup_core_intersection_mm3_by_y_offset_mm=overlaps,
                tip_link_intersection_mm3_by_excess_insertion_mm=against,
                core_without_screws_or_cup=core_path, tool_envelopes=tool, prescribed_opening=strain,
                cup=checks, prescribed_path_clear=all(s["clear"] for s in checks.values()),
                scope=("Independent STEP seat check. Unloaded neutral STL surface distances capped at 2 mm. "
                       "Linear vertex interpolation, "
                       "then axial travel, then relaxation. Bounds are for these triangles only. "
                       "No tolerance reserve, material or stress solution, threading, driver engagement, "
                       "friction, fatigue, retention or physical approval. No change to motion permissions."))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("export", type=Path)
    parser.add_argument("out", type=Path)
    parser.add_argument("--opening", type=float, default=OPENING, help="fractional transverse expansion at the bead")
    args = parser.parse_args()
    require(0. <= args.opening <= .2, "invalid opening coefficient")
    result = measure(args.export, args.opening)
    core._dump(args.out, result)
    print("Prescribed cup path clear", result["prescribed_path_clear"])
    for key, row in result["cup"].items():
        print(key, row["closest"], row["sampled_min_mm"], row["at_fraction"], row["samples"])
    return 0 if result["prescribed_path_clear"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
