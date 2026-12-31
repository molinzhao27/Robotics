"""Nominal stress on flat cuts through the twenty metal output links.

    python -m slim.loads.sections --manifest output/slim/manifest.json --out slim/loads/results

Cuts are square to drive-local Y, from the edge of the rotor screw heads to the
next seat. Linear beam stress for 2 N at the finished fingertip, in the least
favourable direction and pose. Separate webs count as one rigid section. No
fillet peaks, screw contact, transverse shear or torsion. A screen, not FEA.

Each row is also a load case in the drive frame of its link (mm, N, N mm):
force F at the skin tip, moment M about the centroid of the cut.
"""
from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path

import numpy as np
import trimesh

from slim import profile as P
from slim.loads import ledger
from slim.loads.statics import POSES

PROBE = 2.
START, STEP = 6.5, .25            # screw counterbores end at Y 6.43


def rings(mesh, y):
    """Cut loops as closed (x, z) arrays, outer positive and holes negative."""
    cut = mesh.section(plane_origin=(0, y, 0), plane_normal=(0, 1, 0))
    if cut is None:
        return []
    from shapely import Polygon
    from shapely.ops import unary_union

    loops = sorted((Polygon(np.asarray(d)[:, [0, 2]]) for d in cut.discrete if len(d) > 3), key=lambda p: -p.area)
    solid = Polygon()
    for p in loops:                       # even-odd nesting
        solid = solid.symmetric_difference(p.buffer(0))
    solid = unary_union(solid)
    return [g for g in getattr(solid, 'geoms', [solid]) if g.area > .02]


def properties(polygons):
    """Area, centroid and second moments about it, by Green's theorem."""
    A = Sx = Sz = Ixx = Izz = Ixz = 0.
    for g in polygons:
        for ring, sign in [(g.exterior, 1), *((h, -1) for h in g.interiors)]:
            p = np.asarray(ring.coords)
            x0, z0, x1, z1 = *p[:-1].T, *p[1:].T
            c = x0 * z1 - x1 * z0
            k = sign * np.sign(c.sum())
            A += k * c.sum() / 2
            Sx += k * ((x0 + x1) * c).sum() / 6
            Sz += k * ((z0 + z1) * c).sum() / 6
            Ixx += k * ((x0**2 + x0*x1 + x1**2) * c).sum() / 12
            Izz += k * ((z0**2 + z0*z1 + z1**2) * c).sum() / 12
            Ixz += k * ((x0*z1 + 2*x0*z0 + 2*x1*z1 + x1*z0) * c).sum() / 24
    x, z = Sx / A, Sz / A
    return A, x, z, np.array([[Ixx - A*x*x, Ixz - A*x*z], [Ixz - A*x*z, Izz - A*z*z]])


def stress_per_newton(polygons, y, tip):
    """Area, centroid, largest fibre stress (MPa/N) and the unit force causing it."""
    A, x, z, J = properties(polygons)
    v = np.vstack([np.asarray(g.exterior.coords) for g in polygons]) - (x, z)
    # Bending: integral of s*(x,z) dA equals the lever times the axial and
    # transverse force parts. Solving once per axis keeps it linear in force.
    r = np.asarray(tip) - (x, y, z)
    K = np.array([[-r[1], r[0], 0.], [0., r[2], -r[1]]])    # columns Fx, Fy, Fz
    s = v @ np.linalg.solve(J, K)
    s[:, 1] += 1 / A
    n = np.linalg.norm(s, axis=1)
    return A, np.array([x, y, z]), float(n.max()), s[n.argmax()] / n.max()


def run(manifest):
    m = json.loads(Path(manifest).read_text())
    frames, rows = P.frames(), []
    seats = {j.parent: j.name for j in P.joints() if j.parent != 'palm'}
    for j in P.joints():
        part = max((p for p in m['parts'] if p['link'] == j.name and p['process'] == 'machine'),
                   key=lambda p: p['volume_mm3'])
        inv = np.linalg.inv(P.drive_frame(j.name))
        mesh = trimesh.load(Path(manifest).parent / part['stl'], process=True)
        mesh.apply_transform(inv @ frames[j.name])
        reach = {k: (np.linalg.inv(P.drive_frame(j.name, q)) @ [*P.tips(q)[j.digit], 1])[:3]
                 for k, q in POSES.items()}
        stop = (inv @ [*P.drive_frame(seats[j.name])[:3, 3], 1])[1] - 8.9 if j.name in seats else 12.
        best = {}
        for y in np.arange(START, stop + 1e-9, STEP):
            polygons = rings(mesh, y)
            if not polygons:
                continue
            pose = max(reach, key=lambda k: stress_per_newton(polygons, y, reach[k])[2])
            area, c, s, f = stress_per_newton(polygons, y, reach[pose])
            f = PROBE * f
            row = dict(link=j.name, part=part['name'], material=part['material'], y_mm=float(y), webs=len(polygons),
                       area_mm2=area, MPa_at_2N=PROBE * s, pose=pose)
            for key, v in (('tip', reach[pose]), ('F', f), ('M', np.cross(reach[pose] - c, f))):
                row |= {f'{key}{a}': float(x) for a, x in zip('xyz', v)}
            for key, better in (('stress', s > best.get('stress', (0,))[0]),
                                ('area', area < best.get('area', (np.inf,))[0])):
                if better:
                    best[key] = (s if key == 'stress' else area), {**row, 'cut': f'worst {key}'}
        rows += [best['stress'][1], best['area'][1]]
    return rows


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--manifest', type=Path, required=True)
    p.add_argument('--out', type=Path, required=True)
    p.add_argument('--partial', action='store_true')
    a = p.parse_args(argv)
    try:
        ledger.load(a.manifest, partial=a.partial, live=False)
    except ledger.Rejected as e:
        p.exit(1, f'rejected: {e}\n')
    rows = run(a.manifest)
    a.out.mkdir(parents=True, exist_ok=True)
    with (a.out / 'sections.csv').open('w', newline='') as f:
        w = csv.DictWriter(f, rows[0], lineterminator='\n')
        w.writeheader()
        w.writerows({k: f'{v:.4g}' if isinstance(v, float) else v for k, v in r.items()} for r in rows)
    for r in sorted(rows, key=lambda r: -r['MPa_at_2N']):
        if r['cut'] == 'worst stress':
            print(f"{r['link']:17s} Y {r['y_mm']:5.2f}  webs {r['webs']}  {r['area_mm2']:6.2f} mm2  {r['MPa_at_2N']:6.1f} MPa  {r['material']}")


if __name__ == '__main__':
    main()
