"""What each of the 20 joints offers a travel stop, measured on the released solids.

python -m engineering.overtravel.feasibility RELEASE/assembly.step --out feasibility.json --part hits|faces|palm|room

hits   First contact past each limit with nothing added. Every part of the hand
       is there, all other joints at neutral. Wires and connectors left out.
palm   Gap from the opposition yoke to the palm print near the 85 degree limit.
room   Free radius under a solved cover around one joint.
faces  Space between structural metal on the parent and on the child, on a grid
       of station X and radius. The PETG palm frame counts as parent metal. A wedge can stop the joint directly only where
       both sides have metal in the same cell.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np
import trimesh

from engineering.overtravel import check as C
from engineering.overtravel import limiter as L
from engineering.overtravel import release as R
from slim import profile as S

X = np.arange(-9., 9.6, .5)
RAD = np.arange(8.25, 16.1, .5)
DEG = np.arange(0., 360., 1.)
SOFT = ('screw', 'loom', 'tap_', 'drive_')


def rows_of(step: Path) -> dict[str, dict]:
    return {p['name']: p for p in json.loads((Path(step).parent / 'manifest.json').read_text())['parts']}


def hits(solids, link, joint, reach=60.) -> dict:
    keep = {n: s for n, s in solids.items() if 'loom' not in n and 'tap_' not in n}
    moving = R.subtree(S._BY_NAME[joint].child)
    s = C.Scene(keep, link)
    return {k: C.contact(s, joint, [n for n in keep if link[n] in moving],
                         [n for n in keep if link[n] not in moving], d, reach=reach)
            for k, d in (('back', -1), ('bend', 1))}


def metal(solids, rows, link_name, F):
    out = []
    for n, r in rows.items():
        solid = is_metal(r['material']) or n == 'palm_frame'     # the palm print backs its seats
        if r['link'] == link_name and not any(k in n for k in SOFT) and solid:
            v, f = C.mesh(solids[n], .03)
            out.append((n, trimesh.Trimesh((v - F[:3, 3]) @ F[:3, :3], f, process=True)))
    return out


def is_metal(material: str) -> bool:
    return any(k in material for k in ('17-4', '7075', 'stainless', 'aluminium', 'aluminum', 'steel'))


def inside(m, x, y, z):
    """Even-odd test of points against the section of a closed mesh at x."""
    seg = trimesh.intersections.mesh_plane(m, (1., 0., 0.), (x, 0., 0.))[..., 1:]
    out = np.zeros(y.shape, bool)
    for (y0, z0), (y1, z1) in seg:
        cross = (z0 > z) != (z1 > z)
        if cross.any():
            out ^= cross & (y < y0 + (z - z0) * (y1 - y0) / (z1 - z0 if z1 != z0 else 1.))
    return out


def faces(solids, rows, joint) -> dict:
    """Turn left between parent and child metal at each limit, cell by cell."""
    j, F = S._BY_NAME[joint], S.drive_frame(joint)
    t = np.radians(DEG)
    y, z = np.outer(RAD, np.cos(t)), np.outer(RAD, np.sin(t))
    shape, side = (len(X), len(RAD), len(DEG)), {}
    for who, name in (('parent', j.parent), ('child', j.child)):
        full, parts = np.zeros(shape, bool), metal(solids, rows, name, F)
        for _, m in parts:
            for i, x in enumerate(X + .013):
                if m.bounds[0][0] < x < m.bounds[1][0]:
                    full[i] |= inside(m, x, y, z)
        side[who] = full, [n for n, _ in parts]
    # Direction of positive joint motion in the drive frame.
    a = S.drive_frame(joint)[:3, :3].T @ (S.frames()[j.parent] @ j.origin)[:3, :3] @ np.array(j.axis)
    sign = 1. if a[0] > 0 else -1.
    out = {'parent_metal': side['parent'][1], 'child_metal': side['child'][1]}
    for k, d, q in (('back', -1, j.limits[0]), ('bend', 1, j.limits[1])):
        turn = sign * d                         # way the child moves as it goes past
        P, K = side['parent'][0], side['child'][0]
        K = np.roll(K, int(round(sign * q)), axis=2)
        if turn < 0:
            P, K = P[..., ::-1], K[..., ::-1]
        # Degrees from each child cell to the first parent cell ahead of it.
        ahead = np.full(shape, 999.)
        for s in range(1, 360):
            m = np.roll(P, -s, axis=2) & (ahead > 900)
            ahead[m] = s
        gap = np.where(K, ahead, 999.).min(2)
        both = gap < 900
        cells = np.argwhere(both)
        r = {'limit_deg': q, 'parent_cells': int(P.any(2).sum()), 'child_cells': int(K.any(2).sum()),
             'facing_area_mm2': round(float(both.sum() * .25), 1)}
        if len(cells):
            # Leave out the band of the motor ears, which no wedge can cross.
            free = both & ~((X > .4) & (X < 2.6))[:, None]
            r.update({'facing_area_clear_of_ears_mm2': round(float(free.sum() * .25), 1),
                      'gap_deg': [float(np.min(gap[both])), float(np.median(gap[both]))],
                      'x_mm': [float(X[cells[:, 0]].min()), float(X[cells[:, 0]].max())],
                      'radius_mm': [float(RAD[cells[:, 1]].min()), float(RAD[cells[:, 1]].max())]})
        out[k] = r
    return out


def palm_pad(solids, link, at=(80., 85., 87., 88., 90., 95.)) -> dict:
    """Space between the opposition yoke and the palm print, and where it closes."""
    s = C.Scene({n: solids[n] for n in ('palm_frame', 'thumb_opposition_yoke')}, link)
    out = {}
    for q in at:
        s.pose({'thumb_opposition': q})
        r = s.fcl.DistanceResult()
        d = s.fcl.distance(s.solid('thumb_opposition_yoke'), s.solid('palm_frame'),
                           s.fcl.DistanceRequest(enable_nearest_points=True), r)
        F = S.drive_frame('thumb_opposition')
        p = (np.array(r.nearest_points) - F[:3, 3]) @ F[:3, :3]
        out[q] = {'gap_mm': round(d, 3), 'yoke_point_local': p[0].round(2).tolist(),
                  'arm_mm': round(float(np.hypot(*p[0, 1:])), 2)}
    return out


def cover_room(skin_path, joint, pose='neutral') -> dict:
    """Smallest radius to the fabric, by 30 degree sector, over the strut's X range."""
    from engineering.overtravel import skin as K
    skin, F = K.solid_mesh(K.read(skin_path), .05), S.drive_frame(joint, pose)
    a = np.radians(np.arange(0, 360, 5))
    d = np.array([F[:3, :3] @ [0, np.cos(t), np.sin(t)] for t in a])
    shell = trimesh.Trimesh(skin.vertices, skin.faces[np.linalg.norm(skin.triangles_center - F[:3, 3], axis=1) < 32], process=False)
    best = np.full(len(a), 99.)
    for x in (-6., -3., 0., 3., 6.):
        hit, ray, _ = shell.ray.intersects_location(np.tile(F[:3, 3] + x * F[:3, 0], (len(a), 1)), d)
        np.minimum.at(best, ray, np.linalg.norm(hit - F[:3, 3] - x * F[:3, 0], axis=1))
    return {f'{30 * i}-{30 * i + 25}': round(float(best[6 * i:6 * i + 6].min()), 2) for i in range(12)}


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('step', type=Path)
    p.add_argument('--out', type=Path, required=True)
    p.add_argument('--part', choices=('hits', 'faces', 'palm', 'room'), required=True)
    p.add_argument('--skin', type=Path, help='solved cover, for --part room')
    p.add_argument('--joints', nargs='*', default=list(S.JOINTS))
    a = p.parse_args()
    solids, rows = R.read_step(a.step), rows_of(a.step)
    link, out = {n: r['link'] for n, r in rows.items()}, {}
    if a.part == 'palm':
        out = palm_pad(solids, link)
        print(json.dumps(out))
    for j in a.joints if a.part != 'palm' else ():
        if a.part == 'room':
            out[j] = cover_room(a.skin, j)
            print(j, out[j])
            continue
        out[j] = hits(solids, link, j) if a.part == 'hits' else faces(solids, rows, j)
        print(j, L.LIMITS[j], json.dumps(out[j]), flush=True)
    a.out.write_text(json.dumps(out, indent=1) + '\n')


if __name__ == '__main__':
    main()
