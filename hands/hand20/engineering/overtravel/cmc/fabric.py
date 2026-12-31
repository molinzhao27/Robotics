"""Room under the solved covers around the thumb CMC, and what the clips leave of it.

python -m engineering.overtravel.cmc.fabric CACHE RELEASE/assembly.step --room engineering/overtravel/cmc/room.json
python -m engineering.overtravel.cmc.fabric CACHE RELEASE/assembly.step --out fabric.json

CACHE holds one folder per solved cover. A cover that already cuts the released
CMC motor says nothing about the clips, so it is named and left out.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np
import trimesh

from engineering.overtravel.cmc import common as C
from slim import profile as S

COVERS = {'Seam neutral': ('balanced_neutral/balanced_glove', 'neutral'), 'Seam rest': ('balanced_rest/balanced_glove', 'rest'),
          'Seam pinch_index': ('balanced_pinch_index/balanced_glove', 'pinch_index'),
          'Pearl neutral': ('organic_neutral/organic_skin', 'neutral'), 'Pearl rest': ('organic_rest/organic_skin', 'rest')}
XS = (-3., -1.8, -.5, .8, 2.3, 4.35, 6., 7.4)
DEG = tuple(float(d) for d in np.arange(0, 360, 2.5))


def load(cache: Path, name: str) -> trimesh.Trimesh:
    return trimesh.Trimesh(*C.mesh(C.read_brep(cache / f'{COVERS[name][0]}.brep'), .05))


def cuts_motor(skin, solids, pose) -> bool:
    import fcl
    T = S.delta(pose)['thumb_opposition']
    v, f = C.mesh(solids['drive_thumb_cmc_stator'])
    pair = []
    for a, b in ((v @ T[:3, :3].T + T[:3, 3], f), (np.array(skin.vertices), np.array(skin.faces))):
        m = fcl.BVHModel()
        m.beginModel(len(a), len(b))
        m.addSubModel(a, b)
        m.endModel()
        pair.append(fcl.CollisionObject(m))
    return bool(fcl.collide(*pair, fcl.CollisionRequest(), fcl.CollisionResult()))


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('cache', type=Path)
    p.add_argument('step', type=Path)
    p.add_argument('--room', type=Path)
    p.add_argument('--out', type=Path)
    a = p.parse_args()
    solids, _ = C.release(a.step)
    skins = {n: load(a.cache, n) for n in COVERS}
    bad = [n for n, m in skins.items() if cuts_motor(m, solids, COVERS[n][1])]
    good = [n for n in COVERS if n not in bad]
    if a.room:
        r = np.min([C.rays(skins[n], S.drive_frame('thumb_cmc', COVERS[n][1]), XS, DEG) for n in good], axis=0)
        # Smallest within 5 degrees, so nothing is interpolated across the edge of a fabric.
        r = np.min([np.roll(r, k, axis=1) for k in range(-2, 3)], axis=0)
        a.room.write_text(json.dumps({
            'note': 'Smallest radius from the thumb CMC axis to the inner face of a solved fabric. Made by fabric.py.',
            'covers': good, 'left_out_because_they_cut_the_released_motor': bad, 'x_mm': XS, 'direction_deg': DEG,
            'radius_mm': np.minimum(r, 30.).round(2).tolist()}) + '\n')
        print(good, bad)
        for x, row in zip(XS, r):
            print(x, row.round(1).tolist())
    if a.out:
        from engineering.overtravel.cmc import clip as K
        out = {'left_out_because_they_cut_the_released_motor': bad}
        for side in K.SIDES:
            v, f = C.mesh(K.clip(side), .02)
            pts = np.vstack([v, trimesh.sample.sample_surface_even(trimesh.Trimesh(v, f), 4000, seed=1)[0]])
            turn, rad = np.arctan2(pts[:, 2], pts[:, 1]), np.hypot(pts[:, 1], pts[:, 2])
            for n in good:
                F = S.drive_frame('thumb_cmc', COVERS[n][1])
                near = np.linalg.norm(skins[n].triangles_center - F[:3, 3], axis=1) < 34
                shell = trimesh.Trimesh(skins[n].vertices, skins[n].faces[near], process=False)
                o = F[:3, 3] + np.outer(pts[:, 0], F[:3, 0])
                d = np.column_stack([0 * turn, np.cos(turn), np.sin(turn)]) @ F[:3, :3].T
                hit, ray, _ = shell.ray.intersects_location(o, d)
                r = np.full(len(pts), np.inf)
                np.minimum.at(r, ray, np.linalg.norm(hit - o[ray], axis=1))
                k = int(np.argmin(r - rad))
                out.setdefault(n, {})[side] = {'radial_gap_mm': round(float((r - rad)[k]), 3),
                                               'at_local': pts[k].round(2).tolist()}
        a.out.write_text(json.dumps(out, indent=1) + '\n')
        print(json.dumps(out))


if __name__ == '__main__':
    main()
