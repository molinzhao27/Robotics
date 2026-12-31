"""Room between the clips and the final fabric covers.

python -m engineering.overtravel.cmc_fit.covers COVERS --out covers.json

COVERS holds one folder per solved cover, `organic_<pose>/organic_skin.brep` (Pearl) and
`balanced_<pose>/balanced_glove.brep` (Seam), posed in world mm. Exact mesh distance and
a containment test: the clip must lie inside the hollow, not in the cloth or outside it.
The old pair is measured the same way for comparison.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import fcl
import numpy as np
import trimesh

from engineering.overtravel.cmc import clip as OLD
from engineering.overtravel.cmc import common as C
from engineering.overtravel.cmc_fit import clip as K
from slim import profile as S

SKIN = {'organic': 'organic_skin', 'balanced': 'balanced_glove'}
NAME = {'organic': 'Pearl', 'balanced': 'Seam'}


def body(v, f):
    b = fcl.BVHModel()
    b.beginModel(len(v), len(f))
    b.addSubModel(v, f)
    b.endModel()
    return fcl.CollisionObject(b)


def measure(shapes: dict, folder: Path) -> dict:
    family, pose = folder.name.split('_', 1)
    I = np.linalg.inv(S.drive_frame(K.JOINT, pose))
    v, f = C.mesh(C.read_brep(folder / f'{SKIN[family]}.brep'), .02)
    v = v @ I[:3, :3].T + I[:3, 3]
    skin = trimesh.Trimesh(v, f)
    if not skin.is_watertight:
        raise ValueError(f'{folder.name} is not closed')
    cloth, out = body(v, f), {}
    for n, (p, t) in shapes.items():
        it = body(p, t)
        cut = bool(fcl.collide(it, cloth, fcl.CollisionRequest(), fcl.CollisionResult()))
        res = fcl.DistanceResult()
        d = 0. if cut else fcl.distance(it, cloth, fcl.DistanceRequest(enable_nearest_points=True), res)
        row = {'gap_mm': round(float(d), 3)}
        if cut:                             # how far the clip stands into or through the cloth
            row['points_in_cloth'] = int(skin.contains(p).sum())
        else:
            # From the joint axis outward the ray must still cross the cloth.
            k = p[:, 0].argmax()
            hits = len(skin.ray.intersects_location([p[k]], [[0., *p[k, 1:]]])[0])
            row |= {'inside': bool(hits), 'at': np.round(res.nearest_points[0], 1).tolist()}
        out[n] = row
    return out


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('covers', type=Path)
    p.add_argument('--only', nargs='*')
    p.add_argument('--out', type=Path)
    a = p.parse_args()
    shapes = {f'{t}{s}': C.mesh(M.clip(s), .01) for t, M in (('', K), ('old_', OLD)) for s in K.SIDES}
    out = {}
    for d in sorted(a.covers.iterdir()):
        if (d / f'{SKIN[d.name.split("_")[0]]}.brep').exists() and (not a.only or d.name in a.only):
            out[d.name] = measure(shapes, d)
            print(d.name, json.dumps(out[d.name]), flush=True)
    if a.out:
        a.out.write_text(json.dumps(out, indent=1) + '\n')


if __name__ == '__main__':
    main()
