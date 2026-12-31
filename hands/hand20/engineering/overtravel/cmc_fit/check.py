"""Run the solid checks of the first study on this pair, plus the wires without solver walls.

python -m engineering.overtravel.cmc_fit.check RELEASE/assembly.step --part bench --out bench.json
    parts: bench, rest, poses (--plate STEP), fit, wires (--free wires_free.npz)

The code of engineering/overtravel/cmc/check.py is used as it is, with these clips in
place of its own. `wires` moves the free wire shapes through the whole stroke and
measures them against the clips.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np
import trimesh
from scipy.spatial import cKDTree

from engineering.overtravel.cmc import check as T
from engineering.overtravel.cmc import common as C
from engineering.overtravel.cmc_fit import clip as K
from slim.wiring import routes

T.K = K                             # this process only


def wires(free: Path) -> dict:
    """Clip surface to the four free CMC wires (joint frame), good to about 0.1 mm."""
    cloud = {}
    for s in K.SIDES:
        v, f = C.mesh(K.clip(s), .03)
        cloud[s] = np.vstack([v, trimesh.sample.sample_surface_even(trimesh.Trimesh(v, f), 20000, seed=1)[0]])
    out = {}
    for deg, x in np.load(free).items():
        line = np.concatenate([x[:, :-1] + (x[:, 1:] - x[:, :-1]) * t for t in np.linspace(0, 1, 9)], axis=1).reshape(-1, 3)
        tree = cKDTree(line)
        out[deg] = {s: round(float(tree.query(cloud[s])[0].min()) - routes.OD / 2, 2) for s in K.SIDES}
    return out


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('step', type=Path)
    p.add_argument('--part', choices=('bench', 'rest', 'poses', 'fit', 'wires'), required=True)
    p.add_argument('--plate', type=Path)
    p.add_argument('--free', type=Path)
    p.add_argument('--out', type=Path)
    a = p.parse_args()
    if a.part == 'wires':
        r = wires(a.free)
    else:
        solids, rows = C.release(a.step)
        link = {n: q['link'] for n, q in rows.items()}
        covers = {n: s for n, s in C.read_step(a.plate).items() if n.startswith('plate_')} if a.plate else {}
        r = {'bench': lambda: T.bench(solids, link), 'rest': lambda: T.rest(solids, link, covers),
             'poses': lambda: T.poses(solids, link, covers), 'fit': lambda: T.fit(solids, link)}[a.part]()
    if a.out:
        a.out.write_text(json.dumps(r, indent=1) + '\n')
    print(json.dumps(r))


if __name__ == '__main__':
    main()
