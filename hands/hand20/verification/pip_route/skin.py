"""How much Seam knit is left over a PIP wire (mm). The glove is only read, never changed.

python -m verification.pip_route.skin --out DIR POSE [POSE ...]     # samples one glove per pose, about 20 s each
"""
from __future__ import annotations

import argparse
import time
from pathlib import Path

import numpy as np

from slim import profile
from slim.wiring import routes

POSES = ('neutral', 'rest', 'hero', 'open', 'personal', 'spread', 'pinch_index', 'pinch_middle', 'pinch_ring')


def sample(pose, k=15):
    """World points on the outer face, outward normals and knit thickness."""
    from handcad.balanced import Skin
    from handcad.balanced_shape import fit
    from slim import balanced
    shape = fit(balanced.RIG, pose)
    skin, q = Skin(shape), np.asarray(shape.layout.cage.quads)
    g = np.linspace(1e-6, 1 - 1e-6, k)
    u, v = (np.tile(a.ravel(), len(q)) for a in np.meshgrid(g, g))
    f = np.repeat(np.arange(len(q)), k * k)
    p, n, *_ = skin.at(f, u, v)
    w = np.stack([(1-u)*(1-v), u*(1-v), u*v, (1-u)*v], 1)
    return p, n, (shape.thickness[q[f]] * w).sum(1)


class Glove:
    def __init__(self, path):
        from scipy.spatial import cKDTree
        d = np.load(path)
        self.p, self.n, self.t = d['p'], d['n'], d['t']
        self.tree = cKDTree(self.p)

    def left(self, x):
        """Knit left over each wire centre point: depth below the outer face less the jacket radius.
        The full knit thickness is untouched when this is at least `t`. Negative is through."""
        d, j = self.tree.query(x, distance_upper_bound=8.)
        ok = np.isfinite(d)
        j = np.where(ok, j, 0)
        h = -((x - self.p[j]) * self.n[j]).sum(1)
        side = np.sqrt(np.maximum(d**2 - h**2, 0))
        left = np.where(ok & (side < 1.), h - routes.OD / 2, np.inf)
        return left, self.t[j]


def world(x, name, pose):
    """Wire points from the first motor's drive frame to the posed hand."""
    F = profile.drive_frame(name, pose)
    return x.reshape(-1, 3) @ F[:3, :3].T + F[:3, 3]


if __name__ == '__main__':
    a = argparse.ArgumentParser(description=__doc__)
    a.add_argument('poses', nargs='+', choices=POSES)
    a.add_argument('--out', type=Path, required=True)
    a = a.parse_args()
    a.out.mkdir(parents=True, exist_ok=True)
    for pose in a.poses:
        t0 = time.time()
        p, n, t = sample(pose)
        np.savez_compressed(a.out / f'skin_{pose}.npz', p=p, n=n, t=t)
        print(pose, len(p), 'points', f'{time.time() - t0:.0f} s', flush=True)
