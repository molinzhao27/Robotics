"""Hard parts round the thumb web as points, wires in their solved shape for the pose."""
from __future__ import annotations
import pickle
from pathlib import Path
import numpy as np
from slim import balanced, profile

RIG = balanced.RIG
PALM = ('palm', 'index_spread', 'middle_spread', 'ring_spread', 'little_spread')     # do not move with the thumb
BOX = ((-75, 45), (-5, 130), (-85, 30))


def dots(v, f, h=.9, cell=.45):
    """Points on a triangle mesh about h apart, one per small cell."""
    t = v[f]; out = [v]; n = np.clip(np.ceil(np.linalg.norm(np.roll(t, -1, 1) - t, axis=2).max(1) / h), 1, 40).astype(int)
    for k in np.unique(n[n > 1]):
        i, j = np.meshgrid(range(k + 1), range(k + 1)); o = i + j <= k; b = np.c_[i[o], j[o]] / k
        out.append(np.einsum('kb,fbd->fkd', np.c_[1 - b.sum(1), b], t[n == k]).reshape(-1, 3))
    q = np.concatenate(out); return q[np.unique(np.floor(q / cell).astype(int), axis=0, return_index=True)[1]]


def _bare(cache):
    """name -> (link, points in the neutral pose), rebuilt when a hard part changes."""
    from qualification.cuff_release.check import HARD, digest, mechanism
    f, key = Path(cache) / 'seam_web_points.pkl', digest(HARD)
    if f.exists():
        d = pickle.loads(f.read_bytes())
        if d['key'] == key: return d['points']
    p = {n: (l, dots(v, t).astype(np.float32)) for n, (l, v, t) in mechanism(cache).items()}; f.write_bytes(pickle.dumps(dict(key=key, points=p))); return p


def _wires(cache, pose):
    from qualification.cuff_release.check import HARD, digest
    f, key = Path(cache) / f'seam_web_wires_{pose}.pkl', digest(HARD)
    if f.exists():
        d = pickle.loads(f.read_bytes())
        if d['key'] == key: return d['points']
    from slim import electronics
    p = {}
    for part in electronics.build(pose):
        if part.name.startswith('loom'):
            v, t = part.shape.tessellate(.08, .4); p[part.name] = (part.link, dots(np.array([a.toTuple() for a in v]), np.array(t)))
    f.write_bytes(pickle.dumps(dict(key=key, points=p))); return p


def hard(cache, pose):
    """name -> (link, world points) of every part near the web. A custom pose (dict) has no solved wires, they stay out."""
    D, o = RIG.sk.delta(pose), {}
    for n, (l, q) in _bare(cache).items():
        if (l in PALM or l.startswith(('thumb', 'index_mcp'))) and not n.startswith('loom'): o[n] = (l, q if l == 'palm' else q @ D[l][:3, :3].T + D[l][:3, 3])
    if isinstance(pose, str): o.update({n: v for n, v in _wires(cache, pose).items() if v[0] in PALM or v[0].startswith(('thumb', 'index_mcp'))})
    return o


def near(points, box=BOX): return points[np.all([(points[:, i] > a) & (points[:, i] < b) for i, (a, b) in enumerate(box)], 0)]
