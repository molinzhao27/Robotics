"""The outer skin of the exported Seam glove, and what must stay free of seams.

Everything here is read from the STL files. The skin comes back as one open
sheet whose only edge is the wrist hem.
"""
from __future__ import annotations

import hashlib
from pathlib import Path

import numpy as np
import trimesh

from slim import profile

DIGITS = ('thumb', 'index', 'middle', 'ring', 'little')
FINGERS = DIGITS[1:]
LONGEST = 2.                     # mm. A vertex moved onto a cut stays on the skin only if its triangles are small
END = {d: f'{d}_{"ip" if d == "thumb" else "dip"}' for d in DIGITS}


def sha256_file(path) -> str:
    h = hashlib.sha256()
    with Path(path).open('rb') as f:
        for chunk in iter(lambda: f.read(1 << 20), b''):
            h.update(chunk)
    return h.hexdigest()


def refine(V, F, longest=LONGEST):
    """Halve every edge longer than `longest` until none is left. The surface stays exactly the same."""
    while True:
        E, side = np.unique(np.sort(F[:, [0, 1, 1, 2, 2, 0]].reshape(-1, 2), axis=1), axis=0, return_inverse=True)
        long = np.linalg.norm(V[E[:, 0]] - V[E[:, 1]], axis=1) > longest
        if not long.any():
            return V, F
        mid = np.where(long, len(V) + np.cumsum(long) - 1, -1)[side.reshape(-1, 3)]       # new vertex on side 01, 12, 20
        V = np.vstack([V, V[E[long]].mean(1)])
        n, out = (mid >= 0).sum(1), [F[(mid < 0).all(1)]]
        for k, first in ((1, mid >= 0), (2, mid < 0)):       # turn each triangle: its one long side, or its one short side, comes first
            on = n == k
            turn = (first[on].argmax(1)[:, None] + np.arange(3)) % 3
            (a, b, c), (p, q, r) = (np.take_along_axis(x[on], turn, axis=1).T for x in (F, mid))
            new = [(a, p, c), (p, b, c)] if k == 1 else [(a, b, q), (a, q, r), (q, c, r)]
            out += [np.stack(t, axis=1) for t in new]
        (a, b, c), (p, q, r) = F[n == 3].T, mid[n == 3].T
        F = np.vstack([*out, *(np.stack(t, axis=1) for t in ((a, p, r), (p, b, q), (r, q, c), (p, q, r)))])


def outer_skin(path) -> trimesh.Trimesh:
    """Largest sheet left once the flat hem ring that joins both walls is removed, in small triangles."""
    m = trimesh.load_mesh(str(path), process=True)
    if not m.is_watertight:
        raise ValueError(f'{Path(path).name}: the glove must be a closed volume')
    low = m.vertices[:, 1].min()
    hem = (np.abs(m.face_normals[:, 1]) > .99) & (m.triangles_center[:, 1] < low + .1)
    sheets = trimesh.Trimesh(m.vertices, m.faces[~hem], process=False).split(only_watertight=False)
    if len(sheets) < 2:
        raise ValueError('Expected an outer and an inner wall')
    s = max(sheets, key=lambda k: k.area)
    if s.euler_number != 1:
        raise ValueError(f'The outer skin is not a single open sheet (Euler number {s.euler_number})')
    return trimesh.Trimesh(*refine(np.asarray(s.vertices), np.asarray(s.faces)), process=False)


def _world(v, digit, frames) -> np.ndarray:
    T = frames[END[digit]]
    return v @ T[:3, :3].T + T[:3, 3]


def keep_clear(folder, frames=None) -> dict:
    """Points of every nail and every printed grip patch, in world mm.

    `<digit>_<pad|flank>_dots` lists the separate dots as (centre, radius).

    Looks in `folder`, and in `stl` and `reference` below or beside it, for
    balanced_<digit>_nail.stl and balanced_dots_<digit>_<pad|flank>.stl.
    """
    F = frames or profile.frames('neutral')
    folder, out = Path(folder), {}
    where = [folder, folder / 'stl', folder / 'reference', folder.parent / 'stl', folder.parent / 'reference']
    for d in DIGITS:
        for name, key in ((f'balanced_{d}_nail.stl', f'{d}_nail'), (f'balanced_dots_{d}_pad.stl', f'{d}_pad'),
                          (f'balanced_dots_{d}_flank.stl', f'{d}_flank')):
            f = next((w / name for w in where if (w / name).exists()), None)
            if not f:
                continue
            m = trimesh.load_mesh(str(f))
            out[key] = _world(np.unique(m.vertices.round(2), axis=0), d, F)
            if 'dots' in name:
                lab = trimesh.graph.connected_component_labels(m.edges, node_count=len(m.vertices))
                v = _world(m.vertices, d, F)
                bodies = [v[lab == k] for k in range(lab.max() + 1)]
                out[key + '_dots'] = [(b.mean(0), float(np.linalg.norm(b - b.mean(0), axis=1).max())) for b in bodies]
    return out
