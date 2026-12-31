"""Load screen for the two CMC clips. Linear elastic, nominal sizes, not a rating.

python -m engineering.overtravel.cmc.strength --side bend --out strength_bend.json [--size .5]

Mesh: a regular tetrahedral lattice inside the clip whose outer nodes are moved onto
the true surface, 10-node elements from engineering/fea/fem.py. The released child
face pushes on the horn as one rigid plane that turns about the joint axis. The
plate only pushes back, on the two edges and the two faces the clip hooks. There
is no friction, no screw force and no motor contact. All seat gaps are closed.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np
import scipy.sparse as sp
import trimesh
from scipy.optimize import nnls
from scipy.sparse.linalg import splu
from scipy.spatial import cKDTree

from engineering.fea import fem
from engineering.overtravel.cmc import clip as K
from engineering.overtravel.cmc import common as C

H900, H900_YIELD = (197000., .272), 1103.   # the project's value for its 17-4PH H900 links
RATED, PEAK = .35, .90                      # N m, published for the J1506, not measured


def lattice(shape, h) -> tuple[fem.Mesh, trimesh.Trimesh]:
    v, f = C.mesh(shape, .01)
    skin = trimesh.Trimesh(v, f)
    lo, hi = skin.bounds
    # Body-centred lattice: every tetrahedron has the same good shape.
    n = np.ceil((hi - lo) / h).astype(int) + 3
    o = lo - 1.27 * h
    a = np.stack(np.meshgrid(*[np.arange(k) for k in n], indexing='ij'), -1).reshape(-1, 3)
    A = lambda p: p[..., 0] * n[1] * n[2] + p[..., 1] * n[2] + p[..., 2]
    B = lambda p: A(p) + len(a)
    xyz = np.vstack([o + h * a, o + h * (a + .5)])
    tets, I = [], np.eye(3, dtype=int)
    for ax in range(3):
        p = a[(a[:, ax] >= 1) & (a < n - 1).all(1) & (a >= 1).all(1)]
        u, w = I[(ax + 1) % 3], I[(ax + 2) % 3]
        ring = [p, p + u, p + u + w, p + w]     # square between two cell centres
        for i in range(4):
            tets.append(np.column_stack([B(p - I[ax]), B(p), A(ring[i]), A(ring[(i + 1) % 4])]))
    t = np.vstack(tets)
    used, t = np.unique(t, return_inverse=True)
    xyz, t = xyz[used], t.reshape(-1, 4)
    d = np.full(len(xyz), -9.)
    near = (xyz > lo - 2 * h).all(1) & (xyz < hi + 2 * h).all(1)
    d[near] = trimesh.proximity.signed_distance(skin, xyz[near])        # positive inside
    t = t[(d[t].mean(1) > 0) & ((d[t] > -.35 * h).all(1))]
    for _ in range(4):
        # Drop loose corners, then move the boundary onto the surface.
        used, t = np.unique(t, return_inverse=True)
        t = t.reshape(-1, 4)
        xyz = xyz[used]
        face = np.sort(np.vstack([t[:, k] for k in ([0, 1, 2], [0, 1, 3], [0, 2, 3], [1, 2, 3])]), axis=1)
        q, count = np.unique(face, axis=0, return_counts=True)
        edge = np.unique(q[count == 1])
        x = xyz.copy()
        x[edge] = trimesh.proximity.closest_point(skin, xyz[edge])[0]
        free = np.ones(len(x), bool)
        free[edge] = False
        i = np.vstack([t[:, k] for k in ([0, 1], [0, 2], [0, 3], [1, 2], [1, 3], [2, 3])])
        i = np.vstack([i, i[:, ::-1]])
        for _ in range(8):
            s = np.zeros_like(x)
            np.add.at(s, i[:, 0], x[i[:, 1]])
            s /= np.bincount(i[:, 0], minlength=len(x))[:, None]
            x[free] = .5 * x[free] + .5 * s[free]
        E = x[t[:, 1:]] - x[t[:, :1]]
        vol = abs(np.linalg.det(E)) / 6
        L = np.sqrt((np.array([x[t[:, a]] - x[t[:, b]] for a, b in ((0, 1), (0, 2), (0, 3), (1, 2), (1, 3), (2, 3))])**2).sum(2).mean(0))
        ok = 8.48 * vol / L**3 > .06
        if ok.all():
            break
        t = t[ok]
    # Largest connected piece only.
    e = np.vstack([t[:, [0, k]] for k in (1, 2, 3)])
    lab = sp.csgraph.connected_components(sp.coo_matrix((np.ones(len(e)), e.T), shape=(len(x),) * 2))[1]
    t = t[lab[t[:, 0]] == np.bincount(lab[t[:, 0]]).argmax()]
    det = np.linalg.det(x[t[:, 1:]] - x[t[:, :1]])
    t[det < 0] = t[det < 0][:, [0, 2, 1, 3]]
    used, t = np.unique(t, return_inverse=True)
    x, t = x[used], t.reshape(-1, 4)
    E = np.sort(np.vstack([t[:, list(k)] for k in fem.EDGES]), axis=1)
    edges, where = np.unique(E, axis=0, return_inverse=True)
    T = np.hstack([t, len(x) + where.reshape(6, -1).T])
    x = np.vstack([x, x[edges].mean(1)])
    faces = np.vstack([T[:, k] for k in ([0, 1, 2, 4, 5, 6], [0, 1, 3, 4, 9, 7], [0, 2, 3, 6, 8, 7], [1, 2, 3, 5, 8, 9])])
    _, first, count = np.unique(np.sort(faces[:, :3], axis=1), axis=0, return_index=True, return_counts=True)
    return fem.Mesh(x, T, faces[first[count == 1]], {'smallest_quality': round(float((8.48 * vol / L**3)[ok].min()), 3)}), skin


def solve(side: str, h: float) -> dict:
    """Mirrored frame. The bend clip is the mirror image, so the numbers hold for it too."""
    shape = K.mirrored(side)
    m, skin = lattice(shape, h)
    D = fem.elasticity(*H900)
    S, volume = fem.stiffness(m, D)
    S = S + sp.triu(S, 1).T
    x, e, eps = m.xyz, K.FLAT + K.SEAT, 1e-3
    o, n, u = K.land(side)
    edge = np.unique(m.tri[:, :3])          # corner nodes carry the contact forces
    y, z = x[edge, 1], x[edge, 2]
    up = (y - o[0]) * u[0] + (z - o[1]) * u[1]
    plate = {'near edge': (edge[(abs(z - e) < eps) & (abs(y) < 6.8) & (x[edge, 0] < K.SEAT_X[1] + eps)], (0, 0, 1)),
             'far edge': (edge[(abs(y - e) < eps) & (z < 6.8) & (x[edge, 0] < K.SEAT_X[1] + eps)], (0, 1, 0)),
             'rear lip': (edge[(abs(x[edge, 0] - K.SEAT_X[0] + K.SEAT) < eps) & (np.maximum(y, z) < K.FLAT)], (-1, 0, 0)),
             'front lip': (edge[(abs(x[edge, 0] - K.SEAT_X[1] - K.SEAT) < eps) & (np.maximum(y, z) < K.FLAT)], (1, 0, 0))}
    off = (y - o[0]) * n[0] + (z - o[1]) * n[1]
    horn = edge[(abs(off) < eps) & (up > 5.36) & (up < 7.) & (x[edge, 0] > 4.60)]
    # Unit pushes on the clip, plate first and the child face last.
    node = np.concatenate([p for p, _ in plate.values()] + [horn])
    back = np.array([0, *n]) * (-1 if n[0] > 0 else 1)
    way = np.vstack([np.tile(np.array(w, float), (len(p), 1)) for p, w in plate.values()] + [np.tile(back, (len(horn), 1))])
    name = np.concatenate([[k] * len(p) for k, (p, _) in plate.items()] + [['horn'] * len(horn)])
    k = len(node)
    B = np.zeros((m.dofs, k))
    for a in range(3):
        B[3 * node + a, np.arange(k)] = way[:, a]
    # A hair of ground stiffness only keeps the matrix regular.
    ground = np.full(m.dofs, 1e-3)
    lu = splu((S + sp.diags(ground)).tocsc(), permc_spec='MMD_AT_PLUS_A', options={'SymmetricMode': True})
    U = lu.solve(B)
    comp = B.T @ U
    comp = (comp + comp.T) / 2
    is_horn = name == 'horn'
    lever = np.where(is_horn, abs(x[node, 1] * way[:, 2] - x[node, 2] * way[:, 1]), 0.)
    w6 = np.vstack([way.T, np.cross(x[node], way).T])           # exact balance of the free part
    soft = np.linalg.cholesky(comp + 1e-9 * np.trace(comp) / k * np.eye(k)).T
    big = 1e3 * abs(soft).max()
    A = np.vstack([soft, big * lever / lever.max(), big * w6 / abs(w6).max()])
    f, _ = nnls(A, np.r_[np.zeros(k), big * PEAK * 1000 / lever.max(), np.zeros(6)], maxiter=40000)
    d = (U @ f).reshape(-1, 3)
    s, scatter = fem.stress(m, D, d.ravel())
    vm = fem.von_mises(s)
    # Twice the strain energy over the torque is the turn of the child. It has no rigid part.
    turn = float(f @ comp @ f) / (PEAK * 1000)
    away = cKDTree(x[node[f > 1e-6 * f.max()]]).query(x)[0] > .6       # not under a contact
    i = np.flatnonzero(away)[np.argmax(vm[away])]
    push = f[is_horn].sum()
    # Take out the free motion: the clip rests on the plate where it is loaded.
    on = f > 1e-6 * f.max()
    held = on & ~is_horn
    M = np.hstack([way[held], np.cross(x[node[held]], way[held])])
    r = np.linalg.lstsq(M, -np.einsum('ij,ij->i', d[node[held]], way[held]), rcond=None)[0]
    d = d + r[:3] + np.cross(r[3:], x)
    front = x[:, 0] > K.FRONT[0] - eps
    rad = np.hypot(x[:, 1], x[:, 2])
    left = np.hypot(x[:, 1] + d[:, 1], x[:, 2] + d[:, 2])[front & (rad < K.SPRUNG + .02)].min() - K.BARREL
    out = {'torque_Nm': PEAK, 'mesh_mm': h, 'dofs': m.dofs, **m.quality,
           'volume_ratio': round(volume / shape.Volume(), 4), 'push_N': round(push, 1),
           'push_at': np.round(f[is_horn] @ x[node[is_horn]] / push, 2).tolist(),
           'balance_error': float(f'{np.linalg.norm(w6[:3] @ f) / push:.1e}'),
           'peak_mises_MPa': round(float(vm[i]), 1), 'peak_at': x[i].round(2).tolist(), 'scatter_MPa': round(float(scatter[i]), 1),
           'p99_mises_MPa': round(float(np.percentile(vm[away], 99)), 1), 'turn_deg': round(np.degrees(turn), 3),
           'left_to_motor_mm': round(float(left), 3), 'reactions': {}}
    for q in plate:
        g = f[name == q]
        T = g.sum()
        out['reactions'][q] = {'N': round(float(T), 1), 'at': (g @ x[node[name == q]] / T).round(2).tolist() if T > .5 else None}
    out['first_yield_Nm'] = round(PEAK * H900_YIELD / out['peak_mises_MPa'], 2)
    return out


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--side', choices=K.SIDES, required=True)
    p.add_argument('--size', type=float, default=.6)
    p.add_argument('--out', type=Path, required=True)
    a = p.parse_args()
    r = solve(a.side, a.size)
    a.out.write_text(json.dumps(r, indent=1) + '\n')
    print(json.dumps(r))


if __name__ == '__main__':
    main()
