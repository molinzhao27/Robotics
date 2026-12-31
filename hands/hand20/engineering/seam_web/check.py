"""Checks of the thumb web, one pose and solver at a time (about half a minute each):

    python -m engineering.seam_web.check --cache DIR --out DIR --solver web pinch_little      # or --solver accepted
    python -m engineering.seam_web.check --out DIR --join                                     # report.json from the pieces

DIR in --cache holds the tessellated mechanism (qualification.cuff_release.check) and the wires per pose, built when missing.
"""
from __future__ import annotations
import argparse, dataclasses, json
from collections import Counter
from pathlib import Path
import numpy as np
import scipy.sparse as sp
import trimesh
from scipy import ndimage as nd
from scipy.sparse.csgraph import dijkstra
from scipy.spatial import cKDTree
from handcad import balanced as K, balanced_shape as S
from . import web
from .parts import RIG, hard, near

WEB = ('palm', 'thumb root', 'thumb mid')
ROOT = np.array((29.4, 95.1, -12.6))        # existing tear between ring and little root in pinch_little, there before the thumb moves
AROUND = ((-75, 45), (8, 95), (-85, 30))
GRID = lambda m: (np.arange(m)[:, None] * (m + 1) + np.arange(m)).ravel()


def zones(lay):
    """Name of the place of every cage face."""
    digit, ring = np.full(lay.count, -1), np.full(lay.count, -1)
    for d, g in enumerate(S.DIGITS):
        for r, ids in enumerate(lay.rings[g][1:], 1): digit[ids], ring[ids] = d, r
        ids = lay.caps[g][1:-1, 1:-1].ravel(); digit[ids], ring[ids] = d, 99
    q = np.asarray(lay.cage.quads); o, r = digit[q].max(1), ring[q].max(1)
    return np.where(o < 0, 'palm', np.where(o == 4, np.where(r >= 9, 'thumb tip', np.where(r <= 5, 'thumb root', 'thumb mid')), np.where(r <= 2, 'finger root', 'finger')))


def net(shape, m=5):
    """Skin as triangles, and the cage face of each."""
    n = len(shape.layout.cage.quads); u = np.linspace(0, 1, m + 1); k = np.stack([(1 - u)**3, 3 * u * (1 - u)**2, 3 * u * u * (1 - u), u**3], 1); P = np.einsum('ai,bj,fijc->fabc', k, k, (shape.layout.cage.bezier @ shape.control).reshape(-1, 4, 4, 3)).reshape(-1, 3)
    a = GRID(m); t = np.r_[np.c_[a, a + m + 1, a + m + 2], np.c_[a, a + m + 2, a + 1]]; F = (t + (m + 1)**2 * np.arange(n)[:, None, None]).reshape(-1, 3); v, i = np.unique(np.round(P, 5), axis=0, return_inverse=True)
    return trimesh.Trimesh(v, i.ravel()[F], process=False), np.repeat(np.arange(n), len(t))


def crossings(m):
    """Pairs of triangles without a common vertex that pass through each other."""
    T, F = m.triangles, m.faces; lo, hi = T.min(1), T.max(1); mid, half = (lo + hi) / 2, (hi - lo).max(1) / 2; size = np.clip(np.ceil(np.log2(np.maximum(half, .35) / .35)), 0, None).astype(int); out = []
    for k in np.unique(size):                   # each size against its own and all smaller ones
        I, small = np.flatnonzero(size == k), np.flatnonzero(size <= k); near_ = cKDTree(mid[small]).query_ball_point(mid[I], .7 * 2**k + 1e-9, p=np.inf); a = np.repeat(I, [len(q) for q in near_]); b = small[np.concatenate(near_).astype(int)]
        ok = (size[b] < k) | (a < b); a, b = a[ok], b[ok]; ok = ((lo[a] <= hi[b]) & (lo[b] <= hi[a])).all(1); out.append(np.c_[a[ok], b[ok]])
    p = np.concatenate(out); p = p[~(F[p[:, 0]][:, :, None] == F[p[:, 1]][:, None]).any((1, 2))]; A, B = T[p[:, 0]], T[p[:, 1]]; hit = np.zeros(len(p), bool)
    for U, W in ((A, B), (B, A)):
        e, f = W[:, 1] - W[:, 0], W[:, 2] - W[:, 0]
        for i in range(3):
            d = U[:, (i + 1) % 3] - U[:, i]; h = np.cross(d, f); a = (e * h).sum(1); a = np.where(abs(a) < 1e-12, np.nan, a); s = U[:, i] - W[:, 0]; u = (s * h).sum(1) / a; q = np.cross(s, e); v = (d * q).sum(1) / a; t = (f * q).sum(1) / a; hit |= (u >= 0) & (v >= 0) & (u + v <= 1) & (t >= 0) & (t <= 1)
    return p[hit]


def crossed(shape):
    """Crossings between places, split in the thumb web and everything else."""
    m, own = net(shape); x = crossings(m); z = zones(shape.layout)[own]; r = dict(web={}, other={}); c = m.triangles_center
    for (a, b), n in Counter((i, j) for i, j in x).items():
        k = ' / '.join(sorted((str(z[a]), str(z[b])))); mine = z[a] in WEB and z[b] in WEB and np.abs(c[a] - ROOT).max() > 4; part = r['web' if mine else 'other']; part[k] = part.get(k, 0) + n
    return r


def inner(shape):
    """The inner wall exactly as handcad.balanced makes it."""
    got = []; keep = K.solve_limits, K.solid
    try: K.solve_limits = lambda *a, **k: got.append(keep[0](*a, **k)) or got[-1]; K.solid = lambda cage, C, **k: C; K._offset(shape, shape.thickness)
    finally: K.solve_limits, K.solid = keep
    return dataclasses.replace(shape, control=got[-1])


def _reach(Q, T, tree):
    """Exact distance from points to the closest of 14 triangles."""
    t = T[tree.query(Q, k=14)[1]]; q = Q[:, None]; a, b, c = t[:, :, 0], t[:, :, 1], t[:, :, 2]; n = np.cross(b - a, c - a); n /= np.maximum(np.linalg.norm(n, axis=2), 1e-12)[..., None]; h = ((q - a) * n).sum(2); p = q - h[..., None] * n; over, best = np.ones(h.shape, bool), np.full(h.shape, 1e9)
    for u, v in ((a, b), (b, c), (c, a)): e = v - u; over &= (np.cross(e, p - u) * n).sum(2) >= 0; s = np.clip(((q - u) * e).sum(2) / np.maximum((e * e).sum(2), 1e-12), 0, 1); best = np.minimum(best, np.linalg.norm(q - u - s[..., None] * e, axis=2))
    return np.where(over, abs(h), best).min(1)


def _winding(P, T):
    a, b, c = (T[None, :, k] - P[:, None] for k in range(3)); x, y, z = (np.linalg.norm(v, axis=2) for v in (a, b, c)); return np.arctan2((a * np.cross(b, c)).sum(2), x * y * z + (a * b).sum(2) * z + (b * c).sum(2) * x + (c * a).sum(2) * y).sum(1) / (2 * np.pi)


def cover(shape, parts, box=AROUND):
    """Part -> least knit over it in mm. .60 is a full wall, below 0 the part is outside. Parts with more than 1.5 are left out."""
    m, _ = net(shape); T = m.triangles; c = m.triangles_center; tree = cKDTree(c); o = c.min(0) - 4; size = np.ceil(c.max(0) + 4 - o).astype(int); skin = np.zeros(size, bool)
    for v in (c, m.vertices, *((T[:, i] + T[:, i - 1]) / 2 for i in range(3))): skin[tuple((v - o).astype(int).T)] = True
    lab, _ = nd.label(~nd.binary_dilation(skin)); outside = lab == lab[0, 0, 0]; out = {}
    for n, (l, q) in parts.items():
        q = near(q, box)
        if not len(q): continue
        d = tree.query(q)[0]; far = outside[tuple(np.clip((q - o).astype(int), 0, size - 1).T)]
        if far.any(): i = np.flatnonzero(far)[d[far].argmax()]; out[n] = (-float(d[i]), q[i]); continue
        k = np.argsort(d)[:60]; k = k[d[k] < 3]
        if not len(k): continue
        e = _reach(q[k], T, tree); i = np.argsort(e)[:8]; i = i[e[i] < 1.5]
        if len(i): e = np.where(_winding(q[k[i]], T) > .5, e[i], -e[i]); j = e.argmin(); out[n] = (float(e[j]), q[k[i[j]]])
    return dict(sorted(((n, dict(mm=round(a, 2), at=np.round(p).astype(int).tolist())) for n, (a, p) in out.items()), key=lambda r: r[1]['mm']))


def stretch(shape, rest):
    """Largest stretch and area change over the moving patch, against the neutral skin."""
    lay = shape.layout; _, U, V = lay.cage.sampler(3); f = lambda C: np.stack([U @ C, V @ C], 1); a, b = (np.einsum('nik,njk->nij', f(C), f(C)) for C in (shape.control, rest)); e = np.sqrt(np.clip(np.linalg.eigvals(np.linalg.solve(b, a)).real, 0, None)); e = e[np.repeat(web.patch(lay, web.graph(lay))[0][np.asarray(lay.cage.quads)].any(1), 9)]
    return dict(zip(('half', 'p95', 'p99', 'most'), np.percentile(e.max(1), (50, 95, 99, 100)).round(2).tolist()), least_area=round(float(e.prod(1).min()), 2))


def ways(shape, m=4):
    """Shortest ways over the skin from the rigid thumb to the resting palm, in mm. No fabric can span them with less stretch.
    Faces are joined by their cage edges, so walls that touch are not a short cut."""
    lay = shape.layout; q = np.asarray(lay.cage.quads); u = np.linspace(0, 1, m + 1); k = np.stack([(1 - u)**3, 3 * u * (1 - u)**2, 3 * u * u * (1 - u), u**3], 1); P = np.einsum('ai,bj,fijc->fabc', k, k, (lay.cage.bezier @ shape.control).reshape(-1, 4, 4, 3)).reshape(-1, 3); key, idx, n = {}, np.zeros(len(P), int), (m + 1)**2
    side = lambda a, b, i: ('e', a, b, i) if a < b else ('e', b, a, m - i); corner = {(0, 0): 0, (m, 0): 1, (m, m): 2, (0, m): 3}
    for f, v in enumerate(q):
        for a in range(m + 1):
            for c in range(m + 1):
                j = corner.get((a, c)); name = ('v', v[j]) if j is not None else side(v[0], v[1], a) if c == 0 else side(v[1], v[2], c) if a == m else side(v[3], v[2], a) if c == m else side(v[0], v[3], c) if a == 0 else (f, a, c); idx[f * n + a * (m + 1) + c] = key.setdefault(name, len(key))
    V = np.zeros((len(key), 3)); V[idx] = P; g = np.arange(n).reshape(m + 1, m + 1); E = []
    for x, y in ((1, 0), (0, 1), (1, 1), (1, -1), (2, 1), (1, 2), (2, -1), (1, -2)): a, c = np.meshgrid(range(m + 1), range(m + 1), indexing='ij'); ok = (a + x <= m) & (c + y <= m) & (c + y >= 0); E.append(np.c_[g[a[ok], c[ok]], g[a[ok] + x, c[ok] + y]])
    I = np.unique(np.sort(idx[(np.arange(len(q))[:, None, None] * n + np.concatenate(E)).reshape(-1, 2)], 1), axis=0); G = sp.csr_matrix((np.maximum(np.linalg.norm(V[I[:, 0]] - V[I[:, 1]], axis=1), 1e-9), I.T), (len(V),) * 2)
    U, turn, _ = web.patch(lay, web.graph(lay)); rim = np.unique(q[U[q].any(1)]); base = rim[~U[rim] & ~turn[rim]]
    return dijkstra(G, directed=False, indices=[key['v', i] for i in lay.rings['thumb'][web.FIRST]])[:, [key['v', i] for i in base]]


def body(shape):
    """The knit as one hollow solid cut at the wrist, and its exported mesh."""
    from OCP.BRepMesh import BRepMesh_IncrementalMesh
    cage = shape.layout.cage; g = K._solid(K._wrist_cut(K._sheet(K.solid(cage, shape.control), K._offset(shape, shape.thickness)), RIG.hem)); h = g.copy(); BRepMesh_IncrementalMesh(h.wrapped, .018, False, .15, False); v, f = h.tessellate(.018, .15)
    m = trimesh.Trimesh(np.round([q.toTuple() for q in v], 6), f); m.update_faces(m.nondegenerate_faces(height=1e-7)); m.merge_vertices(); e, n = np.unique(np.sort(m.edges, axis=1), axis=0, return_counts=True); p = m.vertices[e[n != 2]].mean(1); skin, own = net(shape); at = zones(shape.layout)[own][cKDTree(skin.triangles_center).query(p)[1]] if len(p) else []
    where = Counter('ring and little root' if np.abs(q - ROOT).max() <= 4 else str(z) for q, z in zip(p, at)); return g, m, dict(valid=g.isValid(), closed=K._closed(g), wall_mm=round(2 * g.Volume() / g.Area(), 3), open_stl_edges=dict(where))


def measure(pose, solver, cache, solids=True):
    parts = hard(cache, pose); s = S.fit(RIG, pose) if solver == 'accepted' else web.fit(RIG, pose, parts); rest = S.fit(RIG, 'neutral'); c = cover(s, parts); w = ways(s) / ways(rest)
    r = dict(pose=pose, solver=solver, opposition=round(RIG.sk.pose(pose)['thumb_opposition'], 1), outer=crossed(s), inner=crossed(inner(s)), knit_over_parts_mm={n: v for n, v in c.items() if v['mm'] < .6}, stretch=stretch(s, rest.control), least_possible_stretch=round(float(w.max()), 2))
    if solids: _, _, r['solid'] = body(s)
    return s, parts, r


def main():
    a = argparse.ArgumentParser(); a.add_argument('poses', nargs='*'); a.add_argument('--cache', type=Path); a.add_argument('--out', type=Path, required=True); a.add_argument('--solver', choices=('web', 'accepted'), default='web'); a.add_argument('--join', action='store_true'); a = a.parse_args(); a.out.mkdir(parents=True, exist_ok=True)
    for p in a.poses:
        s, _, r = measure(p, a.solver, a.cache); np.savez(a.out / f'{a.solver}_{p}.npz', control=s.control); (a.out / f'{a.solver}_{p}.json').write_text(json.dumps(r, indent=1)); print(json.dumps(r))
    if a.join: (a.out / 'report.json').write_text(json.dumps([json.loads(f.read_text()) for f in sorted(a.out.glob('*_*.json'))], indent=1) + '\n')


if __name__ == '__main__': main()
