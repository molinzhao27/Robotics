"""Room under the skin for the flap, and how the skin moves across the cuts between poses.

    python -m engineering.pearl_opening.room solve POSE --cages DIR          one pose, one to three minutes
    python -m engineering.pearl_opening.room measure --cages DIR --mechanism mechanism.pkl --out room.json

The skin of every pose is solved on the same net, so a point of the neutral skin can be followed into the other poses.
`mechanism.pkl` is the cache of qualification.cuff_release.check: the bare mechanism as triangles, without covers.
"""
from __future__ import annotations
import argparse, json, pickle
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree
from . import skin as S

POSES = ('neutral', 'rest', 'hero', 'open', 'spread', 'personal')
UNDER, OVER = 6., 4.5            # the flap reaches this far under the palm side of a cut, and is bonded this far on the back side


def solve(pose, folder):
    from handcad import organic as P
    from slim import organic
    c, C, s = P.control(organic.hand(), pose); np.savez(Path(folder) / f'{pose}.npz', quads=c.quads, n=c.n, C=C, short=s.report['envelope_shortfall_mm'])


def inside(folder, pose, m=12):
    """Points of the inner skin on a regular net, (patch, u, v, xyz). Same place in the array, same place on the skin."""
    from handcad import organic as P
    from handcad.organic_surface import Cage
    d = np.load(Path(folder) / f'{pose}.npz'); b = (Cage(d['quads'], int(d['n'])).bezier @ d['C']).reshape(-1, 4, 4, 3); n = len(b); half = (n - (P.LIP_ROWS + 1) * P.LOOP) // 2; k = (len(P.LIP_RISE) - 1) * P.LOOP
    u = np.linspace(0, 1, m + 1); B = np.stack([(1 - u)**3, 3 * u * (1 - u)**2, 3 * u * u * (1 - u), u**3], 1); return np.einsum('ai,bj,fijk->fabk', B, B, b[np.r_[half:2 * half, n - k:n]])


def dots(v, f, h=.35):
    """Points on triangles, no farther than about h apart."""
    T = v[f]; L = np.linalg.norm(T - np.roll(T, 1, 1), axis=2).max(1); out = [v]
    for n in range(1, 60):
        t = T[(L > h * n) & ((L <= h * (n + 1)) | (n == 59))]
        if len(t): m = n + 1; i, j = np.meshgrid(range(m + 1), range(m + 1)); q = i + j <= m; out.append(np.einsum('ab,nbc->nac', np.c_[i[q], j[q], m - i[q] - j[q]] / m, t).reshape(-1, 3))
    return np.concatenate(out)


def least(folder, parts, top=56.):
    """Smallest distance to the mechanism and collar over all poses, for points of the inner skin near the cuts."""
    from qualification.cuff_release import collar as C, flex as F
    from slim import profile
    g = inside(folder, 'neutral').reshape(-1, 3); near = np.flatnonzero((g[:, 1] > S.HEM) & (g[:, 1] < top) & (((g[:, 0] > 24)) | (g[:, 0] < -26))); F0 = profile.frames('neutral'); k = F.mesh(C.collar(), .03); fixed = dots(k.vertices, k.faces); clouds = {}
    for n, (link, v, f) in parts.items():
        if v[:, 1].min() < top + 25: p = dots(v, f); clouds.setdefault(link, []).append((n, p[p[:, 1] < top + 25]))
    r, who = np.full(len(near), np.inf), np.full(len(near), '', object)
    for pose in POSES:
        q = inside(folder, pose).reshape(-1, 3)[near]; Fp = profile.frames(pose); P, N = [fixed], [np.full(len(fixed), 'collar', object)]
        for link, rows in clouds.items():
            M = Fp[link] @ np.linalg.inv(F0[link])
            for n, p in rows: P.append(p @ M[:3, :3].T + M[:3, 3]); N.append(np.full(len(p), f'{n} ({pose})', object))
        d, i = cKDTree(np.concatenate(P)).query(q); b = d < r; r[b] = d[b]; who[b] = np.concatenate(N)[i[b]]
    return g[near], r, who


def under_flap(g, r, who, side, top, start=9.5, patch=4.5):
    """Least room under the flap in steps of Y, from its arm-side end to the end of the patch beyond the hole."""
    rows = []
    for y in np.arange(start, top + patch, 2.):
        z = S.z_cut(side, y); k = np.flatnonzero((g[:, 0] * S.SIGN[side] > 0) & (abs(g[:, 1] - y) < 1.3) & (g[:, 2] > z - UNDER) & (g[:, 2] < z + OVER)); i = k[r[k].argmin()]; rows.append(dict(y=float(y), room_mm=round(float(r[i]), 2), part=str(who[i]), at=g[i].round(1).tolist()))
    return rows


def moves(folder, heights=(0., 10., 20., 30., 40.), width=6.):
    """What each pose does to the skin at the cuts: change of girth of the same ring of skin, and of the strip `width` each side of a cut."""
    G = {p: inside(folder, p, 6) for p in POSES}; g = G['neutral']; idx = np.arange(g[..., 0].size).reshape(g.shape[:3]); quad = np.stack([idx[:, :-1, :-1], idx[:, 1:, :-1], idx[:, 1:, 1:], idx[:, :-1, 1:]], -1).reshape(-1, 4); tri = np.concatenate([quad[:, [0, 1, 2]], quad[:, [0, 2, 3]]]); V = g.reshape(-1, 3); out = []
    for y in heights:
        h = V[tri][:, :, 1] - y - 1e-6; k = np.flatnonzero((h.min(1) < 0) & (h.max(1) > 0) & (V[tri][:, :, 0].max(1) < 70)); ends = []
        for a, b in ((0, 1), (1, 2), (2, 0)):
            c = h[k, a] * h[k, b] < 0; w = np.where(c, h[k, a] / np.where(c, h[k, a] - h[k, b], 1), np.nan); ends.append((tri[k, a], tri[k, b], w))
        def segs(P):
            e = np.stack([P[a] * (1 - w)[:, None] + P[b] * w[:, None] for a, b, w in ends], 1); ok = ~np.isnan(e[:, :, 0]); return np.stack([e[i][ok[i]][:2] for i in range(len(e))])
        s0 = segs(V); L0 = np.linalg.norm(s0[:, 0] - s0[:, 1], axis=1); mid = s0.mean(1); row = dict(y=y, girth={}, thumb={}, little={}); near = {s: (mid[:, 0] * S.SIGN[s] > 20) & (abs(mid[:, 2] - S.z_cut(s, y)) < width) for s in ('thumb', 'little')}
        for p in POSES[1:]:
            q = segs(G[p].reshape(-1, 3)); L = np.linalg.norm(q[:, 0] - q[:, 1], axis=1); row['girth'][p] = round(100 * float(L.sum() / L0.sum() - 1), 1)
            for s, m in near.items(): row[s][p] = round(100 * float(L[m].sum() / L0[m].sum() - 1), 1)
        out.append(row)
    return out


def measure(folder, mechanism, tops=((40., 40.), (45., 45.))):
    parts = pickle.loads(Path(mechanism).read_bytes())['parts']; g, r, who = least(folder, parts); flap = {}
    for t, l in tops: flap[f'thumb Y {t:g}'] = under_flap(g, r, who, 'thumb', t); flap[f'little Y {l:g}'] = under_flap(g, r, who, 'little', l)
    return dict(mechanism_parts=len(parts), flap=flap, moves_pct=moves(folder))


def main():
    a = argparse.ArgumentParser(description=__doc__); a.add_argument('what', choices=('solve', 'measure')); a.add_argument('pose', nargs='?'); a.add_argument('--cages', required=True); a.add_argument('--mechanism'); a.add_argument('--out'); o = a.parse_args()
    if o.what == 'solve': solve(o.pose, o.cages)
    else: Path(o.out).write_text(json.dumps(measure(o.cages, o.mechanism), indent=1) + '\n')


if __name__ == '__main__': main()
