"""Search thumb bases for a shallower thenar that still pinches four fingers.

Boxes bound the hard parts, 17 mm spheres stand in for covered fingertips.
A solution here is a candidate for solid CAD, not a clearance proof.
Run from the HAND20 root: python -m slim.architecture.thumb_study [jobs]
"""
from __future__ import annotations

import json
import sys
from itertools import product
from multiprocessing import Pool

import numpy as np
from scipy.optimize import least_squares

from slim import profile as P

LO, HI = P.drive_stack()
TIP_R = 8.5
REACH = {  # Personal thumb tip landmarks
    'spread': (-85.93, 110.89, -22.01), 'rest': (-45.66, 116.30, -52.01),
    'straight': (-57.09, 116.37, -50.73)}


def _box(x, y, z):
    a = np.array([x, y, z], float)
    return a.mean(1), np.ptp(a, axis=1) / 2


DRIVE = [_box((LO, HI), (-8, 8), (-8, 8)), _box((-1.75, 2.65), (-8.9, 8.9), (-8.9, 8.9))]


def _link(span, stop=9.5):
    return _box((-5, HI), (min(8.5, span - stop - 1), span - stop), (-5, 5))


# Palm structure. Base drives, a floor under them, and a thin mid palm.
def palm_boxes(mid_z=-10.5):
    out = []
    for f in P.FINGERS:
        T = P.drive_frame(f'{f}_spread')
        out += [(T, *b) for b in (_box((LO - 1.6, HI), (-8.9, 8.9), (-8.9, 8.9)),)]
    out.append((np.eye(4), *_box((-20, 42), (2, 50), (mid_z, 14))))
    out.append((np.eye(4), *_box((-30, 30), (-20, 4), (-13.5, 13.5))))
    return out


def thumb_frames(t, q):
    F = P._transform(t['opposition'], P._Z, t['yaw']) @ P._transform(axis=P._Y, angle=t['tilt'])
    base = F @ P._transform(axis=P._Y, angle=90.)
    a, b, c = t['lengths']
    F = F @ P._transform(axis=(0, 0, -1.), angle=q[0])
    out = [base]
    for off, roll, ang in ((t['cmc_offset'], 0, q[1]), ((0, a, 0), t['roll'], q[2]), ((0, b, 0), 0, q[3])):
        F = F @ P._transform(off, P._Y, roll)
        out.append(F)
        F = F @ P._transform(axis=(-1., 0, 0), angle=ang)
    return out, F


def finger_frames(f, q):
    pose = dict(zip((f'{f}_{s}' for s in ('spread', 'mcp', 'pip', 'dip')), q))
    S = [P.drive_frame(k, pose) for k in pose]
    return S, P.frames(pose)[f'{f}_dip']


def boxes(S, last, lens):
    a, b, c = lens
    out = [(T, *x) for T in S[1:] for x in DRIVE]
    for T, U, span in ((S[1], S[2], a), (S[2], S[3], b)):
        L = np.eye(4)
        y = U[:3, 3] - T[:3, 3]
        y /= np.linalg.norm(y)
        x = U[:3, 0] - (U[:3, 0] @ y) * y
        L[:3, 0] = x / np.linalg.norm(x)
        L[:3, 1], L[:3, 3] = y, T[:3, 3]
        L[:3, 2] = np.cross(L[:3, 0], y)
        out.append((L, *_link(span)))
    tip = (last, *_box((-7, 7), (12, c - 2), (-5.4, 5)))
    return out, tip


def sat(A, B):
    """Lower bounds on the separation of every box pair, len(A) x len(B)."""
    def unpack(items):
        T = np.array([t for t, _, _ in items])
        c = T[:, :3, 3] + np.einsum('nij,nj->ni', T[:, :3, :3], np.array([o for _, o, _ in items]))
        return T[:, :3, :3].transpose(0, 2, 1), c, np.array([h for _, _, h in items])
    Ra, ca, ha = unpack(A)
    Rb, cb, hb = unpack(B)
    n, m = len(A), len(B)
    a = np.broadcast_to(Ra[:, None], (n, m, 3, 3))
    b = np.broadcast_to(Rb[None], (n, m, 3, 3))
    x = np.cross(a[:, :, :, None], b[:, :, None]).reshape(n, m, 9, 3)
    N = np.concatenate((a, b, x), 2)
    L = np.linalg.norm(N, axis=-1)
    flat = L < 1e-6
    N = N / np.where(flat, 1, L)[..., None]
    d = abs(np.einsum('nmki,nmi->nmk', N, ca[:, None] - cb[None]))
    r = np.einsum('nmkj,nj->nmk', abs(np.einsum('nmki,nji->nmkj', N, Ra)), ha)
    r += np.einsum('nmkj,mj->nmk', abs(np.einsum('nmki,mji->nmkj', N, Rb)), hb)
    return np.where(flat, -np.inf, d - r).max(2)


def pad(T, length):
    return (T @ (0, length - TIP_R, 0, 1))[:3], T[:3, :3] @ np.array([0, 1, -1]) / np.sqrt(2)


PALM = palm_boxes()


def evaluate(t, f, q):
    lf, lt = P.lengths(f), t['lengths']
    Sf, Ff = finger_frames(f, q[:4])
    St, Ft = thumb_frames(t, q[4:])
    bf, tf = boxes(Sf, Ff, lf)
    bt, tt = boxes(St, Ft, lt)
    g = sat([*bt, tt], [*bf, tf])
    # Tip cores included. Pads meet through the soft layer, never core to core.
    w = sat([*bt, tt], PALM)
    (ca, na), (cb, nb) = pad(Ff, lf[2]), pad(Ft, lt[2])
    d = cb - ca
    dist = np.linalg.norm(d)
    u = d / (dist + 1e-9)
    ang = np.degrees(np.arccos(np.clip([u @ na, -u @ nb], -1, 1)))
    return g, w, dist, ang


def solve(job):
    key, t, f, starts = job
    rng = np.random.default_rng(5)
    lim = [P._BY_NAME[f'{f}_{s}'].limits for s in ('spread', 'mcp', 'pip', 'dip')]
    lim[0] = {'index': (-15, .5), 'little': (0, 16)}.get(f, (-.5, .5))
    lim += [P.CONFIG['thumb_limits'][s] for s in ('opposition', 'cmc', 'mcp', 'ip')]
    lo, hi = np.array(lim, float).T
    mid = np.clip([0, 45, 45, 25, 40, 15, 25, 20], lo + .01, hi - .01)

    def res(q):
        g, w, dist, ang = evaluate(t, f, q)
        return np.r_[3 * (dist - 2 * TIP_R), ang / 20, np.maximum(0, .8 - g).ravel(),
                     np.maximum(0, .8 - w).ravel(), (q - mid) / 90]

    best = None
    for _ in range(starts):
        x = np.clip(mid + rng.normal(0, 25, 8), lo + .01, hi - .01)
        s = least_squares(res, x, bounds=(lo, hi), max_nfev=40)
        g, w, dist, ang = evaluate(t, f, s.x)
        row = dict(gap=float(g.min()), palm=float(w.min()), err=float(abs(dist - 2 * TIP_R)),
                   pad=float(ang.max()), q=s.x.round(1).tolist())
        row['ok'] = row['gap'] > .4 and row['palm'] > .4 and row['err'] < .5
        rank = (not row['ok'], -min(row['gap'], row['palm'], .4), row['pad'])
        if best is None or rank < best[0]:
            best = rank, row
    return key, f, best[1]


def reach(t):
    lo, hi = np.array([P.CONFIG['thumb_limits'][s] for s in ('opposition', 'cmc', 'mcp', 'ip')], float).T
    out = {}
    for name, target in REACH.items():
        def res(q):
            St, Ft = thumb_frames(t, q)
            bt, tt = boxes(St, Ft, t['lengths'])
            w = sat([*bt, tt], PALM)
            return np.r_[(Ft @ (0, t['lengths'][2], 0, 1))[:3] - target,
                         np.maximum(0, .6 - w).ravel(), (q - [10, 10, 25, 20]) / 300]
        fits = [least_squares(res, np.clip(x, lo + .1, hi - .1), bounds=(lo, hi))
                for x in ([0, 0, 20, 15], [20, 20, 30, 20], [40, 30, 10, 10])]
        s = min(fits, key=lambda s: s.cost)
        St, Ft = thumb_frames(t, s.x)
        bt, tt = boxes(St, Ft, t['lengths'])
        corners = np.array(list(product((-1, 1), repeat=3)))
        low = min((T[:3, 3] + (o + corners * h) @ T[:3, :3].T)[:, 2].min() for T, o, h in bt[:2])
        out[name] = dict(err=float(np.linalg.norm(res(s.x)[:3])), palm=float(sat([*bt, tt], PALM).min()),
                         low=float(low), q=s.x.round(2).tolist())
    return out


def candidate(**kw):
    t = dict(P.CONFIG['digits']['thumb'])
    drop = kw.pop('drop', None)
    t.update(kw)
    if drop is not None:
        t['cmc_offset'] = [0, 24, -drop]
    return t


def run(cases, jobs=6, starts=10):
    work = [(k, t, f, starts) for k, t in cases.items() for f in P.FINGERS]
    with Pool(jobs) as pool:
        rows = pool.map(solve, work, chunksize=1)
        fits = dict(zip(cases, pool.map(reach, cases.values())))
    return {k: dict(pinch={f: r for q, f, r in rows if q == k}, reach=fits[k]) for k in cases}


def show(result):
    for k, r in result.items():
        n = sum(x['ok'] for x in r['pinch'].values())
        print(f"{k:28s} pinches {n}/4 ", ' '.join(
            f"{f[0]}:{'ok' if x['ok'] else '--'} g{x['gap']:.1f} p{x['palm']:.1f} pad{x['pad']:.0f}"
            for f, x in r['pinch'].items()), '| reach', ' '.join(
            f"{x['err']:.1f}@{x['low']:.0f}" for x in r['reach'].values()), flush=True)


if __name__ == '__main__':
    grid = {}
    for tilt, drop, z in product((0, 20, 35), (0, 8, 15, 23), (-4,)):
        grid[f'tilt{tilt} drop{drop} z{z}'] = candidate(
            tilt=float(tilt), drop=drop, opposition=[-34, 21, z])
    show(run(grid, int(sys.argv[1]) if len(sys.argv) > 1 else 6))
