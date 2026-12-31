"""Second opinion on the wire route. Elastic string pulled tight round the wheels, no tangents, wrap angles or wire law used.

The string is a chain of points in the finger plane. It shrinks, and points inside a wheel are pushed out radially.
Only wheel centres from the joint frames and the wheel radii go in, plus which side it starts on.
"""
import json
from pathlib import Path
import numpy as np
import a1_digit as A1, params as C, route as R
ROOT = Path(__file__).resolve().parents[1]


def string(d, q, s):
    """Closed form is avoided: minimise chain length by dynamic relaxation with projection."""
    F = A1.frames(d, (0, *q[1:])); L1, L2, _ = A1.DIGITS[d]['L']; r = C.radii(d); m = 1 if s == 'D' else -1
    yz = lambda l, y, z: (F[l]@[0, y, z, 1])[1:3]
    K = [((0., 0.), r[0]), (tuple(yz('middle', 0, 0)), r[1]), (tuple(yz('distal', 0, 0)), r[2])]
    a = np.radians(C.TIP_D_EXIT if s == 'D' else C.TIP_P_ANCHOR); end = yz('distal', C.TIP_R*np.sin(a), m*C.TIP_R*np.cos(a)); start = np.array([A1.SPREAD_Y, m*8.9])
    # loose starting loop, 15 percent bigger than each wheel, only the winding count is prescribed
    guess = [start]; h = np.radians([0, q[1], q[1]+q[2], q[1]+q[2]+q[3]])
    for i, (c, rr) in enumerate(K):
        t0, t1 = h[i], (h[i+1] if i < 2 else None)
        if s == 'D': u = np.linspace(t0, t1 if i < 2 else h[2] + q[3]*np.pi/180 + a, 60)
        else: u = np.linspace(np.pi + t0, np.pi + t1 - 2*np.pi if i < 2 else np.pi + h[3] - a, 240)
        guess += [np.array(c) + rr*1.15*np.array([np.sin(v), np.cos(v)]) for v in u]
    guess.append(end); p = np.array(guess); arc = np.r_[0, np.cumsum(np.linalg.norm(np.diff(p, axis=0), axis=1))]; n = 900
    g = np.linspace(0, arc[-1], n); x = np.c_[np.interp(g, arc, p[:, 0]), np.interp(g, arc, p[:, 1])]
    # each point may only ever touch the wheel it was wound on, so the overlapping full turn stays a full turn
    cut = [1]; k = 1
    for i in range(3): k += 60 if s == 'D' else 240; cut.append(k)
    idx = np.interp(g, arc, np.arange(len(p))); own = np.digitize(idx, [(cut[1]), (cut[2])])
    C0 = np.array([c for c, _ in K])[own]; R0 = np.array([rr for _, rr in K])[own]
    best = None
    for lam, its in ((1., 40000),):
        v = np.zeros_like(x)
        for j in range(its):
            f = np.zeros_like(x); f[1:-1] = x[2:] + x[:-2] - 2*x[1:-1]; v = .985*v + .25*f; v[[0, -1]] = 0; y = x + v
            e = y - C0; dist = np.linalg.norm(e, axis=1); hit = dist < R0; hit[[0, -1]] = False
            if hit.any(): nn = e[hit]/dist[hit, None]; y[hit] = C0[hit] + nn*R0[hit, None]; vn = (v[hit]*nn).sum(1); v[hit] -= np.minimum(vn, 0)[:, None]*nn
            x = y
    seg = np.linalg.norm(np.diff(x, axis=0), axis=1); on = np.abs(np.linalg.norm(x - C0, axis=1) - R0) < 1e-6
    return seg.sum(), x, on, own


if __name__ == '__main__':
    out = {}; poses = dict(neutral=(0, 0, 0, 0), curl=(0, 40, 55, 31), hook=(0, 0, 100, 60), fist=(0, 73, 96, 64), knuckle=(0, 90, 0, 0), limit=(0, 95, 110, 80))
    for d in ('index',):
        for s in 'DP':
            z = None
            for n, q in poses.items():
                L, x, on, own = string(d, q, s); law = R.length(d, q, s); z = z or (L, law)
                wrap = {}
                for i, w in enumerate(('MCP', 'PIP', 'DIP')):
                    mask = (own == i) & on
                    if mask.sum() > 1:
                        ds = np.linalg.norm(np.diff(x[mask], axis=0), axis=1)
                        wrap[w] = round(float(np.degrees(ds[ds < 2].sum()/C.radii(d)[i])), 1)
                    else:
                        wrap[w] = 0.0
                out[f'{d}/{s}/{n}'] = dict(string_mm=round(L, 3), route_mm=round(law, 3), change_string=round(L-z[0], 3), change_route=round(law-z[1], 3), wrap_deg=wrap, route_wrap={k: round(v, 1) for k, v in R.turns(d, q).items() if k[0] == s}); print(f'{d}/{s}/{n}', out[f'{d}/{s}/{n}'])
    (ROOT/'results'/'independent.json').write_text(json.dumps(out, indent=1))
