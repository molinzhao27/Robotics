"""How far out do the opposition wires stand if the solder joint under them is thinner?

Trial only. Every height is solved again as free wires, there and back, against the motor backs, the seats and the
real brace. No flat walls. TERM moves two things at once, the clamped wires and the face they rest on.

python -m qualification.opposition_termination.study --out DIR --case back050_t30_n44     # repeat until it says done
python -m qualification.opposition_termination.study --out DIR --report
"""
from __future__ import annotations

import argparse
import json
import time
from contextlib import contextmanager
from dataclasses import replace
from pathlib import Path

import numpy as np
from scipy.linalg import solveh_banded

from qualification.opposition_wire_jig import jig, predict
from slim.wiring import rod, routes, shapes

ROUTES = dict(candidate=jig.CANDIDATE, back050=replace(jig.CANDIDATE, back=.5))
ZONE, LANE_END = -routes.I['rear_keepout_x'][0], -routes.OUTER_X      # 11.25 and 10.85, distances behind the motor centre
DISC = 7.                                                             # radius of the reserved rear space, stack.tail_keepout
GRID = tuple(np.arange(-20., 85.1, 2.5))
ITERS, TOL = 4000, 1e-6


def parse(case):
    """back050_t30_n44, or back050_t50bare_n44 with the solder only under the clamp and the motor back bare."""
    name, t, n = case.split('_')
    return ROUTES[name], int(t[1:3]) / 100, t.endswith('bare'), int(n[1:])


@contextmanager
def height(term):
    keep = routes.TERM, routes.WIRE_X
    routes.TERM, routes.WIRE_X = term, -(routes.REAR + term + routes.OD / 2)
    try:
        yield
    finally:
        routes.TERM, routes.WIRE_X = keep


def solids(q, bare):
    out = predict.solids(q)
    if bare:
        out[:2] = [rod.Can(w.frame, -routes.REAR, w.x1, w.radius) for w in out[:2]]
    return out


def relax(x, h, od, walls, iters, tol):
    """rod.relax with the same energy, damping and stop rule. Only the linear solve differs: nodes touch nearby nodes
    alone, so numbered along the wires the matrix is a narrow band."""
    x = np.array(x, float)[None]
    W, N = x.shape[1:3]
    turn = np.arange(W * (N - 4) * 3).reshape(W, N - 4, 3).transpose(1, 0, 2).ravel()
    h, mu = np.asarray(h, float)[None], 1e-2
    E, g, A = rod._assemble(x, h, od, walls)
    for _ in range(iters):
        if np.abs(g).max() <= tol or mu > 1e9:
            break
        M = A[0][np.ix_(turn, turn)]
        i, j = np.nonzero(M)
        keep = j >= i
        i, j = i[keep], j[keep]
        wide = int((j - i).max())
        band = np.zeros((wide + 1, len(M)))
        band[wide + i - j, j] = M[i, j]
        band[wide] += mu
        dx = np.empty(len(M))
        dx[turn] = solveh_banded(band, -g[0][turn], check_finite=False)
        dx *= min(1., .4 / max(np.abs(dx).max(), 1e-12))
        y = x.copy()
        y[:, :, 2:-2] += dx.reshape(1, W, N - 4, 3)
        E1, g1, A1 = rod._assemble(y, h, od, walls)
        if E1[0] <= E[0] + 1e-12:
            x, E, g, A, mu = y, E1, g1, A1, max(mu / 3, 1e-6)
        else:
            mu *= 5
    return x[0], dict(energy=float(E[0]), residual=float(np.abs(g).max()))


def order():
    """Neutral, out to -20, then closing and opening."""
    return ([('walk', q) for q in GRID if q <= 0][::-1] + [('closing', q) for q in GRID]
            + [('opening', q) for q in GRID[::-1]])


def finer(x, nodes):
    s, t = np.linspace(0, 1, nodes), np.linspace(0, 1, x.shape[1])
    return np.array([[np.interp(s, t, w[:, k]) for k in range(3)] for w in x]).transpose(0, 2, 1)


def advance(folder, case, budget):
    """Carry on from the last saved pose until the time is up."""
    r, term, bare, nodes = parse(case)
    file, stop = folder / f'{case}.npz', time.time() + budget
    done = dict(np.load(file)) if file.exists() else {}
    first = shapes.crossing(jig.JOINT, 0.)            # read at the real height, the stored shapes are stamped with it
    with height(term):
        def solve(x, q, r):
            h = np.array([routes.wire_length(jig.JOINT, r, o) for o in routes.OFFSETS]) / (nodes - 1)
            x = rod.pin(x, routes.start_strip(r), routes.ends(jig.JOINT, q, r), h)
            return relax(x, h, routes.OD, solids(q, bare), ITERS, TOL)
        last = None
        for label, q in order():
            key = f'{label}_{q:g}'
            if key not in done:
                if time.time() > stop:
                    break
                coarse = folder / f'{case[:-2]}44.npz'
                if last is None and nodes != 44 and coarse.exists():
                    x, info = solve(finer(np.load(coarse)['walk_0'], nodes), q, r)
                elif last is None:
                    x, a = finer(first, nodes), routes.route(jig.JOINT)
                    for t in np.linspace(0, 1, 7):
                        mix = routes.Route(*(u + t * (v - u) for u, v in zip(vars(a).values(), vars(r).values())))
                        x, info = solve(x, q, mix)
                else:
                    x, info = solve(routes.carry(done[last[0]], jig.JOINT, last[1], q), q, r)
                done[key], done[f'e_{key}'] = x, info['residual']
                np.savez(file, **done)
            last = key, q
        else:
            return True, len(done) // 2
    return False, len(done) // 2


def along(x, k=12):
    """Points along the straight pieces between nodes, clamped ends left out."""
    s = np.linspace(0, 1, k, endpoint=False)[None, None, :, None]
    return (x[:, 1:-2, None] * (1 - s) + x[:, 2:-1, None] * s).reshape(-1, 3)


def measure(x, q, term, bare=False):
    """Distances behind each motor centre, not above the solder, so different heights compare directly."""
    k = np.linalg.norm(rod.curvature(x), axis=2)
    T = np.linalg.inv(routes._relative(jig.JOINT, float(q)))
    p = along(x)
    out, rho, disc = [], [], []
    for v, n in ((p, x), (p @ T[:3, :3].T + T[:3, 3], x @ T[:3, :3].T + T[:3, 3])):
        i = n.reshape(-1, 3)[:, 0].argmin()
        out.append(float(-n[..., 0].min() + routes.OD / 2))
        rho.append(float(np.hypot(*n.reshape(-1, 3)[i, 1:])))
        near = np.hypot(v[:, 1], v[:, 2]) <= DISC
        disc.append(float(-v[near, 0].min() + routes.OD / 2))
    cans = [w for w in predict.solids(q) if isinstance(w, rod.Can)][:2]
    face = min(float(rod.Can(w.frame, -(routes.REAR + (0 if bare else term)), w.x1, w.radius).gap(p)[0].min()) for w in cans)
    metal = min(float(rod.Can(w.frame, -routes.REAR, w.x1, w.radius).gap(p)[0].min()) for w in cans)
    return dict(out=out, rho=rho, disc=disc, radius=float(1 / k.max()), brace=float(predict.brace_box().gap(p)[0].min() - routes.OD / 2),
                cut=face - routes.OD / 2, motor=metal - routes.OD / 2, wires=rod.spacing(x) - routes.OD)


def table(folder, case):
    _, term, bare, _ = parse(case)
    data = np.load(folder / f'{case}.npz')
    return {d: {q: measure(data[f'{d}_{q:g}'], q, term, bare) | dict(residual=float(data[f'e_{d}_{q:g}']))
                for q in GRID if f'{d}_{q:g}' in data} for d in ('closing', 'opening')}, data


def summary(folder, case):
    t, data = table(folder, case)
    r, term, bare, nodes = parse(case)
    rows = [(d, q, m) for d, v in t.items() for q, m in v.items()]
    both = [q for q in t['closing'] if q in t['opening']]
    worst = lambda f, best=min: (lambda m: (round(f(m[2]), 3), m[1]))(best(rows, key=lambda m: f(m[2])))
    over = lambda s, lim: [q for q in t['closing'] if max(v[q]['out'][s] for v in t.values() if q in v) > lim]
    with height(term):
        cut = [round(float(routes.wire_length(jig.JOINT, r, o)), 2) for o in routes.OFFSETS]
    return dict(
        complete=len(both) == len(GRID), back=r.back, term=term, bare=bare, nodes=nodes, free_lengths=cut,
        furthest_out=dict(fixed=worst(lambda m: m['out'][0], max), moving=worst(lambda m: m['out'][1], max)),
        furthest_out_within_disc=dict(fixed=worst(lambda m: m['disc'][0], max), moving=worst(lambda m: m['disc'][1], max)),
        clamped_jacket=round(routes.REAR + term + routes.OD, 3),
        over_10_85=dict(fixed=over(0, LANE_END), moving=over(1, LANE_END)),
        over_11_25=dict(fixed=over(0, ZONE), moving=over(1, ZONE)),
        radius=worst(lambda m: m['radius']), brace_gap=worst(lambda m: m['brace']),
        bare_motor_gap=worst(lambda m: m['motor']), cuts_into_face=worst(lambda m: m['cut']),
        wire_gap=worst(lambda m: m['wires']), residual=max(m['residual'] for *_, m in rows),
        largest_difference_between_directions=round(max(
            (float(np.linalg.norm(data[f'closing_{q:g}'] - data[f'opening_{q:g}'], axis=2).max()) for q in both), default=np.nan), 4))


def spot(folder, name, term, q, nodes, source, route=None, bare=False, iters=ITERS, tol=TOL):
    """One pose at another number of nodes or another route, started from a finished sweep."""
    r = route or ROUTES[name]
    with height(term):
        x = finer(np.load(folder / f'{source}.npz')[f'closing_{q:g}'], nodes)
        h = np.array([routes.wire_length(jig.JOINT, r, o) for o in routes.OFFSETS]) / (nodes - 1)
        x = rod.pin(x, routes.start_strip(r), routes.ends(jig.JOINT, q, r), h)
        x, info = relax(x, h, routes.OD, solids(q, bare), iters, tol)
    return measure(x, q, term, bare) | dict(residual=info['residual'])


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--out', type=Path, required=True)
    p.add_argument('--case')
    p.add_argument('--seconds', type=float, default=50.)
    p.add_argument('--report', action='store_true')
    a = p.parse_args()
    a.out.mkdir(parents=True, exist_ok=True)
    if a.case:
        t0 = time.time()
        full, n = advance(a.out, a.case, a.seconds)
        print(a.case, 'done' if full else 'more to do', n, 'poses', f'{time.time() - t0:.0f} s')
    if a.report:
        got = {f.stem: summary(a.out, f.stem) for f in sorted(a.out.glob('*_n*.npz'))}
        (a.out / 'summary.json').write_text(json.dumps(got, indent=1) + '\n')
        for k, v in got.items():
            print(k, json.dumps(v))
