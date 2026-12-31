"""Small route changes that lower the furthest point of a thin wire on both sides at once. A coarse search, trial only.

Each round nudges one setting at a time, solves the rods again, and takes the best step the slopes allow inside a small
box. The moving end stays at the released y and z. The bend may not get tighter than --floor, and the brace
gap may not fall below BRACE. Confirm with wire_od.

python -m qualification.opposition_termination.center --out DIR --od 0.406 --floor 6.3      # repeat for more rounds
"""
from __future__ import annotations

import argparse
import json
import time
from dataclasses import replace
from pathlib import Path

import numpy as np
from scipy.optimize import linprog

from qualification.opposition_termination import wire_od as w
from slim.wiring import feeds, routes

STEP = dict(exit=2., back=.3, side=.15, enter=2., slack=.15)
LIMIT = dict(exit=(-9.15, 20.85), back=(-1.5, 3.93), side=(-1., 1.), enter=(-97.77, -47.77), slack=(3., 5.))
POSES = dict(full=(-20., -12.5, 0., 10., 20., 35., 67.5, 77.5, 85.), reserved=(-17.5, -10., 0., 10., 20., 35., 67.5, 77.5))
BRACE = .6                                                            # the wire model of the hand keeps 0.55


def strips_ok(r):
    """The rows stay inside the joint disc and clear of the row beside them, as in slim's own tests."""
    o, i = routes.out_strip(r), routes.in_strip(r)
    beside = routes.box_gap(feeds.base_box('thumb'), o), routes.box_gap(i, routes.out_strip(routes.route(w.CMC)))
    edge = max(np.linalg.norm(routes.corners(b), axis=1).max() for b in (o, i))
    return min(beside) > .3 and edge < 7.65


def look(shapes, r, od, poses):
    """Per pose: how far out at both motors, the sharpest curvature, minus the brace gap, and the leftover force."""
    out, rows = {}, []
    for q in poses:
        out[q], m = w.spot(shapes[q], w.OPP, r, od, q, 44, iters=250, tol=1e-4)
        rows.append([*m['out'], 1 / m['radius'], -m['brace'], m['residual']])
    return out, np.array(rows)


def score(m, floor):
    """Worst height, plus a stiff price for a bend tighter than the floor or a brace gap below BRACE."""
    return m[:, :2].max() + 5 * max(m[:, 2].max() - 1 / floor, 0) + 3 * max(m[:, 3].max() + BRACE, 0)


def show(m):
    return f"{m[:, 0].max():.3f} {m[:, 1].max():.3f} R {1 / m[:, 2].max():.2f} brace {-m[:, 3].max():.2f} res {m[:, 4].max():.0e}"


def step(m, J, r, box, floor):
    """Best step the slopes allow. The two spare unknowns let it start from a place that breaks a rule."""
    n, k = len(STEP), len(m)
    A = np.c_[J, np.zeros((4 * k, 3))]
    A[:2 * k, n], A[2 * k:3 * k, n + 1], A[3 * k:, n + 2] = -1, -1, -1
    now = m[:, :4].T.ravel()
    b = np.r_[-now[:2 * k], 1 / floor - now[2 * k:3 * k], -BRACE - now[3 * k:]]
    room = [(max(LIMIT[s][0] - getattr(r, s), -4 * box * STEP[s]), min(LIMIT[s][1] - getattr(r, s), 4 * box * STEP[s])) for s in STEP]
    s = linprog([0] * n + [1, 5, 3], A_ub=A, b_ub=b, bounds=room + [(None, None), (0, None), (0, None)])
    return replace(r, **{s_: round(float(getattr(r, s_) + v), 3) for s_, v in zip(STEP, s.x)})


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--out', type=Path, required=True)
    p.add_argument('--od', type=float, default=.406)
    p.add_argument('--aim', choices=tuple(POSES), default='full')
    p.add_argument('--floor', type=float, default=6.3, help='tightest bend allowed, the 0.63 control gives 6.25 with 44 points')
    p.add_argument('--start', nargs=5, type=float, metavar=tuple(STEP), help='another place to begin')
    p.add_argument('--shapes', default='back050', help='finished sweep that gives the first shapes')
    p.add_argument('--tag', default='')
    p.add_argument('--seconds', type=float, default=46.)
    a = p.parse_args()
    f = a.out / f'center_{a.aim}_od{a.od * 1000:.0f}{a.tag}.json'
    poses, stop, store = POSES[a.aim], time.time() + a.seconds, f.with_suffix('.npz')
    first = vars(replace(w.BACK, **dict(zip(STEP, a.start or []))))
    log = json.loads(f.read_text()) if f.exists() else dict(route=first, box=1., floor=a.floor, brace=BRACE, rounds=[])
    r = routes.Route(**log['route'])
    if store.exists():
        x = dict(zip(poses, np.load(store)['x']))
    else:
        d = np.load(w.file(a.out, a.shapes, a.od, 44))
        x = {q: d[f'closing_{q:g}'] for q in poses}
    x, m = look(x, r, a.od, poses)
    print('from', show(m))
    while time.time() < stop - 18 and log['box'] >= .05:
        J = np.array([(look(x, replace(r, **{n: getattr(r, n) + s}), a.od, poses)[1] - m)[:, :4].T.ravel() / s for n, s in STEP.items()]).T
        while log['box'] >= .05 and time.time() < stop:
            new = step(m, J, r, log['box'], a.floor)
            y, k = look(x, new, a.od, poses)
            better = score(k, a.floor) < score(m, a.floor) - 1e-3 and k[:, 4].max() < 2e-3 and strips_ok(new)
            print('take' if better else 'skip', show(k), f"box {log['box']:.2f}", list(vars(new).values()), flush=True)
            if better:
                r, x, m = new, y, k
                log['rounds'].append(dict(route=vars(r), result=show(k)))
                break
            log['box'] /= 2
        log['route'] = vars(r)
        f.write_text(json.dumps(log, indent=1) + '\n')
        np.savez(store, x=np.stack([x[q] for q in poses]))
    if log['box'] < .05:
        print('settled')
