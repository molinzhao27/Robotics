"""Is there a thumb_cmc wire layout that stays in the 1.70 mm rear zone with nothing holding it?

Trial layouts live in memory only. slim.wiring.routes is not changed.

python -m verification.cmc_equilibrium.layout search --out DIR     # wires one at a time, coarse, many layouts
python -m verification.cmc_equilibrium.layout check --out DIR      # best ones, four wires, 44 nodes
"""
from __future__ import annotations

import argparse
import json
import time
from dataclasses import replace
from pathlib import Path

import numpy as np

from slim.wiring import rod, routes
from verification.cmc_equilibrium import solve as S

LO, HI = routes.following(S.NAME)[0].limits
BASE = routes.route(S.NAME)
SPAN = dict(exit=35., back=1.0, side=1.5, y=1.5, z=1.5, enter=35.)      # how far a layout may move from the release


def _held(ends, sign):
    """Points along the clamped and soldered part of four wires on one motor back, in its Y Z plane."""
    k = np.linspace(0, routes.CLAMP + routes.LAND, 12)
    return np.concatenate([(p + sign * k[:, None] * t)[:, 1:] for p, t in ends])


def clamps(r):
    """Room for the clamps: furthest wire edge from the motor axis, and gap to the other loom's clamps."""
    before = routes.route('thumb_opposition')        # arrives on the same back as this crossing leaves
    after = routes.route('thumb_mcp')                # leaves from the back this crossing arrives on
    leave, arrive = _held(routes.start_strip(r), -1), _held(routes.strip(r.y, r.z, r.enter), 1)
    pairs = ((leave, _held(routes.strip(before.y, before.z, before.enter), 1)), (arrive, _held(routes.start_strip(after), -1)))
    gap = min(np.linalg.norm(u[:, None] - v[None], axis=2).min() for u, v in pairs) - S.OD
    return float(np.linalg.norm(np.concatenate((leave, arrive)), axis=1).max() + S.OD / 2), float(gap)


REACH, ROOM = clamps(BASE)


def inside(r):
    """No worse than the release on either count."""
    reach, gap = clamps(r)
    return reach <= max(REACH, 7.95) and gap >= min(ROOM, .3)


def row(r, nodes=22, angles=(-15., 5., 25., 45., 65.), iters=150):
    """All four wires, each on its own and without the limit planes. Spacing shows where they would push."""
    n, h = routes.WIRES, S.lengths(r=r)[:, None] / (nodes - 1)
    s, x, last, over, R, space, ok = routes.start_strip(r), None, None, -np.inf, np.inf, np.inf, True
    for q in angles:
        e = routes.ends(S.NAME, q, r)
        x = (np.stack([rod.seed(s[i], e[i], h[i, 0] * (nodes - 1), nodes) for i in range(n)]) if x is None
             else routes.carry(x, S.NAME, last, q))
        x = rod.pin(x, s, e, h[:, 0])
        y, _, res = rod.relax_many(x[:, None], h, S.OD, S.obstacles(q, planes=False), iters, 1e-4)
        x, last = y[:, 0], q
        ok &= res.max() <= 1e-2
        over, R, space = max(over, S.zone(x, q)['past_zone']), min(R, S.radius(x)['R']), min(space, rod.spacing(x))
    return dict(past_zone=float(over), R=float(R), spacing=float(space), settled=bool(ok))


def bundle(r, nodes=26, angles=(-15., 5., 25., 45., 65.), keep=False, **kw):
    """Four wires in contact, without the limit planes. Starts as a flat layer at the first angle."""
    q, L = angles[0], routes.wire_length(S.NAME, r)
    s, e = routes.start_strip(r), routes.ends(S.NAME, q, r)
    c = rod.seed(routes.start_strip(r, [0.])[0], routes.ends(S.NAME, q, r, [0.])[0], L, nodes)[None]
    c, _ = rod.relax(rod.pin(c, routes.start_strip(r, [0.]), routes.ends(S.NAME, q, r, [0.]), np.array([L / (nodes - 1)])),
                     np.array([L / (nodes - 1)]), S.OD, S.obstacles(q, planes=False))
    x, info = S.settle(S.resample(routes.nest(c[0], s, e)[0], nodes), q, planes=False, r=r, **kw)
    out = [(x, info)]
    for a, b in zip(angles, angles[1:]):
        x, info = S.settle(routes.carry(x, S.NAME, a, b), b, planes=False, r=r, **kw)
        out.append((x, info))
    row = dict(past_zone=max(i['past_zone'] for _, i in out), R=min(i['R'] for _, i in out), settled=all(i['settled'] for _, i in out))
    return (row, out) if keep else row


def four(a):
    """Take the best single-wire layouts to four wires and tune them there, slack across the row included."""
    path = a.out / 'layout_four.json'
    rows = json.loads(path.read_text()) if path.exists() else []
    rng, t0 = np.random.default_rng(100 + len(rows)), time.time()
    score = lambda m: max(m['past_zone'], -.1) + max(0., a.floor - m['R']) + 9. * (not m['settled'])
    one = sorted(json.loads((a.out / 'layout_search.json').read_text()), key=lambda m: score(m) + 2 * max(0., S.OD - m['spacing']))[:12]
    while time.time() - t0 < a.seconds:
        if len(rows) < 12:
            r = routes.Route(**one[len(rows)]['route'])
        else:
            top = sorted(rows, key=score)[:5]
            r, size = routes.Route(**top[rng.integers(len(top))]['route']), rng.choice([.15, .05])
            step = {k: float(getattr(r, k) + size * w * rng.uniform(-1, 1)) for k, w in SPAN.items()}
            r = replace(r, **step, slack=float(abs(r.slack + size * 2 * rng.normal()) + .02), skew=float(r.skew + size * 2 * rng.normal()))
        if inside(r):
            rows.append(dict(route=vars(r), **bundle(r, tol=1e-4, limit=1500)))
    path.write_text(json.dumps(rows))
    print(len(rows), 'four-wire layouts')
    for m in sorted(rows, key=score)[:5]:
        print(f"past zone {m['past_zone']:+.3f} R {m['R']:.2f} settled {m['settled']}", {k: round(v, 2) for k, v in m['route'].items()})


def search(a):
    """Random search that closes in on the best layout. Overshoot first, then radius down to a floor."""
    path = a.out / 'layout_search.json'
    rows = json.loads(path.read_text()) if path.exists() else []
    rng, t0 = np.random.default_rng(len(rows) + a.seed), time.time()
    score = lambda m: (max(m['past_zone'], -.1) + max(0., a.floor - m['R']) + 2 * max(0., S.OD - m['spacing'])
                       + 9. * (not m['settled']))
    if not rows:
        rows.append(dict(route=vars(BASE), **row(BASE)))
    while time.time() - t0 < a.seconds:
        top = sorted(rows, key=score)[:6]
        wide = rng.random() < .35 or len(rows) < 25
        r = BASE if wide else routes.Route(**top[rng.integers(len(top))]['route'])
        size = 1. if wide else rng.choice([.3, .1, .03])
        step = {k: float(getattr(r, k) + size * w * rng.uniform(-1, 1)) for k, w in SPAN.items()}
        slack = float(rng.uniform(.1, 6.) if wide else abs(r.slack + 2 * size * rng.normal()) + .02)
        r = replace(r, **step, slack=slack, skew=float(rng.uniform(-1, 1.5) if wide else r.skew + size * rng.normal()))
        if inside(r):
            rows.append(dict(route=vars(r), **row(r)))
    path.write_text(json.dumps(rows))
    print(f'clamp reach {REACH:.2f}, gap to other clamps {ROOM:.2f}')
    print(len(rows), 'layouts tried. Release:', {k: round(rows[0][k], 3) for k in ('past_zone', 'R', 'spacing')})
    for m in sorted(rows, key=score)[:5]:
        print(f"past zone {m['past_zone']:+.3f} R {m['R']:.2f} spacing {m['spacing']:.2f}", {k: round(v, 2) for k, v in m['route'].items()})


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('piece', choices=('search', 'four'))
    p.add_argument('--seconds', type=float, default=45)
    p.add_argument('--seed', type=int, default=0)
    p.add_argument('--floor', type=float, default=5.5, help='centreline radius the search tries to keep, mm')
    p.add_argument('--out', type=Path, required=True)
    a = p.parse_args()
    globals()[a.piece](a)
