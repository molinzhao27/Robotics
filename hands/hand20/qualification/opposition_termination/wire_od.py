"""How far out do the wires stand if they are thinner? Trial only, one crossing at a time.

The 0.50 mm solder disc, motor backs, seats and brace stay as they are, and there are no flat walls. The diameter
changes the wire's own thickness, the height of its clamped axis at both motors, and every contact.

python -m qualification.opposition_termination.wire_od --out DIR --od 0.406 --nodes 44       # repeat until it says done
python -m qualification.opposition_termination.wire_od --out DIR --report
"""
from __future__ import annotations

import argparse
import json
import time
from contextlib import contextmanager
from dataclasses import replace
from pathlib import Path

import numpy as np

from qualification.opposition_termination import study
from qualification.opposition_wire_jig import jig, predict
from slim.wiring import rod, routes, shapes

OPP, CMC = 'thumb_opposition', 'thumb_cmc'
BACK = study.ROUTES['back050']
LONG = routes.Route(12.49, 2.35, -.39, -3.92, 4.78, -72.03, 4.19, -.02)      # center.py, full travel, 0.406 wire
SHORT = routes.Route(6.02, 1.78, -.04, -3.92, 4.78, -74.69, 4.06, -.02)      # center.py, reserved travel, 0.406 wire, gentler near tie
DOUBLE = routes.Route(8.54, 2.08, -.17, -3.92, 4.78, -75.69, 4.32, -.02)     # an earlier try, kept because it has two shapes
ROUTES = dict(back050=(OPP, BACK), long=(OPP, LONG), short=(OPP, SHORT), double=(OPP, DOUBLE),
              cmc=(CMC, routes.route(CMC)))
FACE = routes.REAR + routes.TERM                                      # 10.05, the solder disc
RESERVED = (-17.5, 77.5)                                              # opposition travel with 2.5 and 7.5 degrees held back


@contextmanager
def wire(od):
    keep = routes.OD, routes.WIRE_X
    routes.OD, routes.WIRE_X = od, -(FACE + od / 2)
    try:
        yield
    finally:
        routes.OD, routes.WIRE_X = keep


def grid(joint):
    lo, hi = routes.following(joint)[0].limits
    return np.arange(lo, hi + .1, 2.5)


def solids(joint, q):
    """Motors with full solder discs, both seats and, for opposition, the brace at its true size."""
    cans = [w for w in routes.obstacles(joint, q) if isinstance(w, rod.Can)]
    return cans + ([predict.brace_box()] if joint == OPP else [])


def solve(x, joint, q, r, trim=0., iters=study.ITERS, tol=study.TOL):
    h = np.array([routes.wire_length(joint, r, o) + trim for o in routes.OFFSETS]) / (x.shape[1] - 1)
    x = rod.pin(x.copy(), routes.start_strip(r), routes.ends(joint, q, r), h)
    return study.relax(x, h, routes.OD, solids(joint, q), iters, tol)


def order(joint):
    g = grid(joint)
    return [('walk', q) for q in g if q <= 0][::-1] + [('closing', q) for q in g] + [('opening', q) for q in g[::-1]]


def file(folder, name, od, nodes, trim=0.):
    return folder / f'{name}_od{od * 1000:.0f}{f"_trim{trim:+.1f}" if trim else ""}_n{nodes}.npz'


def advance(folder, name, od, nodes, budget, trim=0.):
    """Carry on from the last saved pose until the time is up. Fine wires start from the finished coarse ones."""
    joint, r = ROUTES[name]
    f, stop = file(folder, name, od, nodes, trim), time.time() + budget
    done = dict(np.load(f)) if f.exists() else {}
    first, coarse = shapes.crossing(joint, 0.), file(folder, name, od, 44, trim)
    last = None
    with wire(od):
        for label, q in order(joint):
            key = f'{label}_{q:g}'
            if key not in done:
                if time.time() > stop:
                    return False, len(done) // 2
                if last is not None:
                    x, info = solve(routes.carry(done[last[0]], joint, last[1], q), joint, q, r, trim)
                elif nodes != 44:
                    x, info = solve(study.finer(np.load(coarse)['walk_0'], nodes), joint, q, r, trim)
                else:
                    x, a = first, routes.route(joint)
                    for t in np.linspace(0, 1, 7):
                        mix = routes.Route(*(u + t * (v - u) for u, v in zip(vars(a).values(), vars(r).values())))
                        x, info = solve(x, joint, q, mix, trim * t)
                done[key], done[f'e_{key}'] = x, info['residual']
                np.savez(f, **done)
            last = key, q
    return True, len(done) // 2


def measure(x, joint, q):
    """mm behind each motor centre to the outside of this wire. `cut` is how far it sinks into a solid between points."""
    k = 1 / np.maximum(np.linalg.norm(rod.curvature(x), axis=2), 1e-9)
    T = np.linalg.inv(routes._relative(joint, float(q)))
    p, near = study.along(x), []
    out = [float(-(v[..., 0]).min() + routes.OD / 2) for v in (x, x @ T[:3, :3].T + T[:3, 3])]
    for v in (p, p @ T[:3, :3].T + T[:3, 3]):
        i = np.hypot(v[:, 1], v[:, 2]) <= study.DISC
        near.append(float(-v[i, 0].min() + routes.OD / 2))
    s = solids(joint, q)
    gap = [float(w.gap(p)[0].min()) - routes.OD / 2 for w in s]
    metal = min(float(rod.Can(w.frame, -routes.REAR, w.x1, w.radius).gap(p)[0].min()) for w in s[:2]) - routes.OD / 2
    return dict(out=out, disc=near, radius=float(k.min()), end_radius=[float(k[:, :3].min()), float(k[:, -3:].min())],
                cut=min(gap[:2]), seat=min(gap[2:4]), brace=gap[4] if joint == OPP else None, metal=metal,
                wires=rod.spacing(x) - routes.OD)


def table(folder, name, od, nodes, trim=0.):
    joint, data = ROUTES[name][0], np.load(file(folder, name, od, nodes, trim))
    with wire(od):
        t = {d: {float(q): measure(data[f'{d}_{q:g}'], joint, q) | dict(residual=float(data[f'e_{d}_{q:g}']))
                 for q in grid(joint) if f'{d}_{q:g}' in data} for d in ('closing', 'opening')}
    both = [q for q in t['closing'] if q in t['opening']]
    turn = max((float(np.linalg.norm(data[f'closing_{q:g}'] - data[f'opening_{q:g}'], axis=2).max()) for q in both), default=np.nan)
    return t, turn, len(both) == len(grid(joint))


def worst(t, span=(-1e9, 1e9)):
    rows = [(q, m) for v in t.values() for q, m in v.items() if span[0] <= q <= span[1]]
    pick = lambda f, best: (lambda z: [round(f(z[1]), 3), z[0]])(best(rows, key=lambda z: f(z[1])))
    out = {k: [pick(lambda m, i=i: m[k][i], max) for i in (0, 1)] for k in ('out', 'disc')}
    out |= {k: pick(lambda m: m[k], min) for k in ('radius', 'cut', 'metal', 'wires', 'seat')}
    out['end_radius'] = [pick(lambda m, i=i: m['end_radius'][i], min) for i in (0, 1)]
    if rows[0][1]['brace'] is not None:
        out['brace'] = pick(lambda m: m['brace'], min)
    over = lambda lim: [sum(max(v[q]['out'][i] for v in t.values() if q in v) > lim for q in t['closing'] if span[0] <= q <= span[1]) for i in (0, 1)]
    return out | dict(over_10_85=over(study.LANE_END), over_11_25=over(study.ZONE), poses=len({q for q, _ in rows}),
                      residual=max(m['residual'] for _, m in rows))


def summary(folder):
    got = {}
    for f in sorted(folder.glob('*_od*_n*.npz')):
        name, od, *mid, n = f.stem.split('_')
        od, trim = int(od[2:]) / 1000, float(mid[0][4:]) if mid else 0.
        t, turn, full = table(folder, name, od, int(n[1:]), trim)
        got[f.stem] = dict(complete=full, od=od, trim=trim, nodes=int(n[1:]), two_way=round(turn, 4), full=worst(t))
        if ROUTES[name][0] == OPP:
            got[f.stem]['reserved'] = worst(t, RESERVED)
    return got


def spot(x, joint, r, od, q, nodes, trim=0., **how):
    with wire(od):
        x, info = solve(study.finer(x, nodes), joint, q, r, trim, **how)
        return x, measure(x, joint, q) | dict(residual=info['residual'])


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--out', type=Path, required=True)
    p.add_argument('--route', choices=tuple(ROUTES), default='back050')
    p.add_argument('--od', type=float)
    p.add_argument('--nodes', type=int, default=44)
    p.add_argument('--trim', type=float, default=0.)
    p.add_argument('--seconds', type=float, default=46.)
    p.add_argument('--report', action='store_true')
    a = p.parse_args()
    a.out.mkdir(parents=True, exist_ok=True)
    if a.od:
        t0 = time.time()
        full, n = advance(a.out, a.route, a.od, a.nodes, a.seconds, a.trim)
        print(a.route, a.od, a.nodes, a.trim, 'done' if full else 'more to do', n, 'poses', f'{time.time() - t0:.0f} s')
    if a.report:
        (a.out / 'summary.json').write_text(json.dumps(summary(a.out), indent=1) + '\n')
