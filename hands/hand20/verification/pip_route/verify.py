"""Full checks of a PIP layout set held in memory. One small piece per call.

python -m verification.pip_route.verify travel --set best --nodes 87 --out DIR   # whole travel, bends and gaps
python -m verification.pip_route.verify glove  --set best --out DIR              # Seam knit left in named poses
python -m verification.pip_route.verify bound --out DIR                         # most knit any flat row can leave
python -m verification.pip_route.verify kick   --set best --out DIR              # pushed out of plane, cut errors
python -m verification.pip_route.verify parts  --out DIR                         # build finger solids once
python -m verification.pip_route.verify cad    --set best --out DIR              # exact gaps to rigid solids
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np

from slim import profile
from slim.wiring import check, rod, routes, shapes
from verification.pip_route import layout as L
from verification.pip_route.skin import Glove, world
from verification.pip_route.stability import stiffness

SETS = Path(__file__).with_name('candidates.json')
CUTS = {'even': np.zeros(4), 'longer first': np.array([.1, -.1, .1, -.1]), 'shorter first': np.array([-.1, .1, -.1, .1])}


def load(name):
    """digit -> Route."""
    if name in L.ROUTES:
        return dict.fromkeys(L.DIGITS, L.ROUTES[name])
    d = json.loads(SETS.read_text())[name]
    return {k: routes.Route(*(d.get(k) or d['all'])) for k in L.DIGITS}


def travel(r, digit, a):
    """Released solver, released stopping rule, whole travel."""
    n = f'{digit}_pip'
    s = routes.solve(n, r, nodes=a.nodes, step=a.step)
    h, X = s['lengths'] / (a.nodes - 1), {q: x for q, (x, _) in s['shapes'].items()}
    m = routes.measure(n, s)
    flat = {q: stiffness(x, h) for q, x in X.items()}
    q = min(flat, key=flat.get)
    return dict(digit=digit, nodes=a.nodes, R=round(m['min_radius'], 3), at=round(m['at'], 1), residual=m['residual'],
                wire_gap=round(m['wire_gap'], 4), obstacle_gap=round(m['obstacle_gap'], 4), outward=round(routes.WIRE_X - m['outward_x'], 4),
                stiffness=round(flat[q] * 1e4, 2), stiffness_at=round(q, 1), lengths=[round(v, 2) for v in m['lengths']],
                foil=round(L.foil(r), 3), strips=round(L.strips(r), 3), own=round(min(L.own(x, r, n, q) for q, x in X.items()), 3),
                mcp=round(min(L.segments_gap(x, L.mcp_wires(digit)) for x in X.values()) - routes.OD, 3))


def glove(r, digit, a):
    """Smallest knit left over each wire. Skins must have been sampled by skin.py."""
    n, out = f'{digit}_pip', {}
    s = routes.solve(n, r, nodes=a.nodes, step=a.step)
    h, X = s['lengths'] / (a.nodes - 1), {q: x for q, (x, _) in s['shapes'].items()}
    for path in sorted(a.out.glob('skin_*.npz')):
        p = path.stem[5:]
        q = float(profile.pose(p)[n])
        near = min(X, key=lambda v: abs(v - q))
        x = rod.pin(routes.carry(X[near], n, near, q), routes.start_strip(r), routes.ends(n, q, r), h)
        x, _ = rod.relax(x, h, routes.OD, routes.obstacles(n, q), routes.DEFAULT_ITERS, routes.DEFAULT_TOL)
        left, full = Glove(path).left(world(x, n, p))
        i = int(left.argmin())
        out[p] = dict(left=round(float(left[i]), 3), full=round(float(full[i]), 2), wire=i // a.nodes,
                      at=[round(float(v), 1) for v in x.reshape(-1, 3)[i]], wires=[round(float(v), 2) for v in left.reshape(4, -1).min(1)])
    return dict(digit=digit, poses=out)


def bound(r, digit, a):
    """Most knit any flat four-wire row can leave, whatever its route.

    Every route has to cross each line y = const between the motors. The four wires sit at least one
    jacket apart along that line, so the best row is a slide over the knit left at the wire plane.
    """
    n, out, z = f'{digit}_pip', {}, np.arange(-9., 9.01, .1)
    k = int(np.floor(routes.OD / .1))                        # rounds the spacing down, which only raises the bound
    for path in sorted(a.out.glob('skin_*.npz')):
        p = path.stem[5:]
        # Lines every route must cross: past the first foil and before the second one at this angle.
        far = routes._relative(n, float(profile.pose(p)[n]))[1, 3] - L.TAP_R
        y = np.arange(L.TAP_R, far + .01, .25)
        if not len(y):
            continue
        grid = np.stack([np.full(len(y) * len(z), routes.WIRE_X), np.repeat(y, len(z)), np.tile(z, len(y))], 1)
        v = Glove(path).left(world(grid, n, p))[0].reshape(len(y), -1)
        row = np.minimum.reduce([v[:, i * k: v.shape[1] - (3 - i) * k] for i in range(4)]).max(1)
        out[p] = dict(most=round(float(row.min()), 3), at_y=float(y[row.argmin()]))
    return dict(digit=digit, poses=out)


def kick(r, digit, a, push=.05):
    """Follow the travel with a small random push off the flat plane at every step, even and miscut lengths."""
    n, out, s = f'{digit}_pip', {}, routes.start_strip(r)
    x0 = L.follow(n, r, [55.], a.nodes, 400, 1e-5)[55.][0]
    for label, cut in CUTS.items():
        h, rng, rows = (L.lengths(n, r) + cut) / (a.nodes - 1), np.random.default_rng(0), {}
        for branch in ((55., 70., 80., 90., 100., 110.), (40., 20., 0.)):
            x, last = x0, 55.
            for q in branch:
                x = routes.carry(x, n, last, q)
                x[..., 0] += push * np.sin(np.linspace(0, np.pi, a.nodes)) * rng.normal(size=(4, 1))
                x, i = rod.relax(rod.pin(x, s, routes.ends(n, q, r), h), h, routes.OD, routes.obstacles(n, q), 2000, 1e-5)
                last, rows[q] = q, (float(routes.WIRE_X - x[..., 0].min()), L.radius(x), i['residual'])
        w = max(rows, key=lambda q: rows[q][0])
        out[label] = dict(outward=round(rows[w][0], 3), at=w, outward_to_100=round(max(v[0] for q, v in rows.items() if q <= 100), 3),
                          R=round(min(v[1] for v in rows.values()), 2), residual=max(v[2] for v in rows.values()))
    return dict(digit=digit, cuts=out)


def parts(a):
    from importlib import import_module
    for m in ('fingers', 'drives'):
        folder, rows = a.out / 'parts' / m, []
        folder.mkdir(parents=True, exist_ok=True)
        for i, p in enumerate(import_module(f'slim.{m}').build()):
            p.shape.exportBrep(str(folder / f'{i}.brep'))
            rows.append(dict(name=p.name, link=p.link, file=f'{m}/{i}.brep'))
        (folder / 'index.json').write_text(json.dumps(rows))
        print(m, len(rows))


def cad(r, digit, a):
    """Exact wire centreline to solid distance less the radius, every solid within 1.2 mm."""
    import cadquery as cq
    from OCP.BRepExtrema import BRepExtrema_DistShapeShape
    from handcad.core import place
    n, best = f'{digit}_pip', {}
    s = routes.solve(n, r, nodes=a.nodes, step=a.step)
    solids = [p for f in (a.out / 'parts').glob('*/index.json') for p in json.loads(f.read_text()) if p['link'].startswith(digit)]
    solids = [(p, cq.Shape.importBrep(str(a.out / 'parts' / p['file']))) for p in solids]
    for q, (x, _) in s['shapes'].items():
        F, D = profile.drive_frame(n, {n: q}), profile.delta({n: q})
        x = shapes._tails(x) @ F[:3, :3].T + F[:3, 3]
        lo, hi, wire = x.min((0, 1)) - 1.6, x.max((0, 1)) + 1.6, None
        for p, shape in solids:
            shape = place(shape, D[p['link']])
            b = shape.BoundingBox()
            if (np.array([b.xmin, b.ymin, b.zmin]) > hi).any() or (np.array([b.xmax, b.ymax, b.zmax]) < lo).any():
                continue
            wire = wire or check._curves(x)
            g = BRepExtrema_DistShapeShape(wire.wrapped, shape.wrapped).Value() - routes.OD / 2
            if g < best.get(p['name'], (1.2,))[0]:
                best[p['name']] = (round(float(g), 3), round(q, 1))
    return dict(digit=digit, closest=sorted([*v, k] for k, v in best.items())[:6])


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('piece', choices=('travel', 'glove', 'bound', 'kick', 'parts', 'cad'))
    p.add_argument('--set', default='route172')
    p.add_argument('--digits', nargs='+', default=L.DIGITS)
    p.add_argument('--nodes', type=int, default=44)
    p.add_argument('--step', type=float, default=8.)
    p.add_argument('--out', type=Path, required=True)
    a = p.parse_args()
    if a.piece == 'parts':
        return parts(a)
    for d in a.digits:
        row = dict(set=a.set, piece=a.piece, **globals()[a.piece](load(a.set)[d], d, a))
        with (a.out / 'verify.jsonl').open('a') as f:
            f.write(json.dumps(row) + '\n')
        print(json.dumps(row), flush=True)


if __name__ == '__main__':
    main()
