"""Expected wire shapes on the jig, without the two limit planes of the CAD solver.

routes.obstacles holds the wires behind a flat plane at each motor back. The
planes are space limits, not parts, and the jig has none, so they are left out
here. The elastic rod model has no friction, twist, set or gravity. Use it to compare
photos, not to approve a bend.

python -m qualification.thumb_wire_jig.predict --out DIR
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np

from qualification.thumb_wire_jig import jig
from slim.wiring import rod, routes, shapes

STEP = 4.


def outward(x, q):
    """How far wire surfaces stand out from each tap face."""
    T = np.linalg.inv(routes._relative(jig.JOINT, float(q)))
    y = x @ T[:3, :3].T + T[:3, 3]
    return [float(-v[..., 0].min() + routes.OD / 2 - jig.TOP) for v in (x, y)]


def row(x, q, residual=None):
    k = np.linalg.norm(rod.curvature(x), axis=2)
    w, i = np.unravel_index(k.argmax(), k.shape)
    a, b = outward(x, q)
    out = dict(radius=round(float(1 / k.max()), 2), wire=int(w) + 1, node=int(i) + 1,
               stands_out=[round(a, 2), round(b, 2)])
    return out if residual is None else {**out, 'residual': float(f'{residual:.0e}')}


def sweep(tol=1e-4):
    """There and back over the stops. Returns {direction: {angle: (shape, residual)}}."""
    name = jig.JOINT
    r = routes.route(name)
    h = np.array([routes.wire_length(name, r, o) for o in routes.OFFSETS]) / (shapes._data()[f'{name}.nodes'].shape[2] - 1)
    start = routes.start_strip(r)

    def solve(x, q):
        walls = [w for w in routes.obstacles(name, q) if not isinstance(w, rod.Wall)]
        return rod.relax(rod.pin(x, start, routes.ends(name, q, r), h), h, routes.OD, walls, 600, tol)

    grid = sorted({*np.arange(0., 65.1, STEP), *map(float, jig.STOPS)})
    # Settle once at 65, where the bend is firmest, so the start shape does not matter.
    x, last, out = shapes.crossing(name, 65.), 65., {}
    for _ in range(4):
        x, info = solve(x, last)
        if info['residual'] < 2 * tol:
            break
    for label, path in (('opening', grid[::-1]), ('closing', grid)):
        out[label] = {}
        for q in path:
            x, info = solve(routes.carry(x, name, last, q), q)
            last = q
            if q in jig.STOPS:
                out[label][q] = x, info['residual']
    return out


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--out', type=Path, required=True)
    a = p.parse_args()
    a.out.mkdir(parents=True, exist_ok=True)
    done = sweep()
    table = {d: {f'{q:g}': row(x, q, e) for q, (x, e) in sorted(v.items())} for d, v in done.items()}
    table['largest_difference_between_directions'] = {
        f'{q:g}': round(float(np.linalg.norm(done['opening'][q][0] - done['closing'][q][0], axis=2).max()), 2)
        for q in sorted(map(float, jig.STOPS))}
    table['cad_with_planes'] = {f'{q}': row(shapes.crossing(jig.JOINT, q), q) for q in sorted(jig.STOPS)}
    np.savez(a.out / 'predicted.npz', **{f'{d}_{q:g}': x for d, v in done.items() for q, (x, _) in v.items()})
    (a.out / 'predicted.json').write_text(json.dumps(table, indent=1) + '\n')
    for d, v in table.items():
        print(d, *(f'  {q}: {t}' for q, t in v.items()), sep='\n')
