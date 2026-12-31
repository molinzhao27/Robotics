"""Expected wire shapes on the jig, there and back over the whole travel.

The CAD solver holds these wires behind a flat plane at each motor back and
0.55 mm off the brace. The planes are space limits, not parts, so they are left
out, and the wires may touch the printed brace. Solved as tightly as route168
(4000 rounds, 1e-6). The elastic rod model has no friction, twist, set or gravity. Compare photos with it, do not approve a bend.

python -m qualification.opposition_wire_jig.predict --dress candidate --out DIR     # also legacy
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np

from qualification.opposition_wire_jig import jig
from slim.profile import drive_frame
from slim.wiring import rod, routes, shapes

NODES, TOL, ITERS = 44, 1e-6, 4000


def brace_box():
    F, lo, hi = routes._brace()
    g = routes.BRACE_GAP
    return rod.Box(np.linalg.inv(drive_frame(jig.JOINT)) @ F, (lo[0], lo[1], lo[2] + g), (hi[0] - g, 0., hi[2] - g))


def solids(q):
    """Motor backs and seats from the CAD solver, and the brace at its true size."""
    return [w for w in routes.obstacles(jig.JOINT, q) if isinstance(w, rod.Can)] + [brace_box()]


def row(x, q, residual):
    k = np.linalg.norm(rod.curvature(x), axis=2)
    w, i = np.unravel_index(k.argmax(), k.shape)
    T = np.linalg.inv(routes._relative(jig.JOINT, float(q)))
    y = x @ T[:3, :3].T + T[:3, 3]
    out = [round(float(-v[..., 0].min() + routes.OD / 2 - jig.TOP), 2) for v in (x, y)]
    gap = float(brace_box().gap(x[:, 2:-2].reshape(-1, 3))[0].min() - routes.OD / 2)
    return dict(radius=round(float(1 / k.max()), 2), wire=int(w) + 1, node=int(i) + 1, stands_out=out,
                brace_gap=round(gap, 2) + 0., residual=float(f'{residual:.0e}'))


def sweep(dress):
    r = jig.route(dress)
    h = jig.lengths(dress)[0] / (NODES - 1)
    start = routes.start_strip(r)

    def solve(x, q):
        x, info = rod.relax(rod.pin(x, start, routes.ends(jig.JOINT, q, r), h), h, routes.OD, solids(q), ITERS, TOL)
        return x, info['residual']

    # Start at neutral, 0 degrees. Move gently from the stored shape to these headings and lengths.
    x, a, z = shapes.crossing(jig.JOINT, 0.), routes.route(jig.JOINT), r
    for t in np.linspace(0, 1, 7):
        r = routes.Route(*(u + t * (v - u) for u, v in zip(vars(a).values(), vars(z).values())))
        start = routes.start_strip(r)
        h = np.array([routes.wire_length(jig.JOINT, r, o) for o in routes.OFFSETS]) / (NODES - 1)
        x, _ = solve(x, 0.)
    grid = sorted({*np.arange(-20., 85.1, 5.), 72.5, 77.5, 82.5})
    out, last = {'closing': {}, 'opening': {}}, 0.
    for q in grid[:4][::-1]:                      # first walk to the far end
        x, _ = solve(routes.carry(x, jig.JOINT, last, q), q)
        last = q
    for label, path in (('closing', grid), ('opening', grid[::-1])):
        for q in path:
            x, e = solve(routes.carry(x, jig.JOINT, last, q), q)
            last = q
            out[label][q] = x, e
    return out


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--dress', choices=tuple(jig.ROUTES), required=True)
    p.add_argument('--out', type=Path, required=True)
    a = p.parse_args()
    a.out.mkdir(parents=True, exist_ok=True)
    done = sweep(a.dress)
    table = {d: {f'{q:g}': row(x, q, e) for q, (x, e) in sorted(v.items())} for d, v in done.items()}
    table['largest_difference_between_directions'] = round(max(
        float(np.linalg.norm(done['closing'][q][0] - done['opening'][q][0], axis=2).max()) for q in done['closing']), 2)
    np.savez(a.out / f'predicted_{a.dress}.npz', **{f'{d}_{q:g}': x for d, v in done.items() for q, (x, _) in v.items()})
    (a.out / f'predicted_{a.dress}.json').write_text(json.dumps(table, indent=1) + '\n')
    print(a.dress, *(f'  {d} {q:>5} {t}' for d in ('closing', 'opening') for q, t in table[d].items()),
          table['largest_difference_between_directions'], sep='\n')
