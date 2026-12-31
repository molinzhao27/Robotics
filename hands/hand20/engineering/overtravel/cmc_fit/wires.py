"""CMC wires at the new stops, with and without the solver's two free-standing walls.

python -m engineering.overtravel.cmc_fit.wires --walls no --out wires_free.json --shapes wires_free.npz

The released wire solution keeps the four CMC wires between two flat walls behind the two
motors (`routes.OUTER_X`). No part of the hand is there. `--walls no` takes them away and
leaves only real solids: both motors and both seat plates. Nothing in slim/wiring changes.
Radii are of the solver's centre line, not of the exported CAD tubes. No flex life.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np

from engineering.overtravel.cmc_fit import clip as K
from slim.wiring import rod, routes, shapes

START = 25.                         # stored shape well clear of both ends
ANGLES = {'back': (10., 0., -10., -15., -15.5, -16., -16.5, -17., -18., -20.),
          'bend': (25., 35., 45., 57., 63., 65., 65.5, 66., 66.5, 67., 68., 70.),
          # Back again from each end, to see whether the wires remember where they came from.
          'return_from_back': (-20., 0., 25.), 'return_from_bend': (70., 45., 25.)}


def solids(q):
    return [o for o in routes.obstacles(K.JOINT, q) if not isinstance(o, rod.Wall)]


def travel(angles, walls: bool, sub=2.5):
    name = K.JOINT
    r, around = routes.route(name), (lambda q: routes.obstacles(name, q)) if walls else solids
    x, last, out = shapes.crossing(name, START).copy(), START, []
    length = np.array([routes.wire_length(name, r, o) for o in routes.OFFSETS])
    h, start = length / (x.shape[1] - 1), routes.start_strip(r)
    x, _ = rod.relax(rod.pin(x, start, routes.ends(name, START, r), h), h, routes.OD, around(START), 600, 1e-5)
    for target in angles:
        if target == last:
            x, info = rod.relax(x, h, routes.OD, around(last), 2000, 1e-6)
        for q in np.linspace(last, target, max(1, int(np.ceil(abs(target - last) / sub))) + 1)[1:]:
            x = rod.pin(routes.carry(x, name, last, q), start, routes.ends(name, q, r), h)
            x, info = rod.relax(x, h, routes.OD, around(q), 400, 1e-5)
            last = q
        k = np.linalg.norm(rod.curvature(x), axis=2)
        gap = min(w.gap(x[:, 2:-2].reshape(-1, 3))[0].min() for w in solids(last)) - routes.OD / 2
        over = max(-(w.gap(x.reshape(-1, 3))[0].min() - routes.OD / 2) for w in routes.obstacles(name, last) if isinstance(w, rod.Wall))
        err = abs(np.linalg.norm(np.diff(x, axis=1), axis=2).sum(1) / length - 1).max()
        out.append(({'deg': float(last), 'radius_mm': round(float(1 / k.max()), 2), 'solid_gap_mm': round(float(gap), 3),
                     'past_the_wall_mm': round(max(float(over), 0.), 2), 'length_error': float(f'{err:.0e}'),
                     'residual': float(f"{info['residual']:.0e}")}, x.copy()))
    return out


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--walls', choices=('yes', 'no'), required=True)
    p.add_argument('--out', type=Path, required=True)
    p.add_argument('--shapes', type=Path)
    a = p.parse_args()
    out, keep = {'solver_walls': a.walls}, {}
    for side, q in ANGLES.items():
        rows = travel(q, a.walls == 'yes')
        out[side] = [r for r, _ in rows]
        keep |= {f'{side}:{r["deg"]:g}': x for r, x in rows}
        print(side, *[json.dumps(r) for r, _ in rows], sep='\n  ', flush=True)
    a.out.write_text(json.dumps(out, indent=1) + '\n')
    if a.shapes:
        np.savez(a.shapes, **keep)


if __name__ == '__main__':
    main()
