"""How the solved wires behave past the joint limits.

python -m engineering.overtravel.wires --out wires.json [--joints middle_pip ...] [--reach 45]

1. Slack. The straight distance between the clamps never reaches the wire length.
2. Shape. The released solution is carried past each limit in small steps with
   the same rod solver, which gives the bend radius at every angle.

This is geometry of ideal wires. It says nothing about flex life.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np

from engineering.overtravel import limiter as L
from slim.wiring import rod, routes, shapes


def slack(name: str, reach: float = 120.) -> dict:
    """Smallest spare length, as a share of the wire, up to `reach` past each limit."""
    r = routes.route(name)
    lo, hi = L.LIMITS[name]
    start = routes.start_strip(r)
    length = np.array([routes.wire_length(name, r, o) for o in routes.OFFSETS])
    out = {}
    for side, q0 in ((-1, lo), (1, hi)):
        spare = [min(1 - np.linalg.norm(p[0] - s[0]) / n for p, s, n in zip(routes.ends(name, q0 + side * e, r), start, length))
                 for e in np.arange(0, reach + .1, 2.)]
        out['back' if side < 0 else 'bend'] = round(float(min(spare)), 3)
    return out


def carry_past(name: str, side: int, reach: float, step: float = 2.5) -> list[dict]:
    r = routes.route(name)
    q0 = L.LIMITS[name][0 if side < 0 else 1]
    x = shapes._data()[f'{name}.nodes'][0 if side < 0 else -1].copy()
    length = np.array([routes.wire_length(name, r, o) for o in routes.OFFSETS])
    h, start, last, rows = length / (x.shape[1] - 1), routes.start_strip(r), q0, []
    for e in np.arange(0, reach + .1, step):
        q = q0 + side * e
        x = rod.pin(routes.carry(x, name, last, q), start, routes.ends(name, q, r), h)
        x, info = rod.relax(x, h, routes.OD, routes.obstacles(name, q), 120, 1e-4)
        last = q
        gap = min(w.gap(x[:, 2:-2].reshape(-1, 3))[0].min() for w in routes.obstacles(name, q)) - routes.OD / 2
        err = abs(np.linalg.norm(np.diff(x, axis=1), axis=2).sum(1) / length - 1).max()
        rows.append({'deg': round(float(q), 2), 'radius_mm': round(float(1 / np.linalg.norm(rod.curvature(x), axis=2).max()), 3),
                     'obstacle_gap_mm': round(float(gap), 3), 'length_error': float(f'{err:.1e}'),
                     'residual': float(f"{info['residual']:.1e}")})
    return rows


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--out', type=Path, required=True)
    p.add_argument('--joints', nargs='*', default=[])
    p.add_argument('--sides', nargs='*', type=int, default=[-1, 1])
    p.add_argument('--reach', type=float, default=30.)
    p.add_argument('--step', type=float, default=2.5)
    a = p.parse_args()
    out = {'spare_length': {n: slack(n) for n in routes.CROSSINGS}, 'past_limit': {}}
    print(json.dumps(out['spare_length']), flush=True)
    for j in a.joints:
        for s in a.sides:
            rows = carry_past(j, s, a.reach, a.step)
            out['past_limit'][f"{j} {'back' if s < 0 else 'bend'}"] = rows
            print(j, s, [(r['deg'], r['radius_mm'], r['obstacle_gap_mm']) for r in rows], flush=True)
    a.out.write_text(json.dumps(out, indent=1) + '\n')


if __name__ == '__main__':
    main()
