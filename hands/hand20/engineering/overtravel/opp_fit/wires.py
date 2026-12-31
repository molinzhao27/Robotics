"""Do the opposition wires settle differently on the way back, once travel is capped?

python -m engineering.overtravel.opp_fit.wires released --out wires_released.json     # and refined

For each cap the joint goes up to it and back down in small steps. The two shapes at one
angle are compared. `released` is the route in slim/wiring. `refined` is the trial route of
opp176 (exit moved forward to 0.50 mm), which is not adopted. Nothing in slim/wiring changes.
Elastic rod model, 0.63 mm wire: no friction, set, twist or flex life.
"""
from __future__ import annotations

import argparse
import json
from dataclasses import replace
from pathlib import Path

import numpy as np
from scipy.interpolate import CubicSpline

from slim.wiring import rod, routes, shapes

J, START, STEP, LIMIT = 'thumb_opposition', 65., 2.5, 1.20
CAPS = 77.5, 80., 82.5, 85.
ROUTES = {'released': routes.route(J), 'refined': replace(routes.route(J), back=.50)}


class Rig:
    def __init__(self, r, nodes=44):
        self.r, self.start = r, routes.start_strip(r)
        self.h = np.array([routes.wire_length(J, self.r, o) for o in routes.OFFSETS]) / (nodes - 1)

    def solve(self, x, q):
        x = rod.pin(x, self.start, routes.ends(J, q, self.r), self.h)
        x, info = rod.relax(x, self.h, routes.OD, routes.obstacles(J, q), routes.DEFAULT_ITERS, routes.DEFAULT_TOL)
        self.residual = max(getattr(self, 'residual', 0.), info['residual'])
        return x

    def go(self, x, a, b):
        return self.solve(routes.carry(x, J, a, b), b)


def first(name):
    """Settled shape at START, led there from the stored one."""
    x, a, z = shapes.crossing(J, START).copy(), vars(ROUTES['released']), vars(ROUTES[name])
    for t in ((1.,) if name == 'released' else np.linspace(0, 1, 7)[1:]):
        rig = Rig(routes.Route(**{k: a[k] + t * (z[k] - a[k]) for k in a}))
        x = rig.solve(x, START)
    return rig, x


def finer(x, nodes):
    s = np.linspace(0, 1, x.shape[1])
    return CubicSpline(s, x, axis=1)(np.linspace(0, 1, nodes))


def height(x, q):
    """How far the wires stand off each motor back, solder height already taken off."""
    T = np.linalg.inv(routes._relative(J, float(q)))
    y = x @ T[:3, :3].T + T[:3, 3]
    return [round(float(-v[..., 0].min() + routes.OD / 2 - routes.REAR - routes.TERM), 3) for v in (x, y)]


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('route', choices=tuple(ROUTES))
    p.add_argument('--nodes', type=int, default=44)
    p.add_argument('--from', dest='start', type=float, default=START)
    p.add_argument('--caps', type=float, nargs='+', default=CAPS)
    p.add_argument('--out', type=Path, required=True)
    a = p.parse_args()
    rig, x = first(a.route)
    x = rig.go(x, START, a.start) if a.start != START else x
    if a.nodes != x.shape[1]:
        rig = Rig(ROUTES[a.route], a.nodes)
        x = rig.solve(finer(x, a.nodes), a.start)
    grid = np.array(sorted({*np.arange(a.start, max(a.caps) + .1, STEP), *a.caps}))
    up = {grid[0]: x}
    for q0, q in zip(grid, grid[1:]):
        up[q] = x = rig.go(x, q0, q)
    out = {'route': vars(ROUTES[a.route]), 'nodes': a.nodes, 'height_limit_mm': LIMIT, 'going_up': {}, 'back_from': {}}
    print('up', f'{rig.residual:.0e}', flush=True)
    for q, x in up.items():
        out['going_up'][f'{q:g}'] = {'radius_mm': round(float(1 / np.linalg.norm(rod.curvature(x), axis=2).max()), 2), 'height_mm': height(x, q)}
    for cap in a.caps:
        x, rows = up[cap], {}
        for q0, q in zip(grid[grid <= cap][::-1], grid[grid <= cap][::-1][1:]):
            x = rig.go(x, q0, q)
            rows[f'{q:g}'] = round(float(np.linalg.norm(x - up[q], axis=2).max()), 4)
        out['back_from'][f'{cap:g}'] = rows
        print(a.route, cap, rows, flush=True)
    out['worst_residual'] = float(f'{rig.residual:.0e}')
    a.out.write_text(json.dumps(out, indent=1) + '\n')
    print(out['going_up'], out['worst_residual'])


if __name__ == '__main__':
    main()
