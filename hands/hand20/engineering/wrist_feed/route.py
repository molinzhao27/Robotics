"""Softer wrist feed route, solved as loose elastic wires (world mm).

Same arm-face ends, headers, palm and wire as production. Only the path between
them, the wire lengths and the shape of the lashing change. Study only.
Run from hands/hand20:  python -m engineering.wrist_feed.route
"""
from __future__ import annotations

import json
from functools import lru_cache
from pathlib import Path

import numpy as np

from slim.wiring import feeds, rod, shapes

HERE = Path(__file__).resolve().parent
OUT = HERE / 'route.json'
OD = .63                                # largest jacket the DF57-2830SCF contact accepts
PAD = .05                               # extra room kept between wires while solving
GAP = .50                               # wanted gap to the printed palm, less up to .2 of grid error
GOAL = 4.                               # project goal, inner radius over OD. Not a supplier rule
NODES = 58
Y = np.array([0., 1., 0.])

# Flat lacing tape through the existing tie slot, legs just outside the wires.
TAPE_Y, TAPE_T, TAPE_Z = (1.15, 2.67), .3, 4.7   # size 4 polyester lacing tape, 1.52 x 0.30
LEGS = (-10.25, 16.6)                   # inner faces of the two legs

# y, x, z of each row's middle and its pitch. Only a start shape for the solver.
GUIDE = (
    ((-10, -3.2, 1.6, .75), (-3, -2.4, 2.6, .9), (1, -3.9, 3.5, 1.), (3.5, -7.2, 3.8, 1.)),
    ((-10, -1.6, 3.6, .75), (-3, -.6, 5., .75), (1, -1.2, 4.6, .8), (3.5, -2.4, 4.5, .9)),
    ((-10, 1.2, 4.4, .75), (-3, 3., 6.2, .75), (1, 3., 5.2, .75), (3.5, 3., 4.6, .85)),
    ((-10, 4.4, 3.6, .75), (-3, 6.6, 5., .75), (1, 7.2, 4.6, .8), (3.5, 8.4, 4.5, .9)),
    ((-10, 6., 1.6, .75), (-3, 8.4, 2.6, .9), (1, 9.9, 3.5, 1.), (3.5, 13.2, 3.8, 1.)),
)


def production():
    """(20, nodes, 3) of the released route, wires J1 S,R,1,2 to J5."""
    lines = shapes.world('neutral')
    return np.concatenate([lines[f'loom_j{i+1}'] for i in range(5)])


def lengths(x):
    return np.linalg.norm(np.diff(x, axis=1), axis=2).sum(1)


def radius(x):
    """Smallest centreline radius of each wire."""
    return 1 / np.linalg.norm(rod.curvature(x), axis=2).max(1)


def ratio(r, od=OD):
    """Inner bend radius over outside diameter."""
    return (np.asarray(r) - od / 2) / od


@lru_cache(maxsize=1)
def _palm():
    return feeds.palm_field(margin=0., step=.2, lo=(-17., -26., -7.), hi=(23., 11., 9.6))


def walls(tape_z=TAPE_Z, tape_y=TAPE_Y, gap=GAP):
    f, E = _palm(), np.eye(4)
    out = [rod.Field(f.values, f.lo, f.step, gap)]
    if tape_z is not None:
        a, b = tape_y
        out += [rod.Box(E, (-20., a, tape_z), (26., b, tape_z + 4)),
                rod.Box(E, (LEGS[0] - 4, a, -7.), (LEGS[0], b, 9.)),
                rod.Box(E, (LEGS[1], a, -7.), (LEGS[1] + 4, b, 9.))]
    return out


def relax(x, length, obstacles, iters=60, ends=None, od=OD + PAD):
    """Settle 20 wires of the given lengths, ends held in place and heading."""
    a, b = (production()[:, 0], production()[:, -1]) if ends is None else ends
    h = np.asarray(length) / (x.shape[1] - 1)
    y = rod.pin(np.array(x), [(p, Y) for p in a], [(p, Y) for p in b], h)
    return rod.relax(y, h, od, obstacles, iters)


def guide():
    p = production()
    return np.stack([feeds._smooth(
        [p[q, 0], p[q, 0] + 3*Y, *(np.array([x + (q % 4 - 1.5)*w, y, z]) for y, x, z, w in GUIDE[q // 4]),
         p[q, -1] - Y, p[q, -1]], NODES) for q in range(20)])


def solve(slack=.9):
    """Pull the start shape taut, then feed the same extra length into every wire."""
    x = guide()
    L, W = lengths(x) - .4, walls()
    x, _ = relax(x, L, W, 25)
    x, _ = relax(x, L + slack / 2, W, 25)
    return relax(x, L + slack, W, 120)


def load():
    d = json.loads(OUT.read_text())
    return np.array(d['nodes'])


def main():
    x, info = solve()
    OUT.write_text(json.dumps({
        'what': 'study route for the 20 wrist wires, not a production route',
        'order': 'J1..J5, four wires each in pin order 1..4', 'wire_od': OD,
        'residual': round(info['residual'], 4), 'length': lengths(x).round(2).tolist(),
        'nodes': x.round(4).tolist()}) + '\n')
    print('residual', info['residual'], 'spacing', rod.spacing(x))
    for i in range(5):
        r = radius(x[4*i:4*i+4])
        print(f'J{i+1} radius {r.min():.2f} mm, inner/OD {ratio(r.min()):.1f}, '
              f'length {lengths(x)[4*i:4*i+4].round(1)}')


if __name__ == '__main__':
    main()
