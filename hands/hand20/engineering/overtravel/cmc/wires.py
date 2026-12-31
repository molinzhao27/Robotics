"""Bend radius of the four thumb CMC wires at and past both limits.

python -m engineering.overtravel.cmc.wires --out wires.json

The released solution is carried past each limit in small steps with the same rod
solver. Ideal wires only. This says nothing about flex life.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import numpy as np

from engineering.overtravel.cmc import clip as K
from slim.wiring import rod, routes, shapes

BACK = (-15., -16.25, -17.5, -18.5, -19.5, -20.5, -25., -30., -37.5, -45.)
BEND = (65., 66.25, 67.5, 68.5, 69.5, 70.5, 71.5, 75., 80., 87.5, 95.)


def carry_past(angles, sub: float = 2.5) -> list[tuple[dict, np.ndarray]]:
    """One row and the wire shapes (drive frame, mm) for each angle."""
    name = K.JOINT
    r = routes.route(name)
    x = shapes._data()[f'{name}.nodes'][0 if angles[0] < 0 else -1].copy()
    length = np.array([routes.wire_length(name, r, o) for o in routes.OFFSETS])
    h, start, last, out = length / (x.shape[1] - 1), routes.start_strip(r), angles[0], []
    for target in angles:
        steps = max(1, int(np.ceil(abs(target - last) / sub)))
        for q in np.linspace(last, target, steps + 1)[1:] if target != last else [target]:
            x = rod.pin(routes.carry(x, name, last, q), start, routes.ends(name, q, r), h)
            x, info = rod.relax(x, h, routes.OD, routes.obstacles(name, q), 200, 1e-4)
            last = q
        gap = min(w.gap(x[:, 2:-2].reshape(-1, 3))[0].min() for w in routes.obstacles(name, last)) - routes.OD / 2
        err = abs(np.linalg.norm(np.diff(x, axis=1), axis=2).sum(1) / length - 1).max()
        out.append(({'deg': float(last), 'radius_mm': round(float(1 / np.linalg.norm(rod.curvature(x), axis=2).max()), 2),
                     'obstacle_gap_mm': round(float(gap), 3), 'length_error': float(f'{err:.1e}'),
                     'residual': float(f"{info['residual']:.1e}")}, x.copy()))
    return out


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--out', type=Path, required=True)
    p.add_argument('--shapes', type=Path, help='also save the wire shapes, for proof.py')
    a = p.parse_args()
    out, keep = {}, {}
    for side, q in (('back', BACK), ('bend', BEND)):
        rows = carry_past(q)
        out[side] = [r for r, _ in rows]
        keep |= {f'{r["deg"]:g}': x for r, x in rows}
        print(side, [(r['deg'], r['radius_mm'], r['obstacle_gap_mm']) for r in out[side]], flush=True)
    a.out.write_text(json.dumps(out, indent=1) + '\n')
    if a.shapes:
        np.savez(a.shapes, **keep)


if __name__ == '__main__':
    main()
