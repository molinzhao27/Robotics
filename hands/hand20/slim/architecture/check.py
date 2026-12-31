"""Exact solid clearances for the Slim reference architecture.

    python -m slim.architecture.check [--joints] [--poses] [--jobs 2]

Joint sweeps move one hinge through its full study range. Pose checks compare
every pair of links. Purchased rotor-to-stator running fits are skipped.
Samples are not a continuous collision proof.
"""
from __future__ import annotations

import argparse
from multiprocessing import Pool

import numpy as np
from OCP.Bnd import Bnd_Box
from OCP.BRepBndLib import BRepBndLib

from handcad.core import place
from slim import profile as P
from slim.architecture.reference import assembly

NEAR = 2.5
_A = None


def solids():
    global _A
    if _A is None:
        _A = assembly()
    return _A


def _box(s):
    b = Bnd_Box()
    BRepBndLib.Add_s(s.wrapped, b)
    x = b.Get()
    return np.array(x[:3]), np.array(x[3:])


def nearest(pairs, boxes, posed):
    """Smallest exact distance below NEAR, with a common volume when touching."""
    best = (NEAR, None, 0.)
    for a, b in pairs:
        (a0, a1), (b0, b1) = boxes[a], boxes[b]
        if np.linalg.norm(np.maximum(0, np.maximum(a0 - b1, b0 - a1))) >= best[0]:
            continue
        d = posed[a].distance(posed[b])
        if d < best[0]:
            v = posed[a].intersect(posed[b]).Volume() if d < 1e-6 else 0.
            best = d, (a, b), v
    return best


def _pose(q, names):
    D = P.delta(q)
    posed = {n: place(solids()[n][1], D[solids()[n][0]]) for n in names}
    return posed, {n: _box(s) for n, s in posed.items()}


def joint_sweep(name):
    """Everything the hinge moves with its own link, against its own parent."""
    j = P._BY_NAME[name]
    S = solids()
    moving = [n for n, (l, _) in S.items() if l == name]
    fixed = [n for n, (l, _) in S.items() if l == j.parent
             and (j.parent != 'palm' or n.startswith(name))]
    pairs = [(a, b) for a in moving for b in fixed
             if a not in (f'{name}_rotor', f'{name}_rotor_screws') or b != f'{name}_stator']
    lo, hi = j.limits
    # The root turns beside its bezel at a constant gap. Measure that once, so
    # it cannot hide a smaller moving clearance or slow every sample.
    bezel = f'{name}_link', f'{name}_stator'
    pairs = [p for p in pairs if p != bezel]
    rows = []
    for angle in np.unique(np.r_[np.arange(lo, hi, 5.), hi]):
        posed, boxes = _pose({name: angle}, {*moving, *fixed})
        rows.append((*nearest(pairs, boxes, posed), float(angle)))
    return name, S[bezel[0]][1].distance(S[bezel[1]][1]), min(rows, key=lambda r: (r[0], -r[2]))


def _related(a, b):
    parent = {j.name: j.parent for j in P.joints()}
    return a == b or parent.get(a) == b or parent.get(b) == a


def pose_check(item):
    label, q = item
    S = solids()
    posed, boxes = _pose(q, S)
    names = list(S)
    groups = {'finger to finger': [], 'within digit': [], 'thumb to rest': []}
    for i, a in enumerate(names):
        for b in names[i + 1:]:
            if _related(S[a][0], S[b][0]):
                continue
            da, db = a.split('_')[0], b.split('_')[0]
            key = ('within digit' if da == db else
                   'thumb to rest' if 'thumb' in (da, db) else 'finger to finger')
            groups[key].append((a, b))
    return label, {k: nearest(v, boxes, posed) for k, v in groups.items()}


def _text(r):
    return f'>{NEAR}' if r[1] is None else f'{r[0]:.3f} {r[1][0]} / {r[1][1]}' + (
        f' OVERLAP {r[2]:.3f} mm3' if r[2] > 1e-6 else '')


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--joints', action='store_true')
    p.add_argument('--joint', action='append', choices=P.JOINTS, help='limit the sweep, repeatable')
    p.add_argument('--poses', action='store_true')
    p.add_argument('--jobs', type=int, default=2)
    a = p.parse_args()
    a.joints |= bool(a.joint)
    both = not (a.joints or a.poses)
    with Pool(a.jobs) as pool:
        if a.joints or both:
            for name, bezel, r in pool.imap(joint_sweep, a.joint or P.JOINTS):
                print(f'{name:18s} bezel {bezel:.3f}  worst other at {r[3]:6.1f}: {_text(r)}', flush=True)
        if a.poses or both:
            for label, r in pool.imap(pose_check, P.POSES.items()):
                for k, v in r.items():
                    print(f'{label:10s} {k:17s} {_text(v)}', flush=True)


if __name__ == '__main__':
    main()
