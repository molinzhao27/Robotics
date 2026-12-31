"""Fit the named Slim poses to Personal landmarks. Prints JSON for profile.json.

    python -m slim.architecture.fit_poses [jobs]

Poses are kinematic targets. No path between any two of them is implied.
"""
from __future__ import annotations

import json
import sys
from multiprocessing import Pool

import numpy as np
from scipy.optimize import least_squares

from slim import profile as P
from slim.architecture import thumb_study as T

TIPS = {
    'personal': [(-32.01, 188.37, .63), (-5.64, 198.24, 1.47), (21.14, 185.26, 0), (43.31, 154.24, -3.68),
                 (-57.09, 116.37, -50.73)],
    'spread': [(-52.65, 185.15, .63), (-12.67, 197.94, 1.47), (24.95, 185.01, 0), (58.45, 151.16, -3.68),
               (-85.93, 110.89, -22.01)],
    'rest': [(-31.94, 166.13, -53.15), (-5.37, 167.76, -63.18), (17.15, 155.98, -60.83), (35.70, 126.49, -54.22),
             (-45.66, 116.30, -52.01)]}
FIST = [[0, 59, 94, 61], [0, 72, 96, 62], [0, 76, 90, 55], [0, 72, 85, 50]]
FIST_THUMB = (4.77, 74.06, -74.76)
OPEN = [0, 15, 20, 10]
TH = P.CONFIG['digits']['thumb']


def finger(f, target, straight):
    lim = [P._BY_NAME[f'{f}_{s}'].limits for s in ('spread', 'mcp', 'pip', 'dip')]
    if not straight:
        lim[0] = (-1e-3, 1e-3)  # keep the built-in fan, bent fingers sit closest together
    lo, hi = np.array(lim, float).T
    want = [0, 0, 0, 0] if straight else [0, 22, 32, 14]

    def res(q):
        q = np.r_[q, 0, 0, 0] if straight else q
        tip = (T.finger_frames(f, q)[1] @ (0, P.lengths(f)[2], 0, 1))[:3]
        return np.r_[tip - target, (q - want) / 60]
    n = 1 if straight else 4
    s = least_squares(res, np.array(want[:n]) + 1e-4, bounds=(lo[:n] - 1e-9, hi[:n]))
    return [*s.x.round(2).tolist(), *[0.] * (4 - n)]


def thumb(target, fingers, want=(10, 10, 25, 20)):
    """Reach a tip target while clearing the palm model and all four fingers."""
    obstacles = list(T.PALM)
    for f, q in zip(P.FINGERS, fingers):
        S, F = T.finger_frames(f, q)
        b, tip = T.boxes(S, F, P.lengths(f))
        obstacles += [*b, tip]
    lo, hi = np.array([v for v in P.CONFIG['thumb_limits'].values()], float).T

    def res(q):
        S, F = T.thumb_frames(TH, q)
        b, tip = T.boxes(S, F, TH['lengths'])
        # A wider margin than the solid rule leaves room for soft fingertips.
        g = np.maximum(0, 1. - T.sat([*b, tip], obstacles)).ravel()
        return np.r_[((F @ (0, TH['lengths'][2], 0, 1))[:3] - target) / 2, 4 * g, (q - want) / 200]
    starts = ([5, 5, 25, 20], [30, 20, 20, 20], [60, 40, 20, 10], [20, 50, 50, 30], [45, 60, 10, 40])
    fits = [least_squares(res, np.clip(x, lo + .1, hi - .1), bounds=(lo, hi)) for x in starts]
    return min(fits, key=lambda s: s.cost).x.round(2).tolist()


def one(name):
    if name in TIPS:
        q = [finger(f, t, name != 'rest') for f, t in zip(P.FINGERS, TIPS[name])]
        return name, [*q, thumb(TIPS[name][4], q)]
    if name == 'fist':
        return name, [*FIST, thumb(FIST_THUMB, FIST, (40, 45, 45, 30))]
    f = name.split('_')[1]
    _, _, r = T.solve((name, TH, f, 12))
    q = [list(OPEN) for _ in P.FINGERS]
    q[P.FINGERS.index(f)] = r['q'][:4]
    return name, [*q, r['q'][4:]]


def main():
    names = [*TIPS, *(f'pinch_{f}' for f in P.FINGERS), 'fist']
    with Pool(int(sys.argv[1]) if len(sys.argv) > 1 else 2) as pool:
        poses = dict(pool.imap(one, names))
    poses['pinch'] = poses['pinch_index']
    print(json.dumps({k: dict(zip(P.DIGITS, v)) for k, v in poses.items()}))
    for k in TIPS:
        t = P.tips(dict(zip(P.JOINTS, np.ravel(poses[k]))))
        print(k, [round(float(np.linalg.norm(t[d] - x)), 2) for d, x in zip(P.DIGITS, TIPS[k])], file=sys.stderr)
    for k, v in poses.items():
        print(k, {a[0][0] + b[0]: round(g, 2) for (a, *b), g in
                  P.finger_gaps(dict(zip(P.JOINTS, np.ravel(v)))).items()}, file=sys.stderr)


if __name__ == '__main__':
    main()
