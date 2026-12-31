"""Lengths only: can a loop of a given length pass the opened wrist, and by how much must the uncut skin above the cuts stretch.

A loop has to pass every height of the glove below the place where it ends up. Beside the cuts it is skin plus two gaps. Above them
it is skin alone, so opening the cuts wider does not help there. The larger of the two needs counts. No force is estimated.
"""
from __future__ import annotations
import numpy as np
from scipy.spatial import ConvexHull
from qualification.pearl_tooling.release import cut
from . import skin as S

LOOPS = {'relaxed hand, as measured in CAD': 284.49, 'relaxed hand + 3 %': 293.02, 'TARGET, string test': 300., 'thumb straight out': 337.49, 'thumb straight out + 3 %': 347.61, 'secondary check': 350.}    # donning159
TARGET = 300.
FINGERS = tuple(f'{f}_{k}' for f in ('index', 'middle', 'ring', 'little') for k in ('mcp', 'pip', 'dip'))


def gap(length, angle): return 2 * length * np.sin(np.radians(np.asarray(angle)) / 2)      # `angle` is the full V between the two edges of one cut


def has(k, y, top, angle, stretch=0.):
    """Loop length available at height y with both cuts open, `top` = (thumb, little)."""
    return k.length(y) * (1 + stretch) + sum(gap(float(k.below(s, y, t)), angle) for s, t in zip(('thumb', 'little'), top))


def heights(k, top):
    """From the hem to the lower edge of the holes. Beside a hole its far edge already limits the loop, see `above`."""
    return np.arange(S.HEM + .1, min(k.centre(s, t) for s, t in zip(('thumb', 'little'), top)) - S.HOLE, 1.)


def above(k, top, loop):
    """Stretch of the shortest closed line of uncut skin above both holes, as a share. Never below zero."""
    return max(loop / k.closed_above(*map(float, top))['length'] - 1, 0.)


def angle(k, top, loop, stretch):
    """Smallest V that lets the loop pass beside the cuts at a given stretch, and the height that asks for it. None: no V is enough."""
    worst = 0., None
    for y in heights(k, top):
        lack = loop - k.length(y) * (1 + stretch); reach = 2 * sum(float(k.below(s, y, t)) for s, t in zip(('thumb', 'little'), top))
        if lack <= 0: continue
        if lack > reach: return None, round(float(y), 1)
        a = 2 * np.degrees(np.arcsin(lack / reach))
        if a > worst[0]: worst = a, y
    return round(float(worst[0]), 1), None if worst[1] is None else round(float(worst[1]), 1)


def need(k, top, loop, v):
    """Largest stretch anywhere for a V of `v` degrees at both cuts."""
    g = max(((loop - sum(gap(float(k.below(s, y, t)), v) for s, t in zip(('thumb', 'little'), top))) / k.length(y) - 1, y) for y in heights(k, top)); a = above(k, top, loop)
    return dict(pct=round(float(100 * max(g[0], a, 0.)), 1), where='above the cuts' if a >= g[0] else f'beside the cuts, Y {g[1]:.0f}')


def table(k, tops=((28., 28.), (40., 40.), (40., 45.), (45., 45.)), angles=(60., 70., 90., 120.)):
    rows = []
    for top in tops:
        c = k.closed_above(*top); r = dict(top_y=list(top), cut_mm={s: round(float(k.below(s, S.HEM + .1, t)), 1) for s, t in zip(('thumb', 'little'), top)}, uncut_above_mm=round(c['length'], 1), loops={})
        for n, L in LOOPS.items():
            a = above(k, top, L); r['loops'][n] = dict(loop_mm=L, stretch_above_pct=round(100 * a, 1), v_for_2_pct_more=angle(k, top, L, a + .02)[0], by_v={f'{v:g}': need(k, top, L, v) for v in angles})
        rows.append(r)
    return rows


def one_cut(k, loop, top=40.):
    """The thumb-side cut alone, opened flat (180 degrees)."""
    return round(float(100) * max((loop - 2 * float(k.below('thumb', y, top))) / k.length(y) - 1 for y in heights(k, (top, top))), 1)


def closed(k, loop): g = min(k.girth(y) for y in np.arange(-2.4, -.5, .4)); return dict(lip_mm=round(g, 1), stretch_pct=round(100 * (loop / g - 1), 1))


def world(parts, pose, skip=()):
    """Triangles of the bare mechanism in one pose. `parts` is {name: (link, vertices, faces)} in the neutral pose."""
    from slim import profile
    F0, F = profile.frames('neutral'), profile.frames(pose); out = []
    for link, v, f in parts.values():
        if link.startswith(tuple(skip)) if skip else False: continue
        M = F[link] @ np.linalg.inv(F0[link]); out.append((v @ M[:3, :3].T + M[:3, 3])[f])
    return np.concatenate(out)


def peak(tri, tilt=0., low=48., step=2.):
    """Largest hull girth of the hand beyond height `low`, square to the hand or tilted `tilt` degrees toward the back."""
    t = np.radians(tilt); n = np.array([0, np.cos(t), np.sin(t)]); u = np.array([1., 0, 0]); w = np.cross(n, u); h = tri @ n; lo, hi = h.min(1), h.max(1); best = 0., None
    for s in np.arange(low, hi.max(), step):
        k = (lo < s) & (hi > s)
        if k.any():
            p = cut(tri[k], n, s)
            if len(p) > 5: best = max(best, (float(ConvexHull(np.c_[p @ u, p @ w]).area), float(s)))
    return round(best[0], 1), best[1]


def closed_palm(k, parts, tilts=(-40, -25, -12, 0, 12)):
    """The four fingers without the thumb against the closed skin between thumb web and finger webs, which no wrist cut opens."""
    g = min((k.girth(y), y) for y in np.arange(48., 51.5, 1.)) if k.y[-1] < 60 else min((k.girth(y), y) for y in np.arange(48., 76., 2.)); out = dict(narrowest_skin_mm=round(g[0], 1), at_y=float(g[1]))
    for pose in ('rest', 'neutral'):
        T = world(parts, pose, ('thumb',)); r = {str(t): peak(T, t)[0] for t in tilts}; b = min(r.values()); out[pose] = dict(square_mm=r['0'], least_mm=b, by_tilt=r, stretch_pct=round(100 * max(b / g[0] - 1, 0), 1), square_stretch_pct=round(100 * max(r['0'] / g[0] - 1, 0), 1))
    T = world(parts, 'rest'); out['whole_hand_rest_mm'] = peak(T, 0., 40.)[0]; return out
