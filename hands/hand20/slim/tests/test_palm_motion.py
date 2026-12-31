"""Slim palm against the released moving digits.

Real links, motors and wire reserves. A surface point search finds the closest
poses, exact OCC distance then measures the five nearest. Frames, limits and
allowed poses come from slim.profile and slim.fingers. Not a path or load test.
"""
from functools import lru_cache
from itertools import product

import cadquery as cq
import numpy as np
import pytest
from scipy.spatial import cKDTree

from handcad.core import place
from slim import palm
from slim.architecture import stack
from slim.profile import POSES, delta, drive_frame, feasible_pose, joints

J = {j.name: j for j in joints()}
FINGERS = ('index', 'middle', 'ring', 'little')
STEP = .8                      # no surface point is farther than this from a sample


def sample(shape):
    """Real surface points, thinned to one per half-step cell."""
    v, f = shape.tessellate(.1, .3)
    tri = np.array([q.toTuple() for q in v])[np.array(f)]
    size = np.linalg.norm(np.diff(tri[:, [0, 1, 2, 0]], axis=1), axis=2).max(1)
    count, out = np.maximum(np.ceil(size/(STEP/2)).astype(int), 1), []
    for n in np.unique(count):
        T = tri[count == n]
        uv = np.array([(i, k) for i in range(n+1) for k in range(n+1-i)]) / n
        for part in np.array_split(T, len(T)*len(uv)//2_000_000 + 1):
            p = (part[:, None, 0] + uv[None, :, :1]*(part[:, None, 1] - part[:, None, 0])
                 + uv[None, :, 1:]*(part[:, None, 2] - part[:, None, 0])).reshape(-1, 3)
            out.append(p[np.unique(np.floor(p/(STEP/2)).astype(int), axis=0, return_index=True)[1]])
    p = np.vstack(out)
    return p[np.unique(np.floor(p/(STEP/2)).astype(int), axis=0, return_index=True)[1]]


@lru_cache(maxsize=1)
def fixed():
    return {p.name: p.shape for p in palm.build()
            if p.name in ('palm_frame', 'palm_guard') or p.name.endswith('_seat')}


@lru_cache(maxsize=1)
def cloud():
    return np.vstack([sample(s) for s in fixed().values()])


@lru_cache(maxsize=None)
def bodies(digits):
    """Moving link -> solids: released links, rotors, stators, wire reserves."""
    module = pytest.importorskip('slim.thumb' if digits == ('thumb',) else 'slim.fingers')
    shapes = pytest.importorskip('slim.drives').local_shapes()
    out = {n: [] for n in J if J[n].digit in digits}
    for p in module.build():
        if p.link in out and 'screw' not in p.name:
            out[p.link].append(p.shape)
    assert all(out.values())
    for name in list(out):
        F = drive_frame(name)
        out[name].append(place(shapes['rotor'], F))
        if J[name].parent != 'palm':
            out[J[name].parent] += [place(shapes['stator'], F), place(stack.tail_keepout(), F)]
    return out


def closest(digits, poses):
    """Five nearest cases as (exact gap, point gap, link, place, pose)."""
    P = cloud()
    tree, hits = cKDTree(P), []
    pts = {k: np.vstack([sample(s) for s in v]) for k, v in bodies(digits).items()}
    for q in poses:
        D = delta(q)
        for link, p in pts.items():
            d, i = tree.query(p @ D[link][:3, :3].T + D[link][:3, 3], distance_upper_bound=6.)
            k = d.argmin()
            if np.isfinite(d[k]):
                hits.append((float(d[k]), link, q, P[i[k]]))
    # One entry per link and spot, so a constant bearing gap cannot hide others.
    best = {}
    for h in sorted(hits, key=lambda h: h[0]):
        best.setdefault((h[1], *np.round(h[3]/4).astype(int)), h)
    out = []
    for d, link, q, at in list(best.values())[:5]:
        local = cq.Workplane().box(16, 16, 16).translate(tuple(map(float, at))).val()
        near = [c for s in fixed().values() if (c := s.intersect(local)).Solids()]
        gap = min(a.distance(place(b, delta(q)[link])) for a in near for b in bodies(digits)[link])
        shown = {k: round(v, 1) for k, v in q.items() if J[k].digit in digits and v}
        out.append((round(gap, 3), round(d, 3), link, np.round(at, 1).tolist(), shown))
    print(*out, sep='\n')
    return out


@pytest.mark.parametrize('digits', [('index', 'middle'), ('ring', 'little')])
def test_fingers_clear_palm(digits):
    fingers = pytest.importorskip('slim.fingers')
    poses, refused = [feasible_pose(q) for q in POSES.values()], 0
    for s, m, curl in product((0, .5, 1), (-5., 30., 60., 95.), (0., .5, 1.)):
        q = {f'{d}_mcp': m for d in FINGERS}
        for d in FINGERS:
            lo, hi = J[f'{d}_spread'].limits
            q[f'{d}_spread'] = lo + s*(hi - lo)
            q |= {f'{d}_{n}': curl*J[f'{d}_{n}'].limits[1] for n in ('pip', 'dip')}
        # Refused means finger against finger. Then test the curl unspread.
        for trial in (q, {k: 0. if k.endswith('spread') else v for k, v in q.items()}):
            try:
                poses.append(fingers.feasible(trial))
                break
            except ValueError:
                refused += 1
    print(f'{len(poses)} finger poses checked, {refused} spread poses refused')
    assert len(poses) >= len(POSES) + 33
    worst = closest(digits, poses)
    assert min(w[0] for w in worst) > .35, worst


def thumb_poses():
    """Commandable thumb workspace across opposition, CMC and MCP.

    Contract s0.2 rev 2 enforces thumb_cmc >= 5 deg while thumb_opposition is in
    20..70 deg. Sample inside that coupled domain (including the active 5 deg
    boundary) instead of placing 20% of the rectangular grid inside the
    contract-forbidden box, and verify the exclusion itself is still enforced.
    """
    lim = [J[f'thumb_{n}'].limits for n in ('opposition', 'cmc', 'mcp')]
    # Negative regression: coupled CMC floor and drive-box exclusions stay active.
    for blocked in (
        {'thumb_opposition': 20., 'thumb_cmc': -5., 'thumb_mcp': 0.},
        {'thumb_opposition': 70., 'thumb_cmc': -5., 'thumb_mcp': 40.},
        {'thumb_opposition': 75., 'thumb_cmc': -15., 'thumb_mcp': 0.},
    ):
        with pytest.raises(ValueError):
            feasible_pose(blocked)

    grid = []
    for opp in np.linspace(*lim[0], 22):
        cmcs = (5., 10., 25., 40., 65.) if 20. <= opp <= 70. else (-15., -5., 10., 40., 65.)
        for cmc, mcp in product(cmcs, (0., 40.)):
            grid.append({'thumb_opposition': float(opp), 'thumb_cmc': float(cmc), 'thumb_mcp': float(mcp)})

    allowed = [feasible_pose(q) for q in POSES.values()]  # every named pose must pass
    refused = []
    for q in grid:
        try:
            allowed.append(feasible_pose(q))
        except ValueError:            # thumb against a finger motor, may not be commanded
            refused.append(q)
    print(f'{len(allowed)} thumb poses checked, {len(refused)} refused by feasible_pose')
    assert len(allowed) > len(POSES) + .8*len(grid)
    assert any(20. <= q['thumb_opposition'] <= 70. and q['thumb_cmc'] == pytest.approx(5.)
               for q in allowed)
    return allowed


def test_thumb_clears_palm():
    worst = closest(('thumb',), thumb_poses())
    assert min(w[0] for w in worst) > .35, worst
