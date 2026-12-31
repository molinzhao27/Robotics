"""Wire clearances against each other and against the Slim CAD.

python -m slim.wiring.check wires              # bundle against bundle, all travel
python -m slim.wiring.check cad --pose rest    # wires against every solid
python -m slim.wiring.check cad --joint index_pip   # one joint through its travel
python -m slim.wiring.check plug               # DF57 plug through the palm gaps
"""
from __future__ import annotations

import argparse
import json
from importlib import import_module
from itertools import combinations

import cadquery as cq
import numpy as np
from OCP.BRepExtrema import BRepExtrema_DistShapeShape

from handcad.core import place
from slim.profile import POSES, delta, drive_frame
from slim.wiring import feeds, routes, shapes

R = routes.OD / 2
# Straight plug paths up through the closed palm gaps on Option C (SLOT_Y = 39.25):
# x, y at Z 0, turn (rad), lean x, y per Z. Re-aimed ring ray (b = 0.0) clears
# wrist_interposer (Y <= 39.0) and J8/J9 with the board bolted on.
# Open radial-side passages for index and thumb are tracked in OPEN_PLUG_PATHS.
PLUG_PATHS = {'middle': (-5.87, 42.95, 2.97, -.32, -.03), 'ring': (11.02, 41.41, 3.09, -.25, 0.),
              'little': (27.91, 36.62, 1.47, .24, -.09)}
OPEN_PLUG_PATHS = {'index': (-38., 39.5, 3.14, -.45, 0.), 'thumb': (-39.5, 36.5, 1.57, -.35, 0.)}


def _dense(x, step=.3):
    out = []
    for w in x:
        u = np.r_[0, np.linalg.norm(np.diff(w, axis=0), axis=1).cumsum()]
        g = np.linspace(0, u[-1], int(u[-1] / step) + 2)
        out.append(np.stack([np.interp(g, u, w[:, k]) for k in range(3)], 1))
    return np.concatenate(out)


def lines_gap(a, b):
    """Legacy point-sampled estimate; can overstate the actual polyline gap.

    Retained for historical study reproducibility. Use polyline_gap for new checks.
    """
    a, b = _dense(a), _dense(b)
    d2 = (a * a).sum(1)[:, None] + (b * b).sum(1)[None] - 2 * a @ b.T
    return float(np.sqrt(max(d2.min(), 0)) - 2 * R)


def _segments(lines):
    points = np.asarray(lines, dtype=float)
    if (points.ndim != 3 or points.shape[0] == 0 or points.shape[1] < 2
            or points.shape[2] != 3 or not np.isfinite(points).all()):
        raise ValueError('expected finite (strands, nodes >= 2, xyz) polylines')
    return points[:, :-1].reshape(-1, 3), np.diff(points, axis=1).reshape(-1, 3)


def _segment_gap2(a, u, b, v):
    """Minimum squared distance for a block of segment pairs, including degenerate segments."""
    u, v = u[:, None, :], v[None, :, :]
    w = a[:, None, :] - b[None, :, :]

    def dot(x, y):
        return np.einsum('...i,...i->...', x, y)

    def ratio(num, den):
        return np.divide(num, den, out=np.zeros_like(num), where=den > 0.)

    def residual2(x, axis, t):
        e = x + t[..., None] * axis
        return dot(e, e)

    uu, uv, vv = dot(u, u), dot(u, v), dot(v, v)
    uw, vw = dot(u, w), dot(v, w)

    # A constrained minimum lies on one edge of the (s,t) unit square
    # or in its interior. The edges cover parallel and zero-length segments.
    s0 = np.clip(ratio(-uw, uu), 0., 1.)
    s1 = np.clip(ratio(uv - uw, uu), 0., 1.)
    t0 = np.clip(ratio(vw, vv), 0., 1.)
    t1 = np.clip(ratio(vw + uv, vv), 0., 1.)
    d2 = np.minimum.reduce((
        residual2(w, -v, t0), residual2(w + u, -v, t1),
        residual2(w, u, s0), residual2(w - v, u, s1),
    ))

    # Closest points on nonparallel infinite lines. Cross products avoid
    # cancellation in uu*vv - uv**2 for nearly parallel segments.
    n = np.cross(u, v)
    nn = dot(n, n)
    s = ratio(-dot(np.cross(w, v), n), nn)
    t = ratio(-dot(np.cross(w, u), n), nn)
    inside = (nn > 0.) & (0. <= s) & (s <= 1.) & (0. <= t) & (t <= 1.)
    if inside.any():
        e = w[inside] + s[inside, None] * np.broadcast_to(u, w.shape)[inside]
        e -= t[inside, None] * np.broadcast_to(v, w.shape)[inside]
        d2[inside] = np.minimum(d2[inside], dot(e, e))
    return float(d2.min())


def polyline_gap(a, b):
    """Minimum gap of the supplied polyline tubes, not a curved-wire or physical proof."""
    p, u = _segments(a)
    q, v = _segments(b)
    best2 = min(_segment_gap2(p[i:i+256], u[i:i+256], q[j:j+256], v[j:j+256])
                for i in range(0, len(p), 256) for j in range(0, len(q), 256))
    return float(np.sqrt(best2) - 2 * R)


def digit_gaps(digit, steps=9):
    """Every pair of bundles within one digit over the joint angles between them."""
    chain = [j for j in routes.CHAIN[digit]]
    rows = {}
    names = [j.name for j in chain]
    grid = [np.linspace(*j.limits, steps) for j in chain[:3]]
    feed = shapes._tails(shapes._data()[f'{digit}.feed'], 0.)
    F = drive_frame(names[0])
    local = (feed - F[:3, 3]) @ F[:3, :3]
    runs = {(k, float(q)): shapes._tails(shapes.crossing(names[k], q)) for k in range(3) for q in grid[k]}
    rows['feed', names[0]] = min((polyline_gap(local, runs[0, float(q)]), float(q)) for q in grid[0])
    for k in (0, 1):
        best = (np.inf,)
        for q in grid[k]:
            T = routes._relative(names[k], float(q))
            for p in grid[k+1]:
                g = polyline_gap(runs[k, float(q)], runs[k+1, float(p)] @ T[:3, :3].T + T[:3, 3])
                best = min(best, (g, float(q), float(p)))
        rows[names[k], names[k+1]] = best
    best = (np.inf,)
    for q in grid[0][::2]:
        for m in grid[1][::2]:
            T = routes._relative(names[0], float(q)) @ routes._relative(names[1], float(m))
            for p in grid[2][::2]:
                g = polyline_gap(runs[0, float(q)], runs[2, float(p)] @ T[:3, :3].T + T[:3, 3])
                best = min(best, (g, float(q), float(m), float(p)))
    rows[names[0], names[2]] = best
    return {f'{a} / {b}': [round(float(v), 3) for v in r] for (a, b), r in rows.items()}


def cross_digit(p):
    """Closest bundles of different digits in one pose, wrist bundles included."""
    X = shapes.world(p)
    owner = {n: ('j', n) if n.startswith('loom_j') else n.split('_')[1] for n in X}
    return min((polyline_gap(X[a], X[b]), a, b) for a, b in combinations(X, 2) if owner[a] != owner[b])


def solids(modules):
    return [p for m in modules for p in import_module(f'slim.{m}').build()]


def plug_gaps(z0=-11.5, z1=8.5, plug=feeds.PLUG_MAX, paths=None):
    """Bare DF57 loose socket cross-section swept straight through each palm gap.

    Board in, guard off, digits not included. Uses max housing tolerance by default
    (DF57H-4S-1.2C 6.05 x 1.35 mm). Does not model the 4.80 mm rigid housing +
    straight wire tail turning horizontal above SLOT_Y = 39.25 (assembly note:
    pre-mating or lifting the interposer ~5 mm before the 4x M2x5 board screws
    gives extra turning clearance for J7..J10 without changing the board).
    """
    from slim import electronics
    parts = [p for p in solids(['palm']) if 'guard' not in p.name] + list(electronics._board())
    out = {}
    for digit, (x, y, turn, a, b) in (PLUG_PATHS if paths is None else paths).items():
        c, s = np.cos(turn), np.sin(turn)
        plane = cq.Plane((x + a * z0, y + b * z0, z0), (c, s, -(a * c + b * s)), (a, b, 1))
        path = cq.Workplane(plane).rect(*plug[:2]).extrude((z1 - z0) * np.sqrt(1 + a*a + b*b)).val()
        out[digit] = min((round(p.shape.distance(path), 2), p.name) for p in parts)
    return out


def _curves(x):
    return cq.Compound.makeCompound([cq.Edge.makeSpline([cq.Vector(*map(float, p)) for p in w[::2]])
                                     for w in x])


def cad_gaps(p, parts, names=None, near=1.2):
    """Exact distance of each wire centreline to each nearby solid, minus the radius.

    A centreline inside a solid reports -radius. Overlap deeper than that is
    not measured, so read a negative number as a clash, not as its depth.
    """
    D, X, rows = delta(p), shapes.world(p), []
    moved = [(q, place(q.shape, D[q.link])) for q in parts]
    boxes = [s.BoundingBox() for _, s in moved]
    lo = np.array([[b.xmin, b.ymin, b.zmin] for b in boxes])
    hi = np.array([[b.xmax, b.ymax, b.zmax] for b in boxes])
    for name, x in X.items():
        if names and name not in names:
            continue
        a, b = x.min((0, 1)) - R - near, x.max((0, 1)) + R + near
        pts = _dense(x, .6)
        hit = np.flatnonzero(((lo < b) & (hi > a)).all(1))
        # Tighter cull: distance of the points to each solid's own box.
        hit = [i for i in hit if np.linalg.norm(
            np.maximum(0, np.maximum(lo[i] - pts, pts - hi[i])), axis=1).min() < near + R]
        if not hit:
            continue
        wire = _curves(x)
        for i in hit:
            q = BRepExtrema_DistShapeShape(wire.wrapped, moved[i][1].wrapped)
            d = q.Value() - R
            if d < near:
                at = q.PointOnShape1(1)
                rows.append((round(float(d), 3), name, moved[i][0].name,
                             [round(v, 1) for v in (at.X(), at.Y(), at.Z())]))
    return sorted(rows)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('what', choices=('wires', 'cad', 'plug'))
    p.add_argument('--pose', nargs='*', default=[])
    p.add_argument('--joint', nargs='*', default=[])
    p.add_argument('--digit', nargs='*', default=[])
    p.add_argument('--loom', nargs='*', help='only these bundles, for example loom_index_pip')
    p.add_argument('--steps', type=int, default=5)
    p.add_argument('--modules', nargs='*', default=['fingers', 'thumb', 'palm', 'drives'])
    p.add_argument('--below', type=float, default=.4, help='list gaps under this')
    a = p.parse_args()
    if a.what == 'wires':
        for d in a.digit or feeds.PORTS:
            print(d, json.dumps(digit_gaps(d)), flush=True)
        for q in a.pose or POSES:
            print(q, cross_digit(q), flush=True)
        return
    if a.what == 'plug':
        print(plug_gaps())
        return
    parts = solids(a.modules)
    jobs = [(q, q, set(a.loom) if a.loom else None) for q in a.pose]
    for n in a.joint:
        first, second = routes.following(n)
        for q in np.linspace(*first.limits, a.steps):
            jobs.append((f'{n}={q:.1f}', {n: float(q)}, {f'loom_{second.name}'}))
    for label, q, names in jobs:
        rows = cad_gaps(q, parts, names)
        print(label, 'closest', rows[0] if rows else None, flush=True)
        for r in rows[1:]:
            if r[0] < a.below:
                print('   ', r)


if __name__ == '__main__':
    main()
