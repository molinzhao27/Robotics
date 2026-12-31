"""Measurements on the posed working hand: how far wires reach, what is near, what can touch them."""
from __future__ import annotations

import itertools
from functools import lru_cache

import fcl
import numpy as np
from scipy.spatial import ConvexHull

from slim import profile as P
from slim.wiring import routes, shapes

from .scene import CURL, R, allowed, angles, behind, bvh, frame, local, loom_of


def thread(lines, keep=None):
    """Wire centrelines as zero-width triangles. Distances to it minus R are jacket distances."""
    n = lines.shape[1]
    t = [(k * n + i, k * n + i + 1, k * n + i + 1) for k in range(len(lines)) for i in range(n - 1)
         if keep is None or keep[k, i] or keep[k, i + 1]]
    return bvh(lines.reshape(-1, 3), np.array(t)) if t else None


@lru_cache(maxsize=4000)
def _shape(name, angle):
    x = local(name, angle, tails=True)
    return x, behind(x) > 0


def lines_at(name, q, table=None):
    """World centrelines of a crossing and which points lie past the design plane."""
    if table is None:
        x, out = _shape(name, round(float(q[name]), 4))
    else:
        x = local(name, float(q[name]), True, table)
        out = behind(x) > 0
    F = frame(name, q)
    return x @ F[:3, :3].T + F[:3, 3], out


def others(name, q):
    """Every other wire of the hand at this pose, by CAD name."""
    return {k: v for k, v in shapes.world(q).items() if k != loom_of(name)}


def full(q):
    return {**P.POSES['neutral'], **q}


def tightest(f, mcp, share, own):
    """The most curled PIP the cup rule allows at this MCP angle."""
    lo, hi = 0., P._BY_NAME[f'{f}_pip'].limits[1]
    make = lambda v: full({f'{f}_spread': own, f'{f}_mcp': mcp, f'{f}_pip': v,
                           f'{f}_dip': share * P._BY_NAME[f'{f}_dip'].limits[1]})
    ok = lambda v: P.curl_gaps(make(v))[f] >= CURL
    if ok(hi):
        return make(hi)
    for _ in range(12):
        mid = (lo + hi) / 2
        lo, hi = (mid, hi) if ok(mid) else (lo, mid)
    return make(lo)


def poses(name, random=600, seed=224, step=2.5):
    """Structured sweeps of the crossing and its neighbours, named poses, then seeded whole-hand poses."""
    lim = lambda j: P._BY_NAME[j].limits
    digit = name.split('_')[0]
    own = angles(name, step)
    if digit != 'thumb':
        for a, m, s in itertools.product(own, (-5., 25., 45., 60., 70., 80., 95.), (0., .5, 1.)):
            yield tightest(digit, m, s, float(a))
        k = P.FINGERS.index(digit)
        beside = [f for i, f in enumerate(P.FINGERS) if abs(i - k) == 1]
        for a, m, end in itertools.product(own, (0., 45., 90.), (0, 1)):
            yield full({name: a, f'{digit}_mcp': m} | {f'{f}_spread': lim(f'{f}_spread')[end] for f in beside})
    else:
        rest = [j for j in ('thumb_opposition', 'thumb_cmc', 'thumb_mcp', 'thumb_ip') if j != name]
        for a, v in itertools.product(own, itertools.product((0., .5, 1.), repeat=3)):
            yield full({name: a} | {j: lim(j)[0] + s * (lim(j)[1] - lim(j)[0]) for j, s in zip(rest, v)})
    for p in P.POSES.values():
        yield dict(p)
    rng = np.random.default_rng(seed)
    lo, hi = np.array([lim(j) for j in P.JOINTS]).T
    for u in rng.random((random, len(lo))):
        yield dict(zip(P.JOINTS, map(float, lo + u * (hi - lo))))


def corners(name, step=5.):
    """A short sweep for the build-error cases: own travel times the ends of the neighbours."""
    lim = lambda j: P._BY_NAME[j].limits
    digit, own = name.split('_')[0], angles(name, step)
    if digit != 'thumb':
        for a, m in itertools.product(own, (-5., 45., 80., 95.)):
            yield tightest(digit, m, 1., float(a))
        return
    rest = [j for j in ('thumb_opposition', 'thumb_cmc', 'thumb_mcp') if j != name]
    for a, v in itertools.product(own, itertools.product((0, 1), repeat=2)):
        yield full({name: a} | {j: lim(j)[s] for j, s in zip(rest, v)})


def kind(key):
    link, k, joint = key
    return {'tap': 'solder tap', 'wrist': 'wrist electronics', 'pad': 'soft contact'}.get(k, 'rigid part')


def margins(hand, name, sweep, table=None, far=6.):
    """Smallest jacket gaps of one crossing over a pose sweep. Nominal, before any allowance.

    `pads` splits the soft contacts, seen from the whole crossing. `whole` leaves out only the crossing's own two solder taps, which it is joined to. `out` is the
    part past the design plane and leaves out nothing.
    """
    own = {name, routes.following(name)[1].name}
    best = {'whole': {}, 'out': {}, 'pads': {}}
    used = refused = 0
    reach = {k: (b['points'].min(0) + b['points'].max(0)) / 2 for k, b in hand.bodies.items()}
    size = {k: np.linalg.norm(b['points'] - reach[k], axis=1).max() for k, b in hand.bodies.items()}
    for q in sweep:
        if not allowed(q):
            refused += 1
            continue
        used += 1
        D = P.delta(q)
        w, out = lines_at(name, q, table)
        parts = {'whole': thread(w), 'out': thread(w, out)}
        c = (w.min((0, 1)) + w.max((0, 1))) / 2
        span = np.linalg.norm(w - c, axis=2).max()
        near = [(kind(k), k) for k in hand.bodies
                if np.linalg.norm(D[k[0]][:3, :3] @ reach[k] + D[k[0]][:3, 3] - c) < size[k] + span + far]
        for which, m in parts.items():
            if m is None:
                continue
            obj = fcl.CollisionObject(m, fcl.Transform())
            for label, k in near:
                if which == 'whole' and k[1] == 'tap' and k[2] in own:
                    continue
                d, part = hand.nearest(obj, k, D)
                label2 = 'own solder tap' if k[1] == 'tap' and k[2] in own else label
                _keep(best[which], label2, d - R, part, q)
                if which == 'whole' and k[1] == 'pad':
                    _keep(best['pads'], part, d - R, part, q)
            for other, x in others(name, q).items():
                if np.linalg.norm(x.reshape(-1, 3) - c, axis=1).min() > span + far:
                    continue
                d = fcl.distance(obj, fcl.CollisionObject(thread(x), fcl.Transform()),
                                 fcl.DistanceRequest(), fcl.DistanceResult())
                _keep(best[which], 'other wires', max(0., d) - 2 * R, other, q)
    return dict(poses=used, refused=refused, **best)


def _keep(table, label, d, part, q):
    if label not in table or d < table[label]['gap']:
        table[label] = dict(gap=round(float(d), 3), to=part,
                            pose={k: round(float(v), 1) for k, v in q.items() if abs(v) > .05})


def hull(hand, q, extra=()):
    """Outward planes of the smallest convex skin round every solid part, wires left out."""
    D = P.delta(q)
    pts = [_corners(hand, k) @ D[k[0]][:3, :3].T + D[k[0]][:3, 3] for k in hand.bodies]
    return ConvexHull(np.concatenate([*pts, *extra])).equations


def _corners(hand, k):
    b = hand.bodies[k]
    if 'corners' not in b:
        b['corners'] = b['points'][ConvexHull(b['points']).vertices]
    return b['corners']


def recess(name, q, planes, out_only=True):
    """How deep the wires sit below any flat surface laid on the hand. Negative would touch."""
    w, out = lines_at(name, q)
    x = w[out] if out_only else w.reshape(-1, 3)
    return float((-(x @ planes[:, :3].T + planes[:, 3])).min() - R) if len(x) else None


def ball(hand, name, q, extra=(), diameters=(5, 10, 15, 20, 30, 50, 80), turns=24, every=4):
    """Largest ball that can rest on the wire past the design plane without a solid part in the way.

    The way in is not checked, so this can only overstate the exposure. 0 if no ball fits.
    """
    D = P.delta(q)
    w, out = lines_at(name, q)
    man = fcl.DynamicAABBTreeCollisionManager()
    man.registerObjects([*(hand.place(k, D) for k in hand.bodies), *extra])
    man.setup()
    t = np.gradient(w, axis=1)
    t /= np.linalg.norm(t, axis=2)[..., None]
    pick = [(k, i) for k in range(len(w)) for i in range(0, w.shape[1], every) if out[k, i]]
    turn = np.linspace(0, 2 * np.pi, turns, endpoint=False)

    def fits(d):
        s = fcl.Sphere(d / 2)
        for k, i in pick:
            u = np.cross(t[k, i], [1., 0, 0] if abs(t[k, i, 0]) < .8 else [0, 1., 0])
            u /= np.linalg.norm(u)
            v = np.cross(t[k, i], u)
            for a in turn:
                n = np.cos(a) * u + np.sin(a) * v
                data = fcl.CollisionData()
                man.collide(fcl.CollisionObject(s, fcl.Transform(np.eye(3), w[k, i] + n * (R + d / 2 + .01))),
                            data, fcl.defaultCollisionCallback)
                if not data.result.is_collision:
                    return True
        return False

    return max((d for d in diameters if fits(d)), default=0)
