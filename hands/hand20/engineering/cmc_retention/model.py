"""Thumb CMC wires settled against real motor backs only (mm, degrees).

Same rod energy, clamps and motor solids as `slim.wiring`. No OUTER_X walls
in nominal mode. The optional planes are a diagnostic only. An angle counts
only once the largest leftover force is below TOL.

A dress is a `slim.wiring.routes.Route`. Its `slack` sets the cut length. The other
numbers move or turn the two clamps, which would change the tap clamps in the CAD.
"""
from __future__ import annotations

from dataclasses import replace

import numpy as np

from slim.wiring import rod, routes

NAME, OD, TOL = 'thumb_cmc', routes.OD, 1e-5
RELEASED = routes.route(NAME)
LO, HI = routes.following(NAME)[0].limits
ZONE = -(routes.OUTER_X - routes.GAP)       # 11.25, edge of the rear zone behind each motor
CHUNK, LIMIT = 400, 8000


def obstacles(q, planes=False, extra=()):
    keep = routes.obstacles(NAME, q, include_outer_x=planes)
    return [*keep, *(f(q) for f in extra)]


def lengths(r, trim=0.):
    return np.array([routes.wire_length(NAME, r, o) for o in routes.OFFSETS]) + trim


def settle(x, q, r, L, planes=False, extra=(), limit=LIMIT, tol=TOL):
    """Relax at one angle to rest. A solver stuck on a contact kink gets a 0.1 micron nudge."""
    h, walls = L / (x.shape[1] - 1), obstacles(q, planes, extra)
    x = rod.pin(np.array(x, float), routes.start_strip(r), routes.ends(NAME, q, r), h)
    y, used, info, rng = x, 0, dict(residual=np.inf), np.random.default_rng(0)
    while used < limit and info['residual'] > tol:
        z, info = rod.relax(y, h, OD, walls, CHUNK, tol)
        still, y, used = np.abs(y - z).max() < 1e-6, z, used + CHUNK
        if info['residual'] > tol and still:
            y = y.copy()
            y[:, 2:-2] += rng.normal(size=y[:, 2:-2].shape) * 1e-4
    return y, info


def out_of(x, q):
    """How far the wire surface stands behind each motor back's rear zone. Positive is out."""
    T = routes._relative(NAME, float(q))
    p = x.reshape(-1, 3)
    far = (p - T[:3, 3]) @ T[:3, 0]
    return [float(-p[:, 0].min() + OD / 2 - ZONE), float(-far.min() + OD / 2 - ZONE)]


def tension(x, L, q, r):
    """Axial force over bending stiffness, 1/mm2, largest over the wires. Negative is push."""
    e = np.linalg.norm(np.diff(x, axis=1), axis=2)
    s = rod.STRETCH * (e / (L / (x.shape[1] - 1))[:, None] - 1)
    return float(s.max()), float(s.min())


def row(x, info, q, r, L):
    k = np.linalg.norm(rod.curvature(x), axis=2)
    hi, lo = tension(x, L, q, r)
    gap = min(w.gap(x[:, 2:-2].reshape(-1, 3))[0].min() - OD / 2 for w in obstacles(q))
    return dict(q=round(float(q), 3), R=float(1 / k.max()), out=out_of(x, q), pull=hi, push=lo,
                hard_gap=float(gap), wire_gap=rod.spacing(x) - OD if len(x) > 1 else None,
                residual=info['residual'], settled=bool(info['residual'] <= TOL))


def begin(r, L, nodes, q, wires=None):
    """Nested layer at angle q, spread to the four cut lengths."""
    s, e = routes.start_strip(r), routes.ends(NAME, q, r)
    mid = routes.wire_length(NAME, r, 0.)
    s0, e0 = routes.start_strip(r, [0.]), routes.ends(NAME, q, r, [0.])
    one = rod.pin(rod.seed(s0[0], e0[0], mid, nodes)[None], s0, e0, np.array([mid / (nodes - 1)]))
    one, _ = rod.relax(one, np.array([mid / (nodes - 1)]), OD, obstacles(q), 400, 1e-4)
    x, _ = routes.nest(one[0], s, e)
    for w in range(routes.WIRES):
        u = np.r_[0, np.linalg.norm(np.diff(x[w], axis=0), axis=1).cumsum()]
        g = np.linspace(0, u[-1], nodes)
        x[w] = np.stack([np.interp(g, u, x[w][:, k]) for k in range(3)], 1)
    return x


def sweep(r=RELEASED, trim=0., nodes=44, step=5., planes=False, extra=(), start=None, path=None):
    """Four wires from the middle to both limits, or along an explicit list of angles."""
    L = lengths(r, trim)
    n = int(np.ceil((HI - LO) / 2 / step))
    mid = (HI + LO) / 2
    legs = [path] if path is not None else [np.linspace(mid, HI, n + 1), np.linspace(mid, LO, n + 1)]
    out, first = {}, start
    for leg in legs:
        x, last = first, leg[0]
        if x is None:
            x = begin(r, L, nodes, float(leg[0]))
        for q in leg:
            x, last = routes.carry(x, NAME, last, float(q)), float(q)
            x, info = settle(x, q, r, L, planes, extra)
            if first is None:
                first = x
            out[round(float(q), 3)] = x, row(x, info, q, r, L)
    return dict(sorted(out.items())), L


def retention_probes():
    """Re-run the three original trim probes as sensitivity cases, in mm."""
    cases = {}
    for name, trim, path in (
        ('assigned', 0., [25., 5., -5.39]),
        ('short', -.5, [25., 5., -5.39]),
        ('short_high', -.5, [25., 45., 65.]),
    ):
        rows, lengths_mm = sweep(trim=trim, path=path)
        cases[name] = dict(trim_mm=trim, lengths_mm=lengths_mm.tolist(), rows=[rows[q][1] for q in path])
    return cases


def change(**kw):
    return replace(RELEASED, **kw)


def brief(s):
    rows = [v[1] for v in s.values()]
    a = min(rows, key=lambda v: v['R'])
    return dict(R=round(a['R'], 2), R_at=a['q'], out_first=round(max(v['out'][0] for v in rows), 2),
                out_second=round(max(v['out'][1] for v in rows), 2), pull=round(max(v['pull'] for v in rows), 3),
                hard_gap=round(min(v['hard_gap'] for v in rows), 3), unsettled=sum(not v['settled'] for v in rows))
