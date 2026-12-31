"""Settle the thumb_cmc wires fully and follow them through the joint travel (mm, degrees).

Uses the energy, contact and end conditions from slim.wiring. The 250-iteration
release in results.json is historical. The current solver has a residual guard.
This replay can continue in chunks and independently measure node movement.
"""
from __future__ import annotations

import numpy as np

from slim.wiring import rod, routes, shapes

NAME, OD, TOL = 'thumb_cmc', routes.OD, 1e-5
CHUNK, LIMIT = 500, 12000


def obstacles(q, name=NAME, planes=False):
    """Physical-free nominal obstacles by default (planes=False: cans, seats, bone_x only).
    Pass planes=True explicitly to activate the two historical OUTER_X (-10.85 mm) reference planes."""
    return list(routes.obstacles(name, float(q), include_outer_x=bool(planes)))


def zone(x, q, name=NAME):
    """Analytic measurement of wire outer surface past OUTER_X (-10.85 mm) and past the 1.70 mm
    rear zone edge (OUTER_X - GAP = -11.25 mm) in both parent and child motor frames.
    Independent of whether solver planes are active. Positive is outside, in mm."""
    pts = x[:, 2:-2].reshape(-1, 3)
    T = routes._relative(name, float(q))
    n = T[:3, :3] @ np.array([1.0, 0.0, 0.0])
    gp = float(pts[:, 0].min() - routes.OUTER_X - OD / 2)
    gc = float((pts @ n - (float(np.dot(n, T[:3, 3])) + routes.OUTER_X)).min() - OD / 2)
    gap = min(gp, gc)
    return dict(past_plane=float(-gap), past_zone=float(-gap - routes.GAP))


def lengths(name=NAME, r=None):
    r = r or routes.route(name)
    return np.array([routes.wire_length(name, r, o) for o in routes.OFFSETS])


def resample(x, n):
    """Same curves with n evenly spaced nodes."""
    out = []
    for w in x:
        u = np.r_[0, np.linalg.norm(np.diff(w, axis=0), axis=1).cumsum()]
        g = np.linspace(0, u[-1], n)
        out.append(np.stack([np.interp(g, u, w[:, k]) for k in range(3)], 1))
    return np.stack(out)


def settle(x, q, name=NAME, limit=LIMIT, tol=TOL, planes=False, r=None):
    """Relax at one angle until the largest leftover force is below tol. Returns shape and record.

    The contact force has small kinks where a node passes from one segment of the next wire to
    another. The solver can stop dead on one. It then gets a nudge of 0.1 micron and goes on.
    r is a trial layout. Left out, it is the released one.
    """
    r = r or routes.route(name)
    h, walls = lengths(name, r) / (x.shape[1] - 1), obstacles(q, name, planes)
    x = rod.pin(np.array(x, float), routes.start_strip(r), routes.ends(name, q, r), h)
    y, used, nudges, info = x, 0, 0, dict(residual=np.inf, energy=np.inf)
    rng = np.random.default_rng(0)
    while used < limit and info['residual'] > tol:
        z, info = rod.relax(y, h, OD, walls, CHUNK, tol)
        used, still, y = used + CHUNK, distance(y, z) < 1e-6, z
        if info['residual'] > tol and still:
            y = y.copy()
            y[:, 2:-2] += rng.normal(size=y[:, 2:-2].shape) * 1e-4
            nudges += 1
    return y, dict(q=float(q), residual=info['residual'], energy=info['energy'], budget=used, nudges=nudges,
                   settled=bool(info['residual'] <= tol), slid=distance(x, y), **radius(y), **zone(y, q, name))


def radius(x):
    k = np.linalg.norm(rod.curvature(x), axis=2)
    w, n = np.unravel_index(k.argmax(), k.shape)
    return dict(R=float(1 / k.max()), wire=int(w) + 1, along=float((n + 1) / (x.shape[1] - 1)))


def distance(a, b):
    """Largest node movement between two shapes with the same number of nodes."""
    return float(np.linalg.norm(a - b, axis=2).max())


def follow(x, angles, start, name=NAME, **kw):
    """Continue one settled shape through a list of angles."""
    out, last = [], start
    for q in angles:
        x, info = settle(routes.carry(x, name, last, float(q)), float(q), name, **kw)
        out.append((x, info))
        last = float(q)
    return out


def released(q, n=44, name=NAME):
    x = shapes.crossing(name, q)
    return x if n == x.shape[1] else resample(x, n)


def bump(x, rng, size):
    """Move the whole bundle sideways by a smooth random bow, plus a little per wire."""
    s = np.linspace(0, 1, x.shape[1])
    common = sum(rng.normal(size=3)[None] / m * np.sin(m * np.pi * s)[:, None] for m in (1, 2, 3))
    y = x + size * (common / np.linalg.norm(common, axis=1).max())[None]
    return y + .1 * rng.normal(size=(len(x), 1, 3)) * np.sin(np.pi * s)[None, :, None]
