"""PIP wire layouts tried in memory. slim.wiring.routes.LAYOUT is never changed.

Every wire shape comes from the released solver with its released obstacles, contact and end clamps.

python -m verification.pip_route.layout climb --out DIR --digits middle      # needs the gloves from skin.py
"""
from __future__ import annotations

import argparse
import json
import time
from functools import lru_cache
from pathlib import Path

import numpy as np

from slim import profile
from slim.wiring import rod, routes, shapes
from verification.pip_route.skin import Glove, world
from verification.pip_route.stability import stiffness

DIGITS = ('index', 'middle', 'ring', 'little')
TAP_R, MARGIN = 7.80, .15                                   # foil radius and the margin asked of the held wire
KEYS = ('exit', 'back', 'side', 'y', 'z', 'enter', 'slack', 'skew')
ROUTES = dict(route168=routes.Route(-23.58, 4.4, -.59, -1.32, -6., -69.04, 4.27, 1.81),
              route172=routes.Route(-23.58, 4.1, -.59, -1.32, -3.95, -69.04, 4.27, 1.81),
              pip175=routes.Route(-21., 4.05, -.78, -.35, -4., -66., 4.4, 1.84))


def lengths(name, r):
    return np.array([routes.wire_length(name, r, o) for o in routes.OFFSETS])


def foil(r):
    """Margin of the clamped and soldered wire, jacket included, inside the 7.80 mm foil. Worst strip."""
    return TAP_R - max(np.linalg.norm(routes.corners(b), axis=1).max() for b in (routes.in_strip(r), routes.out_strip(r)))


@lru_cache(maxsize=8)
def mcp_wires(digit, steps=9):
    """The stored MCP crossing that arrives on the same motor back, over its whole travel, in PIP drive axes."""
    a, out = f'{digit}_mcp', []
    for q in np.linspace(*routes.following(a)[0].limits, steps):
        T = np.linalg.inv(routes._relative(a, float(q)))
        x = shapes._tails(shapes.crossing(a, q), 0.) @ T[:3, :3].T + T[:3, 3]
        x = np.concatenate([np.stack([np.interp(np.linspace(0, 1, 120), np.linspace(0, 1, len(w)), w[:, k]) for k in range(3)], 1) for w in x])
        out.append(x[np.hypot(x[:, 1], x[:, 2]) < 25])
    return np.concatenate(out)


def segments_gap(x, p):
    """Smallest distance from points p to the wire polylines x."""
    best = np.inf
    for w in x:
        d, rel = np.diff(w, axis=0), p[:, None] - w[None, :-1]
        s = np.clip((rel * d).sum(2) / (d * d).sum(1), 0, 1)
        best = min(best, np.linalg.norm(rel - s[..., None] * d, axis=2).min())
    return float(best)


def strips(r):
    """Gap from the leaving PIP strip to the arriving MCP strip on the same motor back."""
    return routes.box_gap(routes.out_strip(r), routes.in_strip(routes.route('index_mcp')))


def own(x, r, name, q):
    """Loose wire against the two held strips it does not belong to at that point: skip the first 3 mm of run."""
    T, gap = np.linalg.inv(routes._relative(name, float(q))), np.inf
    for w in x:
        s = np.r_[0, np.linalg.norm(np.diff(w, axis=0), axis=1).cumsum()]
        gap = min(gap, routes.point_gap(w[s > 3., 1:], routes.out_strip(r)).min())
        v = w @ T[:3, :3].T + T[:3, 3]
        gap = min(gap, routes.point_gap(v[s < s[-1] - 3., 1:], routes.in_strip(r)).min())
    return float(gap - routes.OD / 2)


def follow(name, r, angles, nodes=26, iters=200, tol=1e-4):
    """Four wires in contact through a list of angles, starting from a flat layer at the first."""
    q, L = angles[0], lengths(name, r)
    h = L / (nodes - 1)
    s, L0 = routes.start_strip(r), routes.wire_length(name, r)
    c0, c1, h0 = routes.start_strip(r, [0.]), routes.ends(name, q, r, [0.]), np.array([L0 / (nodes - 1)])
    c, _ = rod.relax(rod.pin(rod.seed(c0[0], c1[0], L0, nodes)[None], c0, c1, h0), h0, routes.OD, routes.obstacles(name, q), 60, 1e-3)
    x, last, out = routes.nest(c[0], s, routes.ends(name, q, r))[0], q, {}
    for q in angles:
        x = rod.pin(routes.carry(x, name, last, q), s, routes.ends(name, q, r), h)
        x, info = rod.relax(x, h, routes.OD, routes.obstacles(name, q), iters, tol)
        out[float(q)], last = (x, info), q
    return out


def radius(x):
    return float(1 / np.linalg.norm(rod.curvature(x), axis=2).max())


SPAN = np.array([25., .5, .8, 1.2, 1.2, 25., 1.5, .4])        # one unit of change per layout number, KEYS order


class Program:
    """Best worst-case knit left with bend radius, foil and row gaps as hard limits, by trust-region linear programs."""
    def __init__(self, folder, poses, digits, nodes, floor, extra=(0., 80., 95., 110.), rows=.6, mcp=.45, flat=.03):
        self.gloves = {p: Glove(folder / f'skin_{p}.npz') for p in poses}
        self.poses, self.digits, self.nodes = poses, digits, nodes
        self.floor, self.extra, self.rows, self.mcp, self.flat = floor, extra, rows, mcp, flat

    def shapes(self, r, warm=None, tol=1e-5):
        out = {}
        for d in self.digits:
            name = f'{d}_pip'
            angles = sorted({*(float(profile.pose(p)[name]) for p in self.poses), *self.extra})
            if warm is None:
                out[d] = {q: x for q, (x, _) in follow(name, r, angles, self.nodes, 400, tol).items()}
                continue
            h, s = lengths(name, r) / (self.nodes - 1), routes.start_strip(r)
            out[d] = {q: rod.relax(rod.pin(x.copy(), s, routes.ends(name, q, r), h), h, routes.OD, routes.obstacles(name, q), 80, tol)[0]
                      for q, x in warm[d].items()}
        return out

    def values(self, r, S):
        """Knit left per digit, pose and wire. Then everything that has a floor, as value minus floor."""
        K, G = [], [foil(r) - MARGIN - .005, strips(r) - self.rows, r.slack - abs(r.skew) * routes.OFFSETS[-1] - .1]
        for d in self.digits:
            name = f'{d}_pip'
            h = lengths(name, r) / (self.nodes - 1)
            G += [1e3 * max(-.003, stiffness(S[d][q], h)) - self.flat for q in (0., 95., 110.)]
            for p in self.poses:
                x = S[d][float(profile.pose(p)[name])]
                K += list(self.gloves[p].left(world(x, name, p))[0].reshape(4, -1).min(1).clip(-9, 9))
            for x in S[d].values():
                G += list(1 / np.linalg.norm(rod.curvature(x), axis=2).max(1) - self.floor)
            G.append(min(segments_gap(x, mcp_wires(d)) for x in S[d].values()) - routes.OD - self.mcp)
        return np.array(K), np.array(G)

    @staticmethod
    def merit(K, G):
        return K.min() - 1.5 * np.maximum(0, -G).max()

    def run(self, r, seconds, size=.3, log=print):
        from scipy.optimize import linprog
        t0, v = time.time(), np.array([getattr(r, k) for k in KEYS])
        S = self.shapes(r)
        K, G = self.values(r, S)
        step, fresh = .02 * SPAN, True
        while time.time() - t0 < seconds and size > .01:
            if fresh:
                JK, JG = [], []
                for k in range(8):
                    w = v + step[k] * np.eye(8)[k]
                    q = routes.Route(*map(float, w))
                    k1, g1 = self.values(q, self.shapes(q, S))
                    JK.append((k1 - K) / .02), JG.append((g1 - G) / .02)
                JK, JG = np.array(JK).T, np.array(JG).T
            n, m = len(K), len(G)
            # Unknowns: scaled step (8), worst knit t, worst limit violation u.
            A = np.block([[-JK, np.ones((n, 1)), np.zeros((n, 1))], [-JG, np.zeros((m, 1)), -np.ones((m, 1))]])
            lp = linprog(np.r_[np.zeros(8), -1, 3], A, np.r_[K, G], bounds=[(-size, size)] * 8 + [(-9, 9), (0, 99)])
            q = routes.Route(*map(float, v + lp.x[:8] * SPAN))
            S1 = self.shapes(q, S)
            K1, G1 = self.values(q, S1)
            fresh = self.merit(K1, G1) > self.merit(K, G) + 1e-4
            if fresh:
                v, r, S, K, G, size = v + lp.x[:8] * SPAN, q, S1, K1, G1, min(size * 1.5, 1.)
            else:
                size /= 3
        S = self.shapes(r)                                   # fresh start, so a carried shape cannot flatter the result
        K, G = self.values(r, S)
        log('knit %.3f limits %.3f size %.3f' % (K.min(), G.min(), size), 'Route(%s)' % ', '.join('%.3f' % x for x in v),
            '%.0f s' % (time.time() - t0), flush=True)
        return r, float(K.min()), float(G.min())


def climb(a):
    """Climb from the start, then from random starts near it. Every result is appended to climb.jsonl."""
    prog = Program(a.out, a.poses, a.digits, a.nodes, a.floor, mcp=a.mcp)
    r = ROUTES[a.start] if a.start in ROUTES else routes.Route(*map(float, a.start.split(',')))
    base, rng, t0, first = np.array([getattr(r, k) for k in KEYS]), np.random.default_rng(a.seed), time.time(), True
    while time.time() - t0 < a.seconds:
        v = base if first else base + rng.normal(size=8) * SPAN * rng.choice([.05, .1, .2])
        first = False
        try:
            r, k, g = prog.run(routes.Route(*map(float, v)), a.seconds - (time.time() - t0), a.size)
        except (np.linalg.LinAlgError, ValueError, TypeError):      # no usable shape or no linear step from here
            continue
        with (a.out / 'climb.jsonl').open('a') as f:
            f.write(json.dumps(dict(route=vars(r), knit=k, limits=g, nodes=a.nodes, floor=a.floor, poses=a.poses, digits=a.digits)) + '\n')


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('piece', choices=('climb',))
    p.add_argument('--out', type=Path, required=True)
    p.add_argument('--seconds', type=float, default=45)
    p.add_argument('--seed', type=int, default=0)
    p.add_argument('--start', default='pip175')
    p.add_argument('--size', type=float, default=.1)
    p.add_argument('--floor', type=float, default=7.03)
    p.add_argument('--mcp', type=float, default=.42, help='smallest gap to the MCP wires on the same motor, mm')
    p.add_argument('--nodes', type=int, default=44)
    p.add_argument('--poses', nargs='+', default=['neutral', 'rest', 'hero'])
    p.add_argument('--digits', nargs='+', default=['middle'])
    a = p.parse_args()
    globals()[a.piece](a)
