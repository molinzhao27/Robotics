"""Cuts square to a finger bone, read as closed loops so a one-piece glove never lends one finger another's skin."""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components

from .hand import FINGERS, Hand

REACH = 45.         # mm around the bone that is searched
STEP = .5
THICK = 36.         # no digit is this wide or deep, so a larger loop has run into the palm


def weld(q):
    """Vertex numbers by position (0.1 micron), so neighbouring triangles share the exact same edge and loops close."""
    k = np.round(q.reshape(-1, 3) * 1e4).astype(np.int64)
    k -= k.min(0) if len(k) else 0
    if len(k) and k.max() >= 1 << 21:
        raise ValueError('Region too large to weld')
    return np.unique(k[:, 0] << 42 | k[:, 1] << 21 | k[:, 2], return_inverse=True)[1].reshape(-1, 3)


@dataclass(frozen=True)
class Section:
    """Distances from the bone line, mm. right is toward the little finger, top toward the back of the hand."""
    left: float
    right: float
    top: float
    bottom: float
    joined: bool        # skin runs on into a neighbour or the palm, so this is not a finger width

    @property
    def width(self):
        return self.left + self.right

    @property
    def depth(self):
        return self.top + self.bottom


class Cuts:
    """Cuts one digit of one hand. `keep` limits the triangles, for example to the cover."""

    def __init__(self, hand: Hand, digit: str, keep=None, reach=REACH, span=None):
        g = hand.rig[digit]
        self.hand, self.digit, self.g = hand, digit, g
        self.o, self.a, self.u = g.points[0], g.a, g.u
        self.dir = np.cross(self.a, self.u)
        self.L = float(g.lengths.sum())
        lo, hi = span or (-12., self.L + 8.)
        B = np.column_stack([self.a, self.dir, self.u])
        first, r = (hand.tri[:, 0] - self.o) @ B, hand.size
        near = (np.abs(first[:, 0]) < reach + r) & (np.abs(first[:, 1]) < reach + r) & (first[:, 2] > lo - r) & (first[:, 2] < hi + r)
        if keep is not None:
            near &= keep
        q = (hand.tri[near] - self.o) @ B
        self.q, self.ix = q, weld(q)
        self.lo, self.hi = q[:, :, 2].min(1), q[:, :, 2].max(1)
        self.order = np.argsort(self.lo)
        self.lines = {d: ((r.points - self.o) @ np.column_stack([self.a, self.dir, self.u])) for d, r in hand.rig.items()}

    def loops(self, s):
        """Bounds (x0,x1,z0,z1) of every closed loop in the cut `s` mm past the first joint."""
        c = self.order[:np.searchsorted(self.lo[self.order], s)]
        c = c[self.hi[c] >= s]
        if not len(c):
            return np.empty((0, 4))
        q, ix, up = self.q[c], self.ix[c], self.q[c][:, :, 2] >= s
        P, K = [], []
        for i, j in ((0, 1), (1, 2), (2, 0)):
            m = up[:, i] != up[:, j]
            p, r = q[m, i], q[m, j]
            P.append((np.flatnonzero(m), p + ((s - p[:, 2]) / (r[:, 2] - p[:, 2]))[:, None] * (r - p)))
            K.append(np.sort(np.column_stack([ix[m, i], ix[m, j]]), 1))
        tri, pts = np.concatenate([p[0] for p in P]), np.concatenate([p[1] for p in P])
        if not len(pts):
            return np.empty((0, 4))
        K = np.concatenate(K)
        node = np.unique(K[:, 0] << 32 | K[:, 1], return_inverse=True)[1].ravel()
        pair = node[np.argsort(tri, kind='stable')].reshape(-1, 2)      # each cut triangle has exactly two crossings
        n = node.max() + 1
        k, lab = connected_components(coo_matrix((np.ones(len(pair)), pair.T), (n, n)), directed=False)
        lab, out = lab[node], np.empty((k, 4))
        for col, axis, op in ((0, 0, np.minimum), (1, 0, np.maximum), (2, 1, np.minimum), (3, 1, np.maximum)):
            out[:, col] = np.inf if op is np.minimum else -np.inf
            op.at(out[:, col], lab, pts[:, axis])
        return out

    def _others(self, s):
        """Where the other bone lines cross this cut."""
        out = {}
        for d, p in self.lines.items():
            if d == self.digit:
                continue
            for a, b in zip(p, p[1:]):
                if min(a[2], b[2]) <= s <= max(a[2], b[2]) and a[2] != b[2]:
                    out[d] = (a + (s - a[2]) / (b[2] - a[2]) * (b - a))[:2]
            if d in FINGERS and self.digit in FINGERS and s < p[0, 2]:       # knuckle further on: palm side of it
                out[d] = p[0, :2]
        return out

    def at(self, s) -> Section | None:
        B = self.loops(s)
        if not len(B):
            return None
        mid = np.column_stack([B[:, 0] + B[:, 1], B[:, 2] + B[:, 3]]) / 2
        mine = np.hypot(*mid.T)
        other = self._others(s)
        across = np.zeros(len(B), bool)
        for x, z in other.values():
            mine = np.where(np.hypot(mid[:, 0] - x, mid[:, 1] - z) < np.hypot(*mid.T), np.inf, mine)
            across |= (B[:, 0] < x) & (B[:, 1] > x) & (B[:, 2] < z) & (B[:, 3] > z)
        holds = (B[:, 0] < 0) & (B[:, 1] > 0) & (B[:, 2] < 0) & (B[:, 3] > 0)
        joined = bool((across & holds).any())
        pick = (np.isfinite(mine) & (mine < 14)) | holds
        if not pick.any():
            return None
        B = B[pick]
        left, right, low, top = B[:, 0].min(), B[:, 1].max(), B[:, 2].min(), B[:, 3].max()
        joined |= bool(max(right - left, top - low) > THICK)
        return Section(float(-left), float(right), float(top), float(-low), joined)

    def end(self):
        """How far the surface reaches along the bone, mm past the first joint. Minus infinity if nothing is there."""
        q = self.q.reshape(-1, 3)
        return float(q[np.hypot(q[:, 0], q[:, 1]) < 7., 2].max(initial=-np.inf))

    def profile(self, start=-6., step=STEP):
        """Rows of s, left, right, top, bottom, joined from the first joint to the tip."""
        rows = []
        if self.end() <= start:
            return np.empty((0, 6))
        for s in np.r_[np.arange(start, self.end() - .02, step), self.end() - .02]:
            r = self.at(s)
            if r:
                rows.append((s, r.left, r.right, r.top, r.bottom, r.joined))
        return np.array(rows, float)


def stations(g) -> dict[str, float]:
    """Named cuts at fixed places on the joint model, so they do not slide when a tip is longer or shorter."""
    a, b, c = g.lengths
    return {'MCP': 0., 'mid proximal': a / 2, 'PIP': a, 'mid middle': a + b / 2, 'DIP': a + b,
            'pad start': a + b + .35 * c, 'pad centre': a + b + .5 * c, 'pad end': a + b + .65 * c,
            'tip 75 %': a + b + .75 * c, 'tip 85 %': a + b + .85 * c}
