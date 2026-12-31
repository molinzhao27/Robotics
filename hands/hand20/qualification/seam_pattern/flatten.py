"""Lay one panel of the skin flat with the least stretch.

Every triangle has a wanted flat shape: its true size on the hand, made smaller
by the ease along and round the digit it sits on. Triangles are turned, never
resized, until they fit together as well as they can (as rigid as possible).
Seam edges count much more than the inside, so both panels of a seam keep the
length of the one 3D line they share.
"""
from __future__ import annotations

import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.linalg import splu

from slim import profile

SEAM_WEIGHT = 400.               # how much more a seam edge counts than an inside edge
SPREAD = 3.                      # extra cost of a 10 % strain, growing with its square
LOOSE = 2.                       # extra cost of cloth that would lie loose and wrinkle
FIRM = 3.                        # how much more a firm rim counts than another seam edge


def along(p, frames=None) -> np.ndarray:
    """Unit direction 'along the digit' at each point: thumb axis on the thumb, hand axis elsewhere."""
    F = frames or profile.frames('neutral')
    T = F['thumb_mcp']
    q = (p - T[:3, 3]) @ T[:3, :3]
    w = np.clip((q[:, 1] + 22.) / 22., 0, 1) * (np.hypot(q[:, 0], q[:, 2]) < 24.) * (p[:, 0] < -46.)
    d = (1 - w)[:, None] * np.array([0., 1., 0.]) + w[:, None] * T[:3, 1]
    return d / np.linalg.norm(d, axis=1, keepdims=True)


def wanted(V, F, axial, girth, frames=None) -> np.ndarray:
    """Flat corner positions (n, 3, 2) of each triangle after ease. X runs round, Y along."""
    P = V[F]
    n = np.cross(P[:, 1] - P[:, 0], P[:, 2] - P[:, 0])
    n /= np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-15)
    a = along(P.mean(1), frames)
    a = a - n * (a * n).sum(1, keepdims=True)
    small = np.linalg.norm(a, axis=1) < .15                 # facing straight along the digit, any direction will do
    a[small] = np.cross(n[small], [1., 0., 0.])
    a /= np.linalg.norm(a, axis=1, keepdims=True)
    b = np.cross(a, n)                                      # with n toward the viewer: b right, a up
    R = P - P.mean(1, keepdims=True)
    return np.stack([girth * (R * b[:, None]).sum(2), axial * (R * a[:, None]).sum(2)], axis=2)


def _boundary(F):
    e = F[:, [0, 1, 1, 2, 2, 0]].reshape(-1, 2)
    key = np.sort(e, axis=1)
    _, i, c = np.unique(key, axis=0, return_index=True, return_counts=True)
    return e[i[c == 1]]


def loop(F) -> np.ndarray:
    """The one closed edge of a panel, in order, cloth on the left when seen from outside."""
    nxt = dict(_boundary(F).tolist())
    start = next(iter(nxt))
    out, v = [start], nxt[start]
    while v != start:
        out.append(v)
        v = nxt[v]
    if len(out) != len(nxt):
        raise ValueError('The panel edge is not one closed loop')
    return np.array(out)


def start(V, F) -> np.ndarray:
    """The panel seen from straight outside, hand axis up."""
    n = np.cross(V[F[:, 1]] - V[F[:, 0]], V[F[:, 2]] - V[F[:, 0]]).sum(0)
    n /= np.linalg.norm(n)
    y = np.array([0., 1., 0.]) - n * n[1]
    y /= np.linalg.norm(y)
    return np.c_[V @ np.cross(y, n), V @ y]


class Sheet:
    """One panel being laid flat."""

    def __init__(self, V, F, W, seam=SEAM_WEIGHT, U=None, firm=None):
        self.F, self.W, self.n, self.m, self.seam = F, W, len(V), len(F), seam
        self.U = start(V, F) if U is None else U
        ij = np.array([(1, 2), (2, 0), (0, 1)])              # edge opposite each corner
        self.e = W[:, ij[:, 1]] - W[:, ij[:, 0]]             # (m, 3, 2)
        u, v = W[:, ij[:, 0]] - W, W[:, ij[:, 1]] - W
        cot = (u * v).sum(2) / np.maximum(np.abs(u[..., 0] * v[..., 1] - u[..., 1] * v[..., 0]), 1e-9)
        self.cot = np.clip(cot, .02, 20.) / 2
        self.I, self.J = F[:, ij[:, 0]].ravel(), F[:, ij[:, 1]].ravel()
        pos = {(min(q), max(q)): k for k, q in enumerate(np.c_[self.I, self.J].tolist())}
        self.rim = np.array([pos[min(q), max(q)] for q in _boundary(F).tolist()])
        self.rest = np.linalg.norm(self.e.reshape(-1, 2)[self.rim], axis=1)
        self.rw = seam / np.maximum(self.rest, .05) * np.median(np.linalg.norm(self.e, axis=2))
        if firm is not None:                                 # rim edges with both ends marked keep their length more strictly
            self.rw = self.rw * np.where(firm[self.I[self.rim]] & firm[self.J[self.rim]], FIRM, 1.)
        self.k = None
        self.weigh()

    def weigh(self, loose=0., spread=0.):
        """Raise the cost of badly strained triangles, so strain spreads out as it does in knit.

        `loose` acts on cloth that would lie loose and wrinkle, `spread` on any large strain.
        """
        k = np.ones(self.m)
        if loose or spread:
            s = np.linalg.svd(gradients(self.U, self.F, self.W), compute_uv=False) - 1
            k += loose * np.clip(s[:, 0], 0, .10) / .05 + spread * np.clip(np.abs(s).max(1) / .10, 0, 8.) ** 2
            self.k = k = k if self.k is None else np.sqrt(k * self.k)       # halfway, so it settles
        self.c = self.cot * k[:, None]
        w, I, J, R = self.c.ravel(), self.I, self.J, self.rim
        a, b, c = np.r_[I, I[R]], np.r_[J, J[R]], np.r_[w, self.rw]
        L = coo_matrix((np.r_[c, c, -c, -c, 1e-3], (np.r_[a, b, a, b, 0], np.r_[a, b, b, a, 0])), (self.n,) * 2)
        self.solve = splu(L.tocsc())

    def step(self) -> float:
        I, J, R, e, U = self.I, self.J, self.rim, self.e, self.U
        d = (U[J] - U[I]).reshape(self.m, 3, 2)
        S = np.einsum('mk,mki,mkj->mij', self.c, d, e)       # best turn of each wanted triangle, never mirrored
        a, b = S[:, 0, 0] + S[:, 1, 1], S[:, 1, 0] - S[:, 0, 1]
        h = np.maximum(np.hypot(a, b), 1e-12)
        a, b = (a / h)[:, None], (b / h)[:, None]
        t = np.stack([a * e[..., 0] - b * e[..., 1], b * e[..., 0] + a * e[..., 1]], axis=2).reshape(-1, 2) * self.c.reshape(-1, 1)
        q = U[J[R]] - U[I[R]]
        q *= (self.rest * self.rw / np.maximum(np.linalg.norm(q, axis=1), 1e-12))[:, None]
        rhs = np.zeros((self.n, 2))
        for i in (0, 1):
            rhs[:, i] += np.bincount(J, t[:, i], self.n) - np.bincount(I, t[:, i], self.n) \
                + np.bincount(J[R], q[:, i], self.n) - np.bincount(I[R], q[:, i], self.n)
        new = self.solve.solve(rhs)
        new += U.mean(0) - new.mean(0)
        self.U = new
        return float(np.abs(new - U).max())

    def settle(self, rounds, stop=5e-4):
        for k in range(rounds):
            if self.step() < stop:
                break
        return self


def gradients(U, F, W) -> np.ndarray:
    """Per triangle, the 2x2 map from its wanted flat shape to where it ended up."""
    A = np.stack([W[:, 1] - W[:, 0], W[:, 2] - W[:, 0]], axis=2)
    P = U[F]
    return np.stack([P[:, 1] - P[:, 0], P[:, 2] - P[:, 0]], axis=2) @ np.linalg.inv(A)


def lay_flat(V, F, axial, girth, seam=SEAM_WEIGHT, loose=LOOSE, spread=SPREAD, firm=None) -> tuple[np.ndarray, np.ndarray]:
    """Flat position of each vertex, and the wanted triangles it was fitted to. `firm` marks vertices of a rim that must not grow."""
    W = wanted(V, F, axial, girth)
    s = Sheet(V, F, W, seam=seam, firm=firm)
    s.settle(25)
    for _ in range(10):
        s.weigh(loose, spread)
        s.settle(15)
    s.settle(60)
    return s.U, W
