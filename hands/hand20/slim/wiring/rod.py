"""Static shapes of loose insulated wires, as inextensible elastic rods (mm).

Every wire is a chain of nodes with both ends clamped in position and
direction. The solver minimises bending energy subject to near-rigid length,
wire to wire contact and one-sided obstacles. It uses unit bending stiffness,
so shapes do not depend on the wire. There is no friction, gravity, torsion,
preset curl or plasticity, and nothing here predicts flex life.
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

STRETCH = 4000.   # axial over bending stiffness, 1/mm^2. Keeps strain below 1e-3.
CONTACT = 400.    # penalty per mm of penetration, 1/mm^3


@dataclass(frozen=True)
class Wall:
    """Half space, points need normal . x >= offset + wire radius."""
    normal: tuple
    offset: float

    def gap(self, x):
        n = np.asarray(self.normal, float)
        return x @ n - self.offset, np.broadcast_to(n, x.shape)


@dataclass(frozen=True)
class Can:
    """Finite solid cylinder. frame maps local +X (axis) to the route frame."""
    frame: np.ndarray
    x0: float
    x1: float
    radius: float

    def gap(self, x):
        R, o = self.frame[:3, :3], self.frame[:3, 3]
        p = (x - o) @ R
        rho = np.hypot(p[:, 1], p[:, 2])
        safe = np.maximum(rho, 1e-9)
        radial = np.stack((0 * rho, p[:, 1] / safe, p[:, 2] / safe), 1)
        dr = rho - self.radius
        mid = (self.x0 + self.x1) / 2
        da = np.abs(p[:, 0] - mid) - (self.x1 - self.x0) / 2
        axial = np.stack((np.sign(p[:, 0] - mid), 0 * rho, 0 * rho), 1)
        # Outside an edge the true distance is Euclidean. Inside take the nearer face.
        both = (dr > 0) & (da > 0)
        d = np.where(both, np.hypot(np.maximum(dr, 0), np.maximum(da, 0)),
                     np.maximum(dr, da))
        n = np.where((dr > da)[:, None], radial, axial)
        edge = (np.maximum(dr, 0)[:, None] * radial + np.maximum(da, 0)[:, None] * axial)
        n = np.where(both[:, None], edge / np.maximum(d, 1e-9)[:, None], n)
        return d, n @ R.T


@dataclass(frozen=True)
class Box:
    """Solid block lo..hi in its own frame."""
    frame: np.ndarray
    lo: tuple
    hi: tuple

    def gap(self, x):
        R, o = self.frame[:3, :3], self.frame[:3, 3]
        lo, hi = np.asarray(self.lo, float), np.asarray(self.hi, float)
        p = (x - o) @ R
        q = p - (lo + hi) / 2
        d = np.abs(q) - (hi - lo) / 2
        out = np.maximum(d, 0)
        dist = np.linalg.norm(out, axis=1)
        sign = np.where(q < 0, -1., 1.)
        face = np.eye(3)[d.argmax(1)]
        n = np.where((dist > 0)[:, None], out / np.maximum(dist, 1e-9)[:, None], face) * sign
        return np.where(dist > 0, dist, d.max(1)), n @ R.T


@dataclass(frozen=True, eq=False)
class Field:
    """Sampled signed distance to arbitrary solids, trilinear between samples."""
    values: np.ndarray
    lo: np.ndarray
    step: float
    margin: float = 0.

    def gap(self, x):
        n = np.array(self.values.shape)
        u = (x - self.lo) / self.step
        inside = ((u >= 0) & (u <= n - 1.001)).all(1)
        u = np.clip(u, 0, n - 1.001)
        i = u.astype(int)
        f = u - i
        d, g = np.zeros(len(x)), np.zeros((len(x), 3))
        for c in np.ndindex(2, 2, 2):
            w = np.where(c, f, 1 - f)
            v = self.values[tuple((i + c).T)]
            d += v * w.prod(1)
            for k in range(3):
                g[:, k] += v * (1 if c[k] else -1) * np.delete(w, k, 1).prod(1)
        g /= np.maximum(np.linalg.norm(g, axis=1), 1e-6)[:, None]
        return np.where(inside, d - self.margin, 1e3), g


def bezier(p0, t0, p1, t1, n, reach):
    s = np.linspace(0, 1, n)[:, None]
    a, b = p0 + reach * t0, p1 - reach * t1
    return ((1-s)**3*p0 + 3*(1-s)**2*s*a + 3*(1-s)*s*s*b + s**3*p1)


def seed(start, end, length, n):
    """Cubic start curve whose length is close to the wire length."""
    (p0, t0), (p1, t1) = start, end
    lo, hi = .02 * length, 2.5 * length
    for _ in range(50):
        mid = (lo + hi) / 2
        c = bezier(p0, t0, p1, t1, 200, mid)
        if np.linalg.norm(np.diff(c, axis=0), axis=1).sum() < length:
            lo = mid
        else:
            hi = mid
    c = bezier(p0, t0, p1, t1, 800, lo)
    s = np.r_[0, np.linalg.norm(np.diff(c, axis=0), axis=1).cumsum()]
    u = np.linspace(0, s[-1], n)
    return np.stack([np.interp(u, s, c[:, k]) for k in range(3)], 1)


def pin(x, starts, ends, step):
    """Fix the first and last two nodes of each wire."""
    for w, ((p0, t0), (p1, t1)) in enumerate(zip(starts, ends)):
        x[w, 0], x[w, 1] = p0, p0 + step[w] * t0
        x[w, -1], x[w, -2] = p1, p1 - step[w] * t1
    return x


def _assemble(x, h, diameter, walls):
    """Energy, gradient and Gauss-Newton matrix. x is (batch, wires, nodes, 3)."""
    B, W, N, _ = x.shape
    I = np.eye(3)
    H, g = np.zeros((B, W, N, W, N, 3, 3)), np.zeros((B, W, N, 3))
    v = np.arange(W)[:, None]
    e = np.diff(x, axis=2)
    ln = np.linalg.norm(e, axis=3, keepdims=True)
    t = e / ln
    hh = h[..., None, None]
    # Near-rigid length.
    r = ln / hh - 1
    E = .5 * STRETCH * (hh * r**2).sum((1, 2, 3))
    f = STRETCH * r * t
    g[:, :, :-1] -= f
    g[:, :, 1:] += f
    K = (STRETCH / hh)[..., None] * t[..., :, None] * t[..., None, :]
    a = np.arange(N - 1)[None]
    H[:, v, a, v, a] += K
    H[:, v, a+1, v, a+1] += K
    H[:, v, a, v, a+1] -= K
    H[:, v, a+1, v, a] -= K
    # Bending, from the change of unit tangent at each inner node.
    P = (I - t[..., :, None] * t[..., None, :]) / ln[..., None]
    d = t[:, :, 1:] - t[:, :, :-1]
    E += .5 * (d**2 / hh).sum((1, 2, 3))
    J = (P[:, :, :-1], -P[:, :, :-1] - P[:, :, 1:], P[:, :, 1:])
    n0 = np.arange(N - 2)[None]
    for m in range(3):
        g[:, :, m:N-2+m] += np.einsum('bwkra,bwkr->bwka', J[m], d) / hh
        for q in range(3):
            H[:, v, n0+m, v, n0+q] += (J[m].swapaxes(3, 4) @ J[q]) / hh[..., None]
    # Obstacles. The two clamped nodes at each end do not count.
    n1 = np.arange(N)[None]
    for wall in walls:
        gap, nn = wall.gap(x.reshape(-1, 3))
        r = np.minimum(gap.reshape(B, W, N) - diameter / 2, 0)
        r[:, :, :2] = r[:, :, -2:] = 0
        nn = nn.reshape(B, W, N, 3)
        E += .5 * CONTACT * (r**2).sum((1, 2))
        g += CONTACT * r[..., None] * nn
        H[:, v, n1, v, n1] += (CONTACT * (r < 0)[..., None, None]
                               * nn[..., :, None] * nn[..., None, :])
    # Wire against wire, each free node to the nearest point of the other wire.
    for i in range(W):
        for j in range(W):
            if i == j:
                continue
            p, base, seg = x[:, i, 2:-2], x[:, j, :-1], e[:, j]
            rel = p[:, :, None] - base[:, None]
            s = np.clip((rel * seg[:, None]).sum(3) / (seg**2).sum(2)[:, None], 0, 1)
            away = rel - s[..., None] * seg[:, None]
            dist = np.linalg.norm(away, axis=3)
            k = dist.argmin(2)
            near = np.take_along_axis(dist, k[..., None], 2)[..., 0]
            b, row = np.nonzero(near < diameter)
            if not len(b):
                continue
            kk, r = k[b, row], near[b, row] - diameter
            nn = away[b, row, kk] / np.maximum(near[b, row], 1e-9)[:, None]
            sk = s[b, row, kk]
            c = CONTACT / 2
            np.add.at(E, b, .5 * c * r**2)
            terms = ((i, row + 2, np.ones_like(sk)), (j, kk, sk - 1), (j, kk + 1, -sk))
            outer = c * nn[:, :, None] * nn[:, None, :]
            for w1, n_1, c1 in terms:
                np.add.at(g, (b, w1, n_1), (c * r * c1)[:, None] * nn)
                for w2, n_2, c2 in terms:
                    np.add.at(H, (b, w1, n_1, w2, n_2), (c1 * c2)[:, None, None] * outer)
    m = W * (N - 4) * 3
    A = H[:, :, 2:-2, :, 2:-2].transpose(0, 1, 2, 5, 3, 4, 6).reshape(B, m, m)
    return E, g[:, :, 2:-2].reshape(B, m), A


def relax_many(x, step, diameter, walls=(), iters=80, tol=1e-4):
    """Relax a batch of independent bundles, x is (batch, wires, nodes, 3).

    Damped Gauss-Newton to a stable local minimum with clamped ends. Obstacles
    are shared by the batch. Returns shapes, energies and the largest leftover
    force per bundle.
    """
    x = np.array(x, float)
    B, W, N, _ = x.shape
    h = np.broadcast_to(np.asarray(step, float), (B, W)).copy()
    mu = np.full(B, 1e-2)
    E, g, A = _assemble(x, h, diameter, walls)
    live, one = np.ones(B, bool), np.eye(A.shape[1])
    for _ in range(iters):
        live &= np.abs(g).max(1) > tol
        if not live.any():
            break
        k = np.flatnonzero(live)
        dx = np.linalg.solve(A[k] + mu[k, None, None] * one, -g[k][..., None])[..., 0]
        dx *= np.minimum(1, .4 / np.maximum(np.abs(dx).max(1, keepdims=True), 1e-12))
        y = x[k].copy()
        y[:, :, 2:-2] += dx.reshape(len(k), W, N - 4, 3)
        E1, g1, A1 = _assemble(y, h[k], diameter, walls)
        ok = E1 <= E[k] + 1e-12
        j = k[ok]
        x[j], E[j], g[j], A[j] = y[ok], E1[ok], g1[ok], A1[ok]
        mu[j] = np.maximum(mu[j] / 3, 1e-6)
        mu[k[~ok]] *= 5
        live[mu > 1e9] = False
    return x, E, np.abs(g).max(1)


def relax(x, step, diameter, walls=(), iters=250, tol=1e-5):
    """One bundle, x is (wires, nodes, 3)."""
    y, E, res = relax_many(np.asarray(x)[None], step, diameter, walls, iters, tol)
    return y[0], dict(energy=float(E[0]), residual=float(res[0]))


def curvature(x):
    """Node curvature vectors, 1/mm. Shape (wires, nodes-2, 3)."""
    e = np.diff(x, axis=1)
    ln = np.linalg.norm(e, axis=2, keepdims=True)
    t = e / ln
    mid = (ln[:, 1:] + ln[:, :-1]) / 2
    # Use 2 tan(a/2), which is exact for a polygon inscribed in a circle.
    c = np.clip((t[:, 1:] * t[:, :-1]).sum(2, keepdims=True), -1, 1)
    return (t[:, 1:] - t[:, :-1]) * np.sqrt(2 / (1 + c)) / mid


def spacing(x):
    """Smallest centre distance between different wires of one bundle."""
    best = np.inf
    for i in range(len(x)):
        for j in range(len(x)):
            if i != j:
                q, d = x[j, :-1], np.diff(x[j], axis=0)
                rel = x[i][:, None] - q[None]
                s = np.clip((rel * d).sum(2) / (d * d).sum(1), 0, 1)
                best = min(best, np.linalg.norm(rel - s[..., None] * d, axis=2).min())
    return float(best)

