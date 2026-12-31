"""Orthographic CPU renderer: soft shading with ink outlines. NumPy only."""
from __future__ import annotations

import hashlib

import numpy as np
from PIL import Image

LIGHTS = ((np.array([-.42, .62, .66]), .50), (np.array([.75, .05, .55]), .16))
DRAWN = {}                  # finished pictures by content, so both papers share one render
INK = np.array([.12, .14, .15], np.float32)


def camera(view, up) -> np.ndarray:
    """Rows are right, up, toward the viewer."""
    f = np.array(view, float) / np.linalg.norm(view)
    r = np.cross(up, f)
    r /= np.linalg.norm(r)
    return np.stack([r, np.cross(f, r), f])


def rgb(c: str) -> np.ndarray:
    return np.array([int(c[i:i + 2], 16) / 255 for i in (1, 3, 5)], np.float32)


def corner_normals(V, F, limit=.86):
    """Face normals averaged across soft edges only."""
    T = V[F]
    n = np.cross(T[:, 1] - T[:, 0], T[:, 2] - T[:, 0])
    a = np.linalg.norm(n, axis=1)
    n /= a[:, None] + 1e-12
    out = np.repeat(n[:, None], 3, 1).reshape(-1, 3)
    key = np.unique(np.round(V, 4), axis=0, return_inverse=True)[1].ravel()[F].ravel()
    order = np.argsort(key, kind='stable')
    cuts = np.flatnonzero(np.diff(key[order])) + 1
    for group in np.split(order, cuts):
        t = group // 3
        w = (n[t] @ n[t].T > limit) * a[t][None]
        g = w @ n[t]
        out[group] = g / (np.linalg.norm(g, axis=1)[:, None] + 1e-12)
    return n, a, out.reshape(-1, 3, 3)


class Shot:
    """Collect meshes in mm, then draw them at an exact paper scale.

    step is the smallest height change, in mm, that gets an outline."""

    def __init__(self, view, up, scale, dpi=150, ss=2, line=.16, step=.35):
        self.R, self.scale, self.ss, self.line, self.step = camera(view, up), scale, ss, line, step
        self.k = scale * dpi / 25.4 * ss                   # supersampled px per model mm
        self.items = []

    def add(self, mesh, color, offset=(0, 0, 0)):
        self.items.append((np.asarray(mesh.vertices) + np.asarray(offset, float), np.asarray(mesh.faces), rgb(color)))
        return self

    def bounds(self):
        q = np.vstack([v @ self.R.T for v, _, _ in self.items])[:, :2]
        return q.min(0), q.max(0)

    def draw(self, pad=1.):
        """Transparent image. Sets .size (paper mm) and enables at()."""
        lo, hi = self.bounds()
        self.lo, self.hi = lo - pad / self.scale, hi + pad / self.scale
        W, H = (np.ceil((self.hi - self.lo) * self.k / self.ss).astype(int) * self.ss)
        self.size = (W / self.k * self.scale, H / self.k * self.scale)
        h = hashlib.sha256(repr((self.k, self.ss, self.line, self.step, self.scale, W, H, self.lo.tolist(), self.hi.tolist())).encode() + self.R.tobytes())
        for v, F, col in self.items:
            h.update(repr((v.shape, F.shape)).encode() + v.tobytes() + F.tobytes() + col.tobytes())
        key = h.digest()
        if key not in DRAWN:
            DRAWN[key] = self._draw(W, H)
        return DRAWN[key]

    def _draw(self, W, H):
        Z = np.full((H, W), -1e9, np.float32)
        N, C, ID = np.zeros((H, W, 3), np.float32), np.zeros((H, W, 3), np.float32), np.full((H, W), -1, np.int16)
        for i, (v, F, col) in enumerate(self.items):
            p = v @ self.R.T
            n, area, cn = corner_normals(p, F)
            q = np.stack([(p[:, 0] - self.lo[0]) * self.k, (self.hi[1] - p[:, 1]) * self.k, p[:, 2]], 1)[F]
            for t, nn in zip(*(x[(n[:, 2] > 1e-3) & (area > 1e-9)] for x in (q, cn))):
                x0, y0 = np.maximum(np.floor(t[:, :2].min(0) - .5).astype(int), 0)
                x1, y1 = np.minimum(np.ceil(t[:, :2].max(0) - .5).astype(int), (W - 1, H - 1))
                d = (t[1, 1] - t[2, 1]) * (t[0, 0] - t[2, 0]) + (t[2, 0] - t[1, 0]) * (t[0, 1] - t[2, 1])
                if x1 < x0 or y1 < y0 or abs(d) < 1e-9:
                    continue
                X, Y = np.arange(x0, x1 + 1)[None] + .5 - t[2, 0], np.arange(y0, y1 + 1)[:, None] + .5 - t[2, 1]
                a = ((t[1, 1] - t[2, 1]) * X + (t[2, 0] - t[1, 0]) * Y) / d
                b = ((t[2, 1] - t[0, 1]) * X + (t[0, 0] - t[2, 0]) * Y) / d
                c = 1 - a - b
                z = a * t[0, 2] + b * t[1, 2] + c * t[2, 2]
                box = np.s_[y0:y1 + 1, x0:x1 + 1]
                m = (a >= -1e-6) & (b >= -1e-6) & (c >= -1e-6) & (z > Z[box])
                if m.any():
                    Z[box][m], ID[box][m], C[box][m] = z[m], i, col
                    N[box][m] = a[m][:, None] * nn[0] + b[m][:, None] * nn[1] + c[m][:, None] * nn[2]
        N /= np.linalg.norm(N, axis=2, keepdims=True) + 1e-9
        shade = np.full((H, W), .46, np.float32)
        for d, s in LIGHTS:
            shade += s * np.clip(N @ (d / np.linalg.norm(d)).astype(np.float32), 0, 1)
        img = np.clip(C * shade[..., None], 0, 1)
        ink = self._ink(Z, N, ID)
        img[ink] = INK
        # Keep ink inside the physical silhouette. An external contour inflates
        # the full-size screw and tip templates, especially on a small print.
        alpha = (ID >= 0).astype(np.float32)
        s = self.ss
        fold = lambda x: x.reshape(H // s, s, W // s, s, -1).mean((1, 3))
        A = fold(alpha)
        out = fold(img * alpha[..., None]) / np.maximum(A, 1e-6)
        return Image.fromarray((np.dstack([out, A]) * 255 + .5).astype(np.uint8), 'RGBA')

    def _ink(self, Z, N, ID):
        """Outline where the part, the depth or the surface direction breaks."""
        e = np.zeros(ID.shape, bool)
        for ax in (0, 1):
            a, b = (np.s_[:-1], np.s_[1:]) if ax == 0 else (np.s_[:, :-1], np.s_[:, 1:])
            part = ID[a] != ID[b]
            turn = (N[a] * N[b]).sum(2) < .87
            slope = np.maximum(np.abs(N[a][..., 2]), .12)
            jump = np.abs(Z[a] - Z[b]) > self.step + 2.5 / self.k / slope
            hit = part | ((ID[a] >= 0) & (turn | jump))
            e[a] |= hit
        w = max(1, round(self.line * self.k / self.scale / 2))
        out = e.copy()
        for dy in range(-w, w + 1):
            for dx in range(-w, w + 1):
                if dx * dx + dy * dy <= w * w:
                    out |= np.roll(e, (dy, dx), (0, 1))
        return out

    def at(self, p):
        """Paper mm from the image's top left for a model point."""
        q = self.R @ np.asarray(p, float)
        return (q[0] - self.lo[0]) * self.scale, (self.hi[1] - q[1]) * self.scale
