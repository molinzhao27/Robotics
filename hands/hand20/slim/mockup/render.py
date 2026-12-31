"""Small CPU renderer for the guide. numpy and Pillow only, no GPU or window."""
from __future__ import annotations

import numpy as np
from PIL import Image

LIGHT = np.array([-.35, .45, .82]) / np.linalg.norm([-.35, .45, .82])


def view(direction, up):
    """Rows are screen right, screen up, toward the viewer."""
    f = np.asarray(direction, float) / np.linalg.norm(direction)
    r = np.cross(up, f)
    r /= np.linalg.norm(r)
    return np.array([r, np.cross(f, r), f])


class Scene:
    def __init__(self, R, scale, size, centre=(0., 0.), ss=2):
        self.R, self.k, self.ss = np.asarray(R), scale * ss, ss
        self.w, self.h = size[0] * ss, size[1] * ss
        self.o = np.array([self.w / 2 - centre[0] * self.k, self.h / 2 + centre[1] * self.k])
        self.z = np.full(self.w * self.h, -1e9)
        self.n = np.zeros((self.w * self.h, 3))
        self.id = np.full(self.w * self.h, -1)
        self.colors = []

    def project(self, p):
        q = np.atleast_2d(p) @ self.R.T
        return np.c_[self.o[0] + q[:, 0] * self.k, self.o[1] - q[:, 1] * self.k, q[:, 2]]

    def add(self, vertices, faces, color):
        ident = len(self.colors)
        self.colors.append(np.array([int(color[i:i + 2], 16) for i in (1, 3, 5)]) / 255.)
        q = self.project(vertices)
        t = q[faces]
        e1, e2 = t[:, 1] - t[:, 0], t[:, 2] - t[:, 0]
        n = np.cross(e1 * [1, -1, self.k], e2 * [1, -1, self.k])
        length = np.linalg.norm(n, axis=1)
        keep = (length > 1e-12) & (n[:, 2] > 0)
        t, n = t[keep], n[keep] / length[keep, None]
        lo = np.floor(t[:, :, :2].min(1)).astype(int)
        span = (np.ceil(t[:, :, :2].max(1)).astype(int) - lo + 1).max(1)
        for size in (2, 4, 8, 16, 32, 64, 128, 256, 512, 1024, 2048):
            pick = np.flatnonzero((span <= size) & (span > (size // 2 if size > 2 else 0)))
            step = max(1, 1_500_000 // size**2)
            for s in range(0, len(pick), step):
                self._batch(t[pick[s:s + step]], n[pick[s:s + step]], lo[pick[s:s + step]], size, ident)

    def _batch(self, t, n, lo, size, ident):
        g = np.arange(size) + .5
        x = (lo[:, 0, None, None] + g[None, None, :])
        y = (lo[:, 1, None, None] + g[None, :, None])
        a, b, c = t[:, 0], t[:, 1], t[:, 2]
        S = lambda v: v[:, None, None]
        d = (b[:, 0] - a[:, 0]) * (c[:, 1] - a[:, 1]) - (c[:, 0] - a[:, 0]) * (b[:, 1] - a[:, 1])
        d = np.where(abs(d) < 1e-12, 1e-12, d)
        u = ((x - S(a[:, 0])) * S(c[:, 1] - a[:, 1]) - S(c[:, 0] - a[:, 0]) * (y - S(a[:, 1]))) / S(d)
        v = (S(b[:, 0] - a[:, 0]) * (y - S(a[:, 1])) - (x - S(a[:, 0])) * S(b[:, 1] - a[:, 1])) / S(d)
        X = np.broadcast_to(np.floor(x), u.shape).astype(int)
        Y = np.broadcast_to(np.floor(y), u.shape).astype(int)
        hit = (u >= -1e-6) & (v >= -1e-6) & (u + v <= 1 + 1e-6) & (X >= 0) & (X < self.w) & (Y >= 0) & (Y < self.h)
        if not hit.any():
            return
        z = (S(a[:, 2]) + u * S(b[:, 2] - a[:, 2]) + v * S(c[:, 2] - a[:, 2]))[hit]
        at = (Y * self.w + X)[hit]
        tri = np.nonzero(hit)[0]
        order = np.lexsort((-z, at))
        at, z, tri = at[order], z[order], tri[order]
        first = np.r_[True, at[1:] != at[:-1]]
        at, z, tri = at[first], z[first], tri[first]
        win = z > self.z[at]
        at, z, tri = at[win], z[win], tri[win]
        self.z[at], self.n[at], self.id[at] = z, n[tri], ident

    def image(self, background=(255, 255, 255)):
        shade = .42 + .58 * np.clip(self.n @ (np.eye(3) @ LIGHT), 0, 1) + .10 * np.clip(self.n[:, 2], 0, 1)
        col = np.array(self.colors + [np.zeros(3)])[self.id]
        rgb = np.clip(col * shade[:, None], 0, 1)
        # Ink where parts, depth or surface direction change.
        I = self.id.reshape(self.h, self.w)
        Z = np.where(I < 0, -1e3, self.z.reshape(self.h, self.w))
        N = self.n.reshape(self.h, self.w, 3)
        ink = np.zeros((self.h, self.w))
        for ax in (0, 1):
            dz = abs(np.diff(Z, axis=ax)) > 1.2
            di = np.diff(I, axis=ax) != 0
            dn = (np.take(N, range(1, N.shape[ax]), ax) * np.take(N, range(N.shape[ax] - 1), ax)).sum(2) < .86
            both = (np.take(I, range(1, I.shape[ax]), ax) >= 0) & (np.take(I, range(I.shape[ax] - 1), ax) >= 0)
            dn, dz = dn & both, dz & both
            e = np.where(di, 1., np.where(dz, .8, np.where(dn, .38, 0.)))
            pad = [(0, 0), (0, 0)]
            pad[ax] = (0, 1)
            ink = np.maximum(ink, np.pad(e, pad))
        rgb = np.where(self.id[:, None] < 0, np.array(background) / 255., rgb)
        rgb = rgb.reshape(self.h, self.w, 3) * (1 - .82 * ink[..., None])
        im = Image.fromarray((rgb * 255).astype(np.uint8))
        return im.resize((self.w // self.ss, self.h // self.ss), Image.LANCZOS)
