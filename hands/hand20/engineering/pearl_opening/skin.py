"""Reads a finished Pearl skin and follows the two cuts on it. Palm world mm: +Y to the fingers, +Z back of the hand, thumb at -X.

The skin is the exported `organic_skin` part, neutral pose, with its lip. It is only read. Nothing here changes the glove.
"""
from __future__ import annotations
from functools import lru_cache
import numpy as np
import trimesh
from scipy.interpolate import PchipInterpolator
from scipy.spatial import ConvexHull
from qualification.pearl_tooling import cavity as V

HEM = -3.05                      # finished edge of the skin
TOP = dict(thumb=40., little=40.)            # Y of the far edge of the round hole that ends each cut
HOLE = 2.5                       # its radius
# Height Z of each cut at a given Y. Chosen where the skin stands farthest off the hardware in all six poses, and between the ends
# of the two bonded skirt strips at the wrist. The cuts run on the outline of the hand, so neither the back nor the palm view faces them.
Z_CUT = dict(thumb=((-4., -1.), (4., -1.6), (10., -2.3), (14., -3.8), (18., -5.9), (23., -6.9), (30., -6.9), (40., -6.), (47., -5.4)),
             little=((-4., -.4), (20., -.5), (47., -.6)))
SIGN = dict(thumb=-1., little=1.)


def z_cut(side, y): y0, z0 = np.array(Z_CUT[side]).T; return PchipInterpolator(y0, z0, extrapolate=True)(y)


def load(path, tol=.02):
    """(closed solid, its triangles, what file it was)."""
    s, ident = V.load(path); return s, V.mesh(s, tol, .15), ident


class Section:
    """Cross section of the skin square to the hand: its inside and outside as closed lines of X, Z."""
    def __init__(self, m, y):
        for e in (.0, .013, -.017):
            s = m.section(plane_origin=(0, y + e, 0), plane_normal=(0, 1., 0)); loops = sorted((d[:, [0, 2]] for d in s.discrete), key=lambda q: np.ptp(q[:, 0]), reverse=True)
            if len(loops) >= 2: break
        else: raise ValueError(f'no closed wrist at Y {y}')
        self.y, self.out, self.inn = y, loops[0], loops[1]
        self.hull, self.length = float(ConvexHull(self.inn).area), float(np.linalg.norm(np.diff(self.inn, axis=0), axis=1).sum())

    def at(self, side, z, face='inn'):
        """X where the wall of one side has height z."""
        q = getattr(self, face); a, b = q[:-1], q[1:]; k = ((a[:, 1] - z) * (b[:, 1] - z) <= 0) & (a[:, 1] != b[:, 1]); w = (z - a[k, 1]) / (b[k, 1] - a[k, 1]); x = a[k, 0] + w * (b[k, 0] - a[k, 0])
        return float(x.min() if side == 'thumb' else x.max())


class Skin:
    def __init__(self, m, step=.5, top=78.):
        self.mesh = m.submesh([np.flatnonzero(m.triangles[:, :, 1].min(1) < top + 3)], append=True); self.y = np.arange(HEM + .1, top, step)

    @lru_cache(maxsize=None)
    def section(self, y): return Section(self.mesh, float(y))

    @lru_cache(maxsize=None)
    def line(self, side, face='inn'):
        """Points of a cut on the skin, from the hem up, and the distance along it from the hem."""
        p = np.array([(self.section(y).at(side, float(z_cut(side, y)), face), y, float(z_cut(side, y))) for y in self.y]); return p, np.r_[0., np.cumsum(np.linalg.norm(np.diff(p, axis=0), axis=1))]

    def centre(self, side, top=None):
        """Y of the hole's centre, `HOLE` along the skin below its far edge."""
        p, s = self.line(side); return float(np.interp(np.interp(TOP[side] if top is None else top, p[:, 1], s) - HOLE, s, p[:, 1]))

    def below(self, side, y, top=None):
        """Length of cut, on the inside of the skin, from height y up to the centre of the hole."""
        p, s = self.line(side); return np.maximum(np.interp(self.centre(side, top), p[:, 1], s) - np.interp(y, p[:, 1], s), 0.)

    def girth(self, y): return self.section(float(y)).hull        # a taut string round it
    def length(self, y): return self.section(float(y)).length      # the skin itself, longer where it is hollow

    @lru_cache(maxsize=None)
    def closed_above(self, thumb, little, tilts=tuple(range(-60, 61, 6))):
        """Shortest closed line of skin just above both holes: shortest way over the back plus shortest way over the palm.

        Each way is tried in planes through the two hole edges, so a slightly shorter line may exist. Lines may not dip below the holes."""
        a, b = (np.array([np.interp(t, self.line(s)[0][:, 1], self.line(s)[0][:, i]) for i in range(3)]) for s, t in (('thumb', thumb), ('little', little))); e = (b - a) / np.linalg.norm(b - a); best = dict(back=(np.inf, 0), palm=(np.inf, 0))
        up = np.array([0, 1., 0]); up -= up @ e * e; up /= np.linalg.norm(up); side = np.cross(e, up)
        inner = self.mesh
        for t in tilts:
            n = up * np.cos(np.radians(t)) + side * np.sin(np.radians(t)); s = inner.section(plane_origin=a, plane_normal=n)
            for q in s.discrete:
                i, j = np.linalg.norm(q - a, axis=1).argmin(), np.linalg.norm(q - b, axis=1).argmin()
                if np.linalg.norm(q[i] - a) > .4 or np.linalg.norm(q[j] - b) > .4 or np.linalg.norm(q[0] - q[-1]) > .1: continue
                i, j = sorted((i, j)); r = q[:-1]
                for w in (r[i:j + 1], np.r_[r[j:], r[:i + 1]]):
                    if len(w) < 4: continue
                    L = float(np.linalg.norm(np.diff(w, axis=0), axis=1).sum()); k = 'back' if w[:, 2].mean() > (a[2] + b[2]) / 2 else 'palm'; low = (w[:, 1] - np.interp(w[:, 0], (a[0], b[0]), (a[1], b[1]))).min()
                    if low > -.6 and L < best[k][0]: best[k] = (L, t)
        return dict(length=best['back'][0] + best['palm'][0], back=best['back'], palm=best['palm'])
