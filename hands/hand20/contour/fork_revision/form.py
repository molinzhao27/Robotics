"""Outer form: the scaled Panel A cover surface and the hard cap stations inside it (DIP frame, mm).

+Y distal, +Z dorsal, +X is the gear and tensioner side. All four fingers are drawn in this one hand;
`contour.layout.frames.embed` mirrors index, middle and ring.
"""
from __future__ import annotations
import os, sys
from functools import lru_cache
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree

HERE = Path(__file__).resolve().parent
os.environ.setdefault('CONTOUR_ROOT', str(HERE.parent / 'layout'))
import contour.layout as _layout
import contour.layout.frames as F
sys.modules.setdefault('contourcad', _layout)          # contour.metal still imports the layout by its old name
sys.modules.setdefault('contourcad.frames', F)

from contour.metal import metal as M
from contour.tip import curves as C

FINGERS = C.DIGITS
SPLIT = C.Y_SPLIT                      # 16.20, unchanged
COVER = 1.00                           # little: aim for the hard cap inside pure Panel A, along its normals
LITTLE_TIP, LITTLE_APEX = 20.30, 3.45  # hard end of the cap; the cover still ends at L3 = 21.45
BLEND, BLEND_PALM = 5.0, 2.6           # length over which index, middle and ring leave the fork surface


def fork_station(d, y):
    """Surface of the unchanged metal fork: z_dorsal, z_palmar, z_mid, half width, x offset, exponents."""
    zd, zp, zm, w, xo, nd = M.tip_station(M.digit(d).L[2], 'little' if d == 'little' else 'finger', y, M.LATERAL_LEAN_LOCAL[d])
    return np.array([zd, zp, zm, w, xo, nd, 2.0])


def _fair(y, target, start, slope, weight, power):
    """Least-squares curve (1-u)^power * cubic-in-u that starts on the fork with its slope. No knots, so no kinks."""
    n = 5; u = (y - SPLIT) / (LITTLE_TIP - SPLIT); span = LITTLE_TIP - SPLIT
    A = np.stack([u ** k * (1 - u) ** power for k in range(n)], 1)
    fixed = np.array([start, slope * span + power * start])            # value and slope at u = 0
    rest = np.linalg.lstsq(np.r_[A[:, 2:] * weight[:, None], np.eye(3) * .02], np.r_[(target - A[:, :2] @ fixed) * weight, np.zeros(3)], rcond=None)[0]
    c = np.r_[fixed, rest]
    return lambda q: (1 - np.clip((q - SPLIT) / span, 0, 1)) ** power * np.polyval(c[::-1], np.clip((q - SPLIT) / span, 0, 1)) 


@lru_cache(None)
def _little():
    """Little cap: Panel A moved inward along its normals, then fitted with smooth curves that close like Panel A."""
    y = np.linspace(10, C.DIGIT_L3['little'] - .002, 6000)
    zd, zp, hw = C.pure_panel_a_outer_station('little', y)

    def inward(z, s, m):                               # s = +1 dorsal or side, -1 palmar
        t = np.gradient(z, y); n = np.hypot(1, t); yo, zo = y + s * m * t / n, z - s * m / n
        k = np.r_[True, np.diff(np.maximum.accumulate(yo)) > 1e-9]
        return lambda q: np.interp(q, yo[k], zo[k])
    q = np.linspace(16.6, 19.7, 40); w = np.ones_like(q)
    m = np.interp(y, [16.2, 19.0], [1.40, 1.05])          # more cover on top and sides near the fork
    D, V, H = inward(zd, 1, m)(q), inward(zp, -1, COVER)(q), inward(hw, 1, m)(q)
    f0, f1 = fork_station('little', SPLIT - .4), fork_station('little', SPLIT); g = (f1 - f0) / .4
    mid = _fair(q, (D + V) / 2 - LITTLE_APEX, (f1[0] + f1[1]) / 2 - LITTLE_APEX, (g[0] + g[1]) / 2, w, 1.)
    half = _fair(q, (D - V) / 2, (f1[0] - f1[1]) / 2, (g[0] - g[1]) / 2, w, .5)
    wide = _fair(q, H, f1[3], g[3], w, .5)
    return mid, half, wide


def cap_station(d, y):
    f = fork_station(d, y)
    if y <= SPLIT: return f
    if d == 'little':
        mid, half, wide = (float(k(y)) for k in _little()); mid += LITTLE_APEX
        g = np.array([mid + half, mid - half, mid + .08 * half, wide, f[4], 2.15, 2.10])
    else:
        g = np.array(C.hard_tip_station(d, y))         # index, middle, ring: existing accepted form
    s = np.clip((y - SPLIT) / np.where(np.arange(7) == 1, BLEND_PALM, BLEND), 0, 1); s = s * s * (3 - 2 * s)
    r = f * (1 - s) + g * s
    if d == 'little': r[[0, 1, 3]] = g[[0, 1, 3]]      # these already start on the fork
    return r


def cap_end(d): return LITTLE_TIP if d == 'little' else C.hard_tip_bounds(d)[1]


class Cover:
    """Signed distance to pure length-scaled Panel A. Positive is inside."""
    def __init__(self, d, nd=2.15, np_=2.15, ny=420, nt=288, relaxed=False):
        y = (1 - np.linspace(1, 0, ny) ** 2) * C.DIGIT_L3[d] * .99999
        zd, zp, hw = (C.panel_a_outer_station if relaxed else C.pure_panel_a_outer_station)(d, y)
        a = np.linspace(0, 2 * np.pi, nt, endpoint=False); c, s = np.cos(a), np.sin(a); n = np.where(s >= 0, nd, np_)
        ctr = np.stack([0 * y, y, (zd + zp) / 2], -1)[:, None]
        V = ctr + np.stack([hw[:, None] * np.sign(c) * abs(c) ** (2 / n), np.zeros((ny, nt)),
                            ((zd - zp) / 2)[:, None] * np.sign(s) * abs(s) ** (2 / n)], -1)
        N = np.cross(np.roll(V, -1, 1) - np.roll(V, 1, 1), np.gradient(V, axis=0))
        N /= np.linalg.norm(N, axis=-1, keepdims=True) + 1e-12
        if np.mean(np.sum(N * (V - ctr), -1)) < 0: N = -N
        self.grid = V; self.V = V[2:-2].reshape(-1, 3); self.N = N[2:-2].reshape(-1, 3); self.tree = cKDTree(self.V)

    def __call__(self, p):
        i = self.tree.query(p)[1]; return np.sum(self.N[i] * (self.V[i] - p), 1)
