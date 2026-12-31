"""Build one posed cover: knit shell with an open cuff, five nail plates, all watertight."""
from __future__ import annotations
import numpy as np
import manifold3d as m3
from contour.layout import frames as fr
from contour.glove import field as fd, nails, sections as sc, surface

BOX = {'neutral': ((-118, -30, -34), (56, 202, 26))}


def box(p):
    """Bounds that hold any pose: tips and joints grown by the finger radius."""
    if p in BOX: return BOX[p]
    F = fr.frames(p); P = np.array([m[:3, 3] for m in F.values()]+list(fr.tips(p).values())+[[-34, -26, -20], [36, 0, 22]]); lo, hi = P.min(0)-18, P.max(0)+18; lo[1] = -30; return lo, hi


def solid(v, f):
    try: m = m3.Manifold(m3.Mesh(np.asarray(v, np.float32), np.asarray(f, np.uint32)))
    except m3.ManifoldError as e: raise ValueError(f'not a closed solid: {e}') from e
    if m.status() != m3.Error.NoError: raise ValueError(f'not a closed solid: {m.status()}')
    return m


def mesh(m):
    q = m.to_mesh(); return np.asarray(q.vert_properties[:, :3], float), np.asarray(q.tri_verts, np.int64)


def largest(m): return max(m.decompose(), key=lambda s: s.volume())


def build(p='neutral', h=.6, tip_profile=None, inner_h=None):
    c = sc.shape(); F = fd.Field(p, tip_profile, c); w = c['wall']; N = {d: nails.Nail(F, d, c) for d in fr.DIGITS}; lo, hi = box(p); cuff = w['cuff_y']

    def outer(X): a = F(X); return fd_smax(a, cuff-X[:, 1], 1.1)

    def inner(X):
        t = np.full(len(X), w['knit']); a = F(X); k = np.flatnonzero(np.abs(a) < 6)
        t[k] -= (w['knit']-w['squeezed'])*F.crowd(X[k])
        for n in N.values(): t[k] += w['under_nail']*n.inside(X[k])
        return np.maximum(a+t, cuff-3-X[:, 1])

    O = largest(solid(*surface.extract(outer, lo, hi, h))); I = largest(solid(*surface.extract(inner, lo, hi, inner_h or h)))
    plates = {d: n.plate() for d, n in N.items()}; skin = O
    for n in N.values(): skin = skin-solid(*n.pocket())
    shell = skin-I
    return dict(shell=mesh(shell), outer=mesh(skin), inner=mesh(I), nails=plates, field=F, nail=N, volume=shell.volume(), parts=len(shell.decompose()), genus=shell.genus(), gen2=(O.genus(), I.genus()))


def fd_smax(a, b, k):
    h = np.maximum(k-np.abs(a-b), 0)/k; return np.maximum(a, b)+h**3*k/6
