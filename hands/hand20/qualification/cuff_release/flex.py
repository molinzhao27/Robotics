"""How far the collar bends to go on, and how well it holds the cord. Beam arithmetic on sections cut from the solid.

Small-strain linear material. Print layers, creep, repeated use and friction are not in it.
"""
from __future__ import annotations
from functools import lru_cache
import numpy as np
import trimesh
from shapely.geometry import Polygon
from shapely.ops import unary_union
from . import collar as C

# Young's modulus, MPa, from supplier sheets quoted in docs/evidence/research/kobra.md. Printed parts can be softer.
E = dict(petg=1850., tpu_95a_stiff=50.2, tpu_95a_soft=9.8)
PETG_XY, PETG_Z = 52., 31.                  # same sheet, tensile strength along and across layers


def mesh(shape, tol=.02, ang=.12):
    v, f = shape.tessellate(tol, ang); return trimesh.Trimesh([p.toTuple() for p in v], f)


def outline(n=241, inset=.65):
    """Middle line in X and Z from the back-arm end (thumb side) round the little-finger side to the palmar-arm end."""
    a, b, r = C.W / 2 - inset, C.H / 2 - inset, C.R - inset; P = [(-a, 1.45)]
    for cx, cz, t0 in ((r - a, b - r, 180), (a - r, b - r, 90), (a - r, r - b, 0), (r - a, r - b, -90)):
        P += [(cx + r * np.cos(np.radians(t)), cz + r * np.sin(np.radians(t))) for t in np.linspace(t0, t0 - 90, 40)]
    P = np.array(P + [(-a, 1.2)]); s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(P, axis=0), axis=1))]; u = np.linspace(0, s[-1], n)
    return u, np.c_[np.interp(u, s, P[:, 0]), np.interp(u, s, P[:, 1])]


def normals(P):
    t = np.gradient(P, axis=0); t /= np.linalg.norm(t, axis=1)[:, None]; return t, np.c_[-t[:, 1], t[:, 0]]      # normal points outward


def sections(m, P):
    """Area, bending stiffness term I and the two edge distances at each station."""
    t, n = normals(P); out = []
    for p, a, b in zip(P, t, n):
        seg = trimesh.intersections.mesh_plane(m, (a[0], 0, a[1]), (p[0], 0, p[1]))
        q = np.stack([(seg[..., 0] - p[0]) * b[0] + (seg[..., 2] - p[1]) * b[1], seg[..., 1]], -1); near = (abs(q[..., 0]) < 5).all(1)
        from shapely import linestrings, polygonize
        g = unary_union([x for x in polygonize([unary_union(linestrings(np.round(q[near], 6)))]).geoms if x.area > 1e-4])
        A = Sx = Sxx = 0.; lo, hi = 9., -9.
        for poly in getattr(g, 'geoms', [g]):
            if poly.is_empty: continue
            lo, hi = min(lo, poly.bounds[0]), max(hi, poly.bounds[2])
            for ring, sg in [(poly.exterior, 1), *((i, -1) for i in poly.interiors)]:
                x, y = np.array(ring.coords).T; c = x[:-1] * y[1:] - x[1:] * y[:-1]; k = sg * np.sign(c.sum())
                A += k * c.sum() / 2; Sx += k * ((x[:-1] + x[1:]) * c).sum() / 6; Sxx += k * ((x[:-1]**2 + x[:-1] * x[1:] + x[1:]**2) * c).sum() / 12
        e = Sx / A; out.append((A, Sxx - A * e * e, hi - e, e - lo))
    return np.array(out)


def bend(u, P, sec, loads, young=E['petg']):
    """Large-rotation shape with end forces ((Fx,Fz) back arm, (Fx,Fz) palmar arm). The little-finger side stays put."""
    mid = int(np.argmin(abs(P[:, 1]) + 99 * (P[:, 0] < 0))); Q = P.copy(); ds = np.diff(P, axis=0); EI = young * sec[:, 1]
    for _ in range(300):
        M = np.zeros(len(P))
        for part, end, f in ((slice(0, mid + 1), 0, loads[0]), (slice(mid, None), -1, loads[1])):
            r = Q[end] - Q[part]; M[part] = (r[:, 0] * f[1] - r[:, 1] * f[0]) * (1 if end else -1)
        k = M / EI; dk = (k[1:] + k[:-1]) / 2 * np.diff(u); th = np.r_[0, np.cumsum(dk)]; th -= th[mid]; h = (th[1:] + th[:-1]) / 2
        d = np.c_[ds[:, 0] * np.cos(h) - ds[:, 1] * np.sin(h), ds[:, 0] * np.sin(h) + ds[:, 1] * np.cos(h)]
        N = np.r_[[(0, 0)], np.cumsum(d, 0)]; N += P[mid] - N[mid]; step = abs(N - Q).max(); Q = Q + .5 * (N - Q)
        if step < 1e-4: break
    else: raise ValueError('shape did not settle')
    return Q, th, abs(k) * sec[:, 2:].max(1)


def on_back(v):
    """Vertices of the back arm. The tongue hangs below the parting line but belongs to it."""
    x, z = v[:, 0], v[:, 2]; mid = (C.LIP_TOP + C.LIP_TOP + C.GAP) / 2
    tongue = (x > -C.W / 2 + C.RIM + C.GAP / 2) & (x < -26) & (z > C.TONGUE_END - C.GAP / 2)
    return np.where(x < 0, (z > mid) | tongue, z > 0)


def carry(m, P, Q, th):
    """Move mesh vertices with their station."""
    from scipy.spatial import cKDTree
    v = m.vertices; mid = int(np.argmin(abs(P[:, 1]) + 99 * (P[:, 0] < 0))); q = v[:, [0, 2]]
    i = np.where(on_back(v), cKDTree(P[:mid + 1]).query(q)[1], mid + cKDTree(P[mid:]).query(q)[1]); r = v[:, [0, 2]] - P[i]; c, s = np.cos(th[i]), np.sin(th[i])
    out = m.copy(); w = v.copy(); w[:, 0] = Q[i, 0] + c * r[:, 0] - s * r[:, 1]; w[:, 2] = Q[i, 1] + s * r[:, 0] + c * r[:, 1]; out.vertices = w
    return out


def hold(u, P, sec, young, load=.1, ends=True):
    """Outward movement, mm, under `load` N/mm pressing out all round. Fixed at both screw pads, and at the back-arm
    end by the key slot (up and down) and the lip of the palmar arm (sideways) when `ends`. Station-wise outward movement."""
    n = len(P); K = np.zeros((3 * n, 3 * n)); F = np.zeros(3 * n); _, nor = normals(P)
    for i in range(n - 1):
        d = P[i + 1] - P[i]; L = np.linalg.norm(d); c, s = d / L; A, I = sec[i:i + 2, 0].mean(), 2 / (1 / sec[i, 1] + 1 / sec[i + 1, 1]); a, b = young * A / L, young * I / L**3
        k = np.array([[a, 0, 0, -a, 0, 0], [0, 12*b, 6*b*L, 0, -12*b, 6*b*L], [0, 6*b*L, 4*b*L*L, 0, -6*b*L, 2*b*L*L], [-a, 0, 0, a, 0, 0], [0, -12*b, -6*b*L, 0, 12*b, -6*b*L], [0, 6*b*L, 2*b*L*L, 0, -6*b*L, 4*b*L*L]])
        R = np.zeros((6, 6)); r = np.array([[c, s, 0], [-s, c, 0], [0, 0, 1]]); R[:3, :3] = R[3:, 3:] = r; j = np.r_[3*i:3*i + 6]; K[np.ix_(j, j)] += R.T @ k @ R
        for q in (i, i + 1): F[3*q:3*q + 2] += load * L / 2 * nor[q]
    fixed = [3 * i + k for i in range(n) if P[i, 1] < -10 and abs(abs(P[i, 0]) - 16) < 1.7 for k in range(3)] + ([1] if ends else [])
    if ends:                                # the back-arm end leans on the lip, so both move sideways together
        j = [0, 3 * n - 3]; K[np.ix_(j, j)] += 1e6 * np.array([[1, -1], [-1, 1]])
    free = np.setdiff1d(np.arange(3 * n), fixed); U = np.zeros(3 * n); U[free] = np.linalg.solve(K[np.ix_(free, free)], F[free])
    return (U.reshape(-1, 3)[:, :2] * nor).sum(1)


@lru_cache(maxsize=4)
def model(stiff=True):
    m = mesh(C.collar(stiff)); u, P = outline(); return m, u, P, sections(m, P)
