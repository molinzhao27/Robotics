"""Unroll a nail into a flat pattern with the least stretch, and report that stretch."""
from __future__ import annotations

import numpy as np
import trimesh
from scipy.interpolate import LinearNDInterpolator
from scipy.sparse import coo_matrix
from scipy.sparse.linalg import splu
from scipy.spatial import Delaunay
from shapely import contains_xy
from shapely.geometry import Polygon


def underside(nail: trimesh.Trimesh) -> trimesh.Trimesh:
    """The face of the film that lies on the knit, without the rim."""
    soft = nail.face_adjacency[nail.face_adjacency_angles < np.radians(35)]
    groups = trimesh.graph.connected_components(soft, nodes=np.arange(len(nail.faces)), min_len=1)
    area, nz = nail.area_faces, nail.face_normals[:, 2]
    low = max((g for g in groups if (nz[g] * area[g]).sum() < 0), key=lambda g: area[g].sum())
    m = nail.submesh([low], append=True, repair=False)
    if m.euler_number != 1:
        raise ValueError("nail underside is not one simple patch")
    return m


def rim(patch: trimesh.Trimesh) -> np.ndarray:
    """Ordered boundary loop of a disc shaped patch, counterclockwise from above."""
    e = np.sort(patch.edges, 1)
    u, k = np.unique(e, axis=0, return_counts=True)
    loops = trimesh.graph.traversals(u[k == 1], mode="dfs")
    if len(loops) != 1:
        raise ValueError("expected one boundary loop")
    p = patch.vertices[loops[0]]
    p = p[:-1] if np.allclose(p[0], p[-1]) else p
    return p if Polygon(p[:, :2]).exterior.is_ccw else p[::-1]


def resample(loop: np.ndarray, n: int) -> np.ndarray:
    q = np.vstack([loop, loop[:1]])
    s = np.r_[0, np.cumsum(np.linalg.norm(np.diff(q, axis=0), axis=1))]
    t = np.linspace(0, s[-1], n, endpoint=False)
    return np.stack([np.interp(t, s, q[:, k]) for k in range(q.shape[1])], 1)


def even_mesh(patch, step=.45, rim_points=180):
    """Even triangles over the patch. The CAD triangles are too long and thin to unroll."""
    edge = resample(rim(patch), rim_points)
    outline = Polygon(edge[:, :2])
    lo, hi = edge[:, :2].min(0), edge[:, :2].max(0)
    g = np.stack(np.meshgrid(np.arange(lo[0], hi[0], step), np.arange(lo[1], hi[1], step)), -1).reshape(-1, 2)
    inner = outline.buffer(-.55 * step)
    g = g[contains_xy(inner, g[:, 0], g[:, 1])]
    z = LinearNDInterpolator(patch.vertices[:, :2], patch.vertices[:, 2])(g)
    g, z = g[np.isfinite(z)], z[np.isfinite(z)]
    p = np.vstack([edge, np.c_[g, z]])
    f = Delaunay(p[:, :2]).simplices
    c = p[f].mean(1)
    f = f[contains_xy(outline, c[:, 0], c[:, 1])]
    e1, e2 = p[f[:, 1], :2] - p[f[:, 0], :2], p[f[:, 2], :2] - p[f[:, 0], :2]
    a = e1[:, 0] * e2[:, 1] - e1[:, 1] * e2[:, 0]
    f = f[np.abs(a) > 1e-5]
    a = a[np.abs(a) > 1e-5]
    f[a < 0] = f[a < 0][:, ::-1]
    return p, f, len(edge)


def unroll(p: np.ndarray, f: np.ndarray, rounds=400):
    """Flat positions that keep every triangle as close to its true shape as possible.

    Returns uv, and per triangle the two stretches flat -> finger (1.01 means the
    film must stretch 1 percent there when pressed down) with the triangle areas.
    """
    a, b, c = (p[f[:, k]] for k in range(3))
    l1 = np.linalg.norm(b - a, axis=1)
    ex = (b - a) / l1[:, None]
    n = np.cross(b - a, c - a)
    dbl = np.linalg.norm(n, axis=1)
    ey = np.cross(n / dbl[:, None], ex)
    true = np.zeros((len(f), 3, 2))
    true[:, 1, 0] = l1
    true[:, 2] = np.stack([((c - a) * ex).sum(1), ((c - a) * ey).sum(1)], 1)
    # Gradient of the hat functions on the true triangle.
    grad = np.empty((len(f), 3, 2))
    for k in range(3):
        d = true[:, (k + 2) % 3] - true[:, (k + 1) % 3]
        grad[:, k] = np.stack([-d[:, 1], d[:, 0]], 1) / dbl[:, None]
    w = .5 * dbl
    K = np.einsum("t,tik,tjk->tij", w, grad, grad)
    I, J = np.repeat(f, 3, 1).ravel(), np.tile(f, (1, 3)).ravel()
    L = coo_matrix((K.ravel(), (I, J)), (len(p),) * 2).tolil()
    L[0, :] = 0
    L[0, 0] = 1
    solve = splu(L.tocsc())
    uv = p[:, :2].copy()
    for _ in range(rounds):
        F = np.einsum("tik,til->tkl", uv[f], grad)            # flat_k by true_l
        U, _, Vt = np.linalg.svd(F)
        flip = np.linalg.det(U @ Vt) < 0
        U[flip, :, 1] *= -1
        rhs = np.zeros((len(p), 2))
        np.add.at(rhs, f, np.einsum("t,tkl,til->tik", w, U @ Vt, grad))
        rhs[0] = 0
        new = solve.solve(rhs)
        done = np.abs(new - uv).max() < 1e-6
        uv = new
        if done:
            break
    s = np.linalg.svd(np.einsum("tik,til->tkl", uv[f], grad), compute_uv=False)
    stretch = 1 / s[:, ::-1]                                  # large first
    # Rest it with the finger's own length axis pointing up the page.
    q, r = p[:, :2] - p[:, :2].mean(0), uv - uv.mean(0)
    U, _, Vt = np.linalg.svd(r.T @ q)
    return r @ (U @ np.diag([1, np.linalg.det(U @ Vt)]) @ Vt), stretch, w


def flat_nail(nail: trimesh.Trimesh) -> dict:
    p, f, n = even_mesh(underside(nail))
    uv, stretch, w = unroll(p, f)
    order = np.argsort(stretch[:, 0])
    cum = np.cumsum(w[order]) / w.sum()
    p95 = float(stretch[order][np.searchsorted(cum, .95), 0])
    return {"flat": uv[:n], "rim": p[:n], "uv": uv, "xyz": p, "faces": f,
            "stretch_max": float(stretch[:, 0].max() - 1), "stretch_p95": p95 - 1,
            "squeeze_max": float(1 - stretch[:, 1].min()),
            "stretch": stretch[:, 0] - 1, "area": w}


def cut_line(flat: np.ndarray, waves=7, n=240) -> tuple[np.ndarray, float]:
    """Centred cut line without the ripple of the CAD edge, and the largest shift made.

    The CAD rim waves in height by a few hundredths of a mm. Unrolled, that
    shows as small dents. Keeping the slowest waves of the outline removes them.
    """
    p = resample(flat, 1024)
    f = np.fft.fft(p[:, 0] + 1j * p[:, 1])
    k = np.abs(np.fft.fftfreq(1024, 1 / 1024))
    z = np.fft.ifft(f * (k <= waves))
    q = np.c_[z.real, z.imag]
    shift = float(np.linalg.norm(q - p, axis=1).max())
    q = resample(q, n)
    return q - .5 * (q.min(0) + q.max(0)), shift
