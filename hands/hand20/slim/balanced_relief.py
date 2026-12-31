"""Finish the fitted Slim Seam poses against the inner wall and neighbouring knit.

This is a geometric correction to the existing drape. The signed distances on
the sampled grid guide the solve. Release checks use the exported triangles.
"""
from dataclasses import replace

import numpy as np
import scipy.sparse as sp
from scipy.optimize import minimize
from scipy.sparse.linalg import splu
from scipy.spatial import cKDTree

from handcad.balanced import END, Skin, _basis, _nail_uv, _offset_control
from handcad.balanced_shape import DIGITS, _labels, contact_samples, stations

from .wiring import routes, shapes

PAIR_FLOOR = .375           # between opposing sheets, mm
TRAVEL = .416               # limit point motion, with .004 mm convergence allowance
GRID = 13                   # samples per patch side


def _dot(a, b):
    return np.einsum("ij,ij->i", a, b)


def loom(pose, *, world=shapes.world):
    """Use solved routes on their own links, including the ends past the clamps."""
    from . import profile
    parents = {j.name: j.parent for j in profile.joints()}
    for name, path in world(pose).items():
        start = path[:, :-1, None, :]
        step = np.diff(path, axis=1)[:, :, None, :]
        points = (start + np.linspace(0, 1, 5)[:, None] * step).reshape(-1, 3)
        yield parents.get(name.removeprefix("loom_"), "palm"), points, routes.OD / 2


def _contacts(rig, pose):
    # Include the backs of the drives even between fingers. The earlier
    # envelope pass uses only corners there. Keep each loom in its own pose.
    delta, parts = rig.sk.delta(pose), []
    for name, points in contact_samples(rig).items():
        link, _, only = name.partition("@")
        if only and only != pose:
            continue
        T = delta[link]
        parts.append(points @ T[:3, :3].T + T[:3, 3])
    rigid = np.vstack(parts)
    centres = np.vstack([p for _, p, _ in rig.loom(pose)])
    x = np.vstack((rigid, centres))
    radius = np.r_[np.zeros(len(rigid)), np.full(len(centres), routes.OD / 2)]
    use = x[:, 1] > rig.hem
    return x[use], radius[use]


def _weights(a, b):
    return (a[:, :, None] * b[:, None, :]).reshape(-1, 16)


def _rows(cage, face, weights):
    """Evaluate only selected rows of the bicubic surface map."""
    cols = (16 * face[:, None] + np.arange(16)).ravel()
    ptr = 16 * np.arange(len(face) + 1)
    return sp.csr_matrix((weights.ravel(), cols, ptr),
                         shape=(len(face), cage.bezier.shape[0])) @ cage.bezier


def _bed(shape, pose):
    rig = shape.layout.rig
    frames, skin = rig.sk.frames(pose), Skin(shape)
    uv = [_nail_uv(skin, d, frames[END[d]], rig.sk.lengths(d)[2], GRID) for d in DIGITS]
    face, u, v = (np.concatenate(a) for a in zip(*uv))
    return _rows(shape.layout.cage, face, _weights(_basis(u)[0], _basis(v)[0]))


def _surface(cage, control, basis):
    net = (cage.bezier @ control).reshape(-1, 16, 3)
    p, a, b = ((w @ net).reshape(-1, 3) for w in basis)
    n = np.cross(a, b)
    return p, n / np.linalg.norm(n, axis=1)[:, None]


def _worst(points, depth, pitch=.7):
    """Retain the tightest constraint in each small spatial cell."""
    order = np.argsort(-depth, kind="stable")
    cells = (points[order] / pitch).round().astype(int)
    return order[np.unique(cells, axis=0, return_index=True)[1]]


def _facing(p, n, label, rows):
    # Look across the gap along the outer normal. Constrain the relative
    # displacement so that relief on one finger spends only available air.
    a = np.flatnonzero((p[:, 1] > 32.) & (label >= 0))
    d, b = cKDTree(p).query(p[a] + .56 * n[a], distance_upper_bound=.56)
    a, b = a[np.isfinite(d)], b[np.isfinite(d)]
    facing = (_dot(n[a], n[b]) < -.6) & (label[a] != label[b])
    a, b = a[facing], b[facing]
    axis = n[a] - n[b]
    axis /= np.linalg.norm(axis, axis=1)[:, None]
    room = _dot(p[b] - p[a], axis)
    near = (room > .04) & (room < PAIR_FLOOR + .32)
    a, b, axis, room = a[near], b[near], axis[near], room[near]
    take = _worst((p[a] + p[b]) * .5, PAIR_FLOOR - room, .72)
    return rows(b[take]) - rows(a[take]), axis[take], PAIR_FLOOR - room[take]


def _width(shape, pose, control):
    # Constrain opposing sides of each PIP in the drive frame. Keep the
    # existing 24.6 mm width budget, also when the fingers are flexed.
    lay = shape.layout
    M, frames = lay.cage.limit, lay.rig.sk.frames(pose)
    points = M @ control
    pairs, axes, widths = [], [], []
    for digit in DIGITS[:4]:
        rings = zip(lay.rings[digit], stations(lay.rig, digit))
        ids = np.unique(np.concatenate([r for r, (bone, y) in rings if bone == 1 and abs(y) < 9.]))
        axis = frames[digit + "_pip"][:3, 0]
        x = points[ids] @ axis
        a, b = np.nonzero(x[None, :] - x[:, None] > 24.)
        pairs.append(M[ids[a]] - M[ids[b]])
        axes.append(np.tile(axis, (len(a), 1)))
        widths.append(x[b] - x[a] - 24.56)
    return sp.vstack(pairs), np.vstack(axes), np.concatenate(widths)


def _step(solve, A, n, need, M, displacement):
    """Minimum change in the original fit metric, with one-sided contacts.

    Solve the nonnegative dual. A small compliance damps redundant contacts.
    Add supporting planes to the travel bound only where it is active.
    """
    def shift(w):
        return solve(A.T @ (w[:, None] * n))

    def loss(w):
        z = _dot(A @ shift(w), n) + .0006 * w
        return w @ (.5 * z - need), z - need

    weights = np.zeros(len(need))
    for iteration in range(4):
        result = minimize(loss, weights, jac=True, bounds=[(0., None)] * len(need),
                          method="L-BFGS-B", options={"maxiter": 140 if iteration else 130,
                                                     "ftol": 1.e-11, "gtol": 1.e-5})
        change = shift(result.x)
        move = M @ (displacement + change)
        length = np.linalg.norm(move, axis=1)
        hit = np.flatnonzero(length > TRAVEL + .002)
        if not len(hit):
            break
        axis = move[hit] / length[hit, None]
        need = np.r_[need, _dot((M @ displacement)[hit], axis) - TRAVEL]
        A = sp.vstack([A, -M[hit]], format="csr")
        n = np.vstack([n, axis])
        weights = np.r_[result.x, np.zeros(len(hit))]
    return change


def _lining(shape, control, metric, basis, rows, x, radius):
    """Restore thickness where opposed vertex normals cancel in a web.

    Work on the inside only. Restrict the solve to controls supporting thin
    patches or near the travel cap. Keep the clearance already won at the
    mechanism, even at the backs of adjacent hinges.
    """
    cage = shape.layout.cage
    M = cage.limit
    start = _offset_control(shape, shape.thickness)
    inner = _offset_control(replace(shape, control=control), shape.thickness)
    outside, normal = _surface(cage, control, basis)
    tree = cKDTree(outside)
    for iteration in range(3):
        p, n = _surface(cage, inner, basis)
        d, j = tree.query(p, distance_upper_bound=.55)
        i = np.flatnonzero(np.isfinite(d) & (p[:, 1] > 0.))
        j = j[i]
        depth = .275 - _dot(outside[j] - p[i], normal[j])
        thin = (depth > -.045) & (_dot(n[i], normal[j]) > .55)
        i, j, depth = i[thin], j[thin], depth[thin]
        keep = _worst(p[i], depth, .75)
        i, j, depth = i[keep], j[keep], depth[keep]
        if depth.max(initial=0.) < .004:
            break
        wall = rows(i)
        if iteration == 0:
            initial = p
            active = abs(wall).max(axis=0).toarray().ravel() > .002
            active |= np.linalg.norm(M @ (inner - start), axis=1) > .405
            K = metric + 2. * (M.T @ M)
            local = splu(K.tocsc()[active][:, active]).solve

            def solve(b):
                delta = np.zeros_like(b)
                delta[active] = local(b[active])
                return delta

        d, k = cKDTree(p).query(x, distance_upper_bound=1.3)
        near = np.flatnonzero(np.isfinite(d))
        k = k[near]
        miss = _dot(x[near] - p[k], n[k]) + radius[near]
        spare = _dot(initial[k] - x[near], n[k]) - radius[near]
        need = miss + np.minimum(.070, spare)
        close = need > -.3
        k, need = k[close], need[close]
        take = _worst(p[k], need, .55)
        k, need = k[take], need[take]
        A = sp.vstack([wall, rows(k)], format="csr")
        axes = np.vstack([-normal[j], n[k]])
        inner += _step(solve, A, axes, np.r_[depth, need], M, inner - start)
    return inner, float(np.linalg.norm(M @ (inner - start), axis=1).max())


def relieve(shape, pose, metric):
    """Solve the contact inequalities. Reject travel or unsupported poses."""
    from .balanced import SUPPORTED_POSES

    layout = shape.layout
    cage, M = layout.cage, layout.cage.limit
    x, radius = _contacts(layout.rig, pose)
    bed = _bed(shape, pose)
    solve = splu((metric + .3 * (M.T @ M) + 500. * (bed.T @ bed)).tocsc()).solve
    grid = (np.arange(GRID) + .5) / GRID
    (u, du), (v, dv) = (_basis(g.ravel()) for g in np.meshgrid(grid, grid))
    basis = _weights(u, v), _weights(du, v), _weights(u, dv)
    label = np.repeat(_labels(layout)[cage.quads].max(1), GRID ** 2)

    def rows(i):
        face, sample = np.divmod(i, GRID ** 2)
        return _rows(cage, face, basis[0][sample])

    control = shape.control.copy()
    for iteration in range(3):
        inner = _offset_control(replace(shape, control=control), shape.thickness)
        p, n = _surface(cage, inner, basis)
        if iteration == 0:
            initial = p
        d, i = cKDTree(p).query(x, distance_upper_bound=1.3)
        keep = np.isfinite(d)
        q, r, i = x[keep], radius[keep], i[keep]
        miss = _dot(q - p[i], n[i]) + r
        # Taper the sampling allowance at deep contacts. Recompute the actual
        # offset each pass instead of accumulating that allowance each time.
        original = _dot(q - initial[i], n[i]) + r
        need = miss + np.clip(.415 - original, .025, np.where(r > 0, .06, .095))
        close = need > -.16
        i, need = i[close], need[close]
        take = _worst(p[i], need)
        i, need = i[take], need[take]
        outer = _surface(cage, control, basis)
        pair, axes, space = _facing(*outer, label, rows)
        # A concave web can leave little material above an otherwise clear
        # jacket. Protect the outer cover independently of the inner offset.
        op, on = outer
        centres = x[radius > 0]
        dist, j = cKDTree(op).query(centres, distance_upper_bound=1.3)
        centres, j = centres[np.isfinite(dist)], j[np.isfinite(dist)]
        cover = _dot(centres - op[j], on[j]) + routes.OD / 2 + layout.rig.side
        near = cover > -.10
        j, cover = j[near], cover[near]
        keep = _worst(op[j], cover)
        j, cover = j[keep], cover[keep]
        width, lateral, excess = _width(shape, pose, control)
        A = sp.vstack([rows(i), pair, rows(j), width], format="csr")
        normals = np.vstack([n[i], axes, on[j], lateral])
        need = np.r_[need, space, cover, excess]
        if need.max(initial=0.) < .004:
            break
        control += _step(solve, A, normals, need, M, control - shape.control)
    travel = float(np.linalg.norm(M @ (control - shape.control), axis=1).max())
    lining, inside = _lining(shape, control, metric, basis, rows, x, radius)
    if not np.isfinite([travel, inside]).all() or max(travel, inside) > .420:
        raise ValueError(f"Seam relief outside the fitted range in {pose}: {travel:.4f}, {inside:.4f} mm")
    if pose not in SUPPORTED_POSES:
        raise ValueError(f"unsupported pose {pose!r}")
    return replace(shape, control=control, pattern=shape.control, lining=lining,
                   report={**shape.report, "relief_mm": travel, "lining_relief_mm": inside})
