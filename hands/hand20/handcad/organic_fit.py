"""Measure the Pearl skin against real mechanism solids and against itself.

Independent of the fit's own convex keep-outs: hard parts are sampled on their
CAD tessellation and compared with the actual inner and outer skin surfaces.
Designed air, contact and measured penetration are reported separately.
"""
from __future__ import annotations

from collections import defaultdict

import numpy as np
from scipy.spatial import cKDTree

from . import organic
from .organic_shape import DIGITS, _dense, _labels, layout

SOFT = ("loom", "tap", "wire", "flex", "strap", "tie")     # deformable references


def sample(hand, pose="neutral", m=7):
    """Dense outer/inner points, outward normals, wall vectors, digit labels."""
    cage, C, s = organic.control(hand, pose)
    keep = organic._glove_cage(hand)[1]
    quads = len(cage.quads) - (organic.LIP_ROWS + 1) * organic.LOOP
    half = quads // 2
    S, Su, Sv = cage.sampler(m)
    P, N = S @ C, np.cross(Su @ C, Sv @ C)
    N /= np.linalg.norm(N, axis=1)[:, None]
    k = half * m * m
    lab = _labels(s.layout)[keep]
    q = cage.quads[:half]
    face = lab[q].max(1)
    return dict(outer=P[:k], outer_n=N[:k], inner=P[k:2*k], inner_n=-N[k:2*k],
                digit=np.repeat(face, m * m), report=s.report)


def _near(d, own):
    """Samples on one digit or the palm it grows from, never on a neighbour."""
    return (d["digit"] == own) | (d["digit"] == -1) if own >= 0 else np.ones(len(d["digit"]), bool)


def wall(d):
    """Shortest inner to outer distance through the wall, not web to web."""
    out = np.empty(len(d["inner"]))
    for own in range(-1, 5):
        i, near = d["digit"] == own, _near(d, own)
        out[i] = cKDTree(d["outer"][near]).query(d["inner"][i])[0]
    return out


def neighbour_gap(d, reach=15.):
    """Signed outside to outside gap per pair of digits, negative is overlap."""
    out = {}
    for i in range(5):
        a = d["digit"] == i
        for j in range(i + 1, 5):
            b = d["digit"] == j
            r, k = cKDTree(d["outer"][b]).query(d["outer"][a], distance_upper_bound=reach)
            hit = np.isfinite(r)
            if not hit.any():
                continue
            r, k, q = r[hit], k[hit], d["outer"][a][hit]
            nb = d["outer_n"][b][k]
            face = np.einsum("ij,ij->i", d["outer_n"][a][hit], nb) < -.5
            if face.any():
                # Which side of the neighbour's skin is this point on?
                side = np.einsum("ij,ij->i", q - d["outer"][b][k], nb)
                out[f"{DIGITS[i]}-{DIGITS[j]}"] = float(np.where(side < 0, -r, r)[face].min())
    return out


def inner_mesh(hand, pose, m=3):
    """Closed up to the wrist, corner to corner triangles of the inside."""
    return _sheet(hand, pose, m, 1)


def _sheet(hand, pose, m, which):
    """One surface only. Avoid welding a whole glove to inspect a fingertip."""
    cage, C, _ = organic.control(hand, pose)
    half = (len(cage.quads) - (organic.LIP_ROWS + 1) * organic.LOOP) // 2
    b = (cage.bezier @ C).reshape(-1, 4, 4, 3)[which * half:(which + 1) * half]
    u = np.linspace(0, 1, m + 1)
    B = np.stack([(1 - u)**3, 3*u*(1 - u)**2, 3*u*u*(1 - u), u**3], 1)
    P = np.einsum("ai,bj,fijk->fabk", B, B, b)
    p, q, r, t = P[:, :-1, :-1], P[:, 1:, :-1], P[:, 1:, 1:], P[:, :-1, 1:]
    return np.concatenate([np.stack(x, -2).reshape(-1, 3, 3) for x in ((p, q, r), (p, r, t))])


def inside(q, tri, batch=12):
    """Winding number of a nearly closed surface, about 1 inside and 0 out."""
    out = np.empty(len(q))
    for i in range(0, len(q), batch):
        v = tri[None] - q[i:i + batch, None, None]
        n = np.linalg.norm(v, axis=3)
        a, b, c = v[:, :, 0], v[:, :, 1], v[:, :, 2]
        det = np.einsum("ijk,ijk->ij", a, np.cross(b, c))
        div = (n.prod(2) + np.einsum("ijk,ijk->ij", a, b) * n[:, :, 2]
               + np.einsum("ijk,ijk->ij", b, c) * n[:, :, 0]
               + np.einsum("ijk,ijk->ij", c, a) * n[:, :, 1])
        out[i:i + batch] = np.arctan2(det, div).sum(1) / (2 * np.pi)
    return np.abs(out)


def triangles(parts, tolerance=.1, angle=.4):
    """Neutral world triangles by (name, link, group)."""
    out = []
    for q in parts:
        v, f = q.shape.tessellate(tolerance, angle)
        out.append((q.name, q.link, q.group,
                    np.array([a.toTuple() for a in v])[np.array(f)]))
    return out


def fit_report(hand, pose, hard, pitch=1.2):
    """Clearance of every hard part to the inside of the skin, mm."""
    d = sample(hand, pose)
    D = hand.skeleton.delta(pose)
    trees = {}
    for own in range(-1, 5):
        i = np.flatnonzero(_near(d, own))
        trees[own] = cKDTree(d["inner"][i]), i
    rows, soft = [], []
    shell = inner_mesh(hand, pose)
    for name, link, group, tri in hard:
        p = _dense(tri, pitch)
        T = D[link]
        p = p @ T[:3, :3].T + T[:3, 3]
        p = p[p[:, 1] > 3.]                   # the wrist seat is a bonded joint
        if not len(p):
            continue
        # A link touches its own finger's skin. Neighbours are measured apart.
        own = next((n for n, x in enumerate(DIGITS) if link.startswith(x)), -1)
        r, k = trees[own][0].query(p)
        k = trees[own][1][k]
        # Signed along the skin normal, positive inside the glove.
        side = np.einsum("ij,ij->i", d["inner"][k] - p, d["inner_n"][k])
        gap = np.where(side >= 0, r, -np.minimum(r, -side))
        # Near a fold the closest normal can lie. Winding settles every hit,
        # deepest first, until one is truly outside.
        while gap.min() < -.02:
            odd = np.argsort(gap)[:200]
            odd = odd[gap[odd] < -.02]
            within = inside(p[odd], shell) > .5
            gap[odd[within]] = r[odd[within]]
            if not within.all():
                gap[odd[~within]] = -r[odd[~within]]
                break
        i = int(gap.argmin())
        row = dict(part=name, gap_mm=round(float(gap[i]), 3),
                   at=[round(float(x), 1) for x in p[i]])
        (soft if any(t in name for t in SOFT) else rows).append(row)
    rows.sort(key=lambda r: r["gap_mm"])
    soft.sort(key=lambda r: r["gap_mm"])
    w = wall(d)
    groups = defaultdict(lambda: 1e9)
    for r in rows:
        key = "_".join(r["part"].split("_")[:2])
        groups[key] = min(groups[key], r["gap_mm"])
    return dict(pose=pose, hard_parts=len(rows), min_gap_mm=rows[0]["gap_mm"],
                penetrating=[r for r in rows if r["gap_mm"] < -.02],
                closest=rows[:8], wiring=soft[:6],
                wall_mm=dict(min=round(float(w.min()), 3), median=round(float(np.median(w)), 3),
                             max=round(float(w.max()), 3)),
                neighbour_gap_mm={k: round(v, 2) for k, v in neighbour_gap(d).items()})


def _to_triangles(p, T):
    """Shortest distance from one point to a few triangles."""
    a, b, c = T[:, 0], T[:, 1], T[:, 2]
    n = np.cross(b - a, c - a)
    L = np.linalg.norm(n, axis=1)
    n = n / np.maximum(L, 1e-12)[:, None]
    h = np.einsum("ij,ij->i", p - a, n)
    q = p - h[:, None] * n
    over, best = L > 1e-12, np.full(len(T), 1e9)
    for u, v in ((a, b), (b, c), (c, a)):
        e = v - u
        over &= np.einsum("ij,ij->i", np.cross(e, q - u), n) >= 0
        t = np.clip(np.einsum("ij,ij->i", p - u, e) / np.maximum((e * e).sum(1), 1e-20), 0, 1)
        best = np.minimum(best, np.linalg.norm(p - u - t[:, None] * e, axis=1))
    return float(np.minimum(best, np.where(over, abs(h), 1e9)).min())


def wire_room(hand, pose, wires):
    """Least room from each posed wire to the inside of the skin, mm, worst first.

    `wires` come from `triangles` of parts already posed in world mm. Measure
    sampled wire points to inner triangles and check containment by winding.
    The separate mesh-to-mesh check also sees contacts between samples.
    """
    skin = inner_mesh(hand, pose, 6)
    mid = skin.mean(1)
    n = np.cross(skin[:, 1] - skin[:, 0], skin[:, 2] - skin[:, 0])
    n *= np.sign(np.einsum("ij,ij->", mid - mid.mean(0), n))
    n /= np.maximum(np.linalg.norm(n, axis=1), 1e-12)[:, None]
    tree, rows = cKDTree(mid), []
    for name, _, _, tri in wires:
        p = _dense(tri, .5)
        p = p[p[:, 1] > 4.]
        if not len(p):
            continue
        r, k = tree.query(p, k=60)
        side = np.einsum("ij,ij->i", mid[k[:, 0]] - p, n[k[:, 0]])
        i = np.unique(np.r_[np.argsort(r[:, 0])[:20],
                            np.argsort(np.where(r[:, 0] < 3., side, 9.))[:20]])
        gap = np.array([_to_triangles(p[j], skin[k[j]]) for j in i])
        gap = np.where(inside(p[i], skin, 6) > .5, gap, -gap)
        j = int(gap.argmin())
        rows.append(dict(part=name, gap_mm=round(float(gap[j]), 3),
                         at=[round(float(x), 1) for x in p[i][j]]))
    return sorted(rows, key=lambda r: r["gap_mm"])


# ------------------------------------------------------- closed mesh and form
def skin_mesh(hand, pose, m=4):
    """Welded closed triangles of the whole skin: corners, vertex ids, patch ids."""
    cage, C, _ = organic.control(hand, pose)
    return mesh(cage, C, m)


def mesh(cage, C, m=4):
    u = np.linspace(0, 1, m + 1)
    B = np.stack([(1 - u)**3, 3*u*(1 - u)**2, 3*u*u*(1 - u), u**3], 1)
    P = np.einsum("ai,bj,fijk->fabk", B, B, (cage.bezier @ C).reshape(-1, 4, 4, 3))
    p, q, r, t = P[:, :-1, :-1], P[:, 1:, :-1], P[:, 1:, 1:], P[:, :-1, 1:]
    tri = np.concatenate([np.stack(x, -2).reshape(-1, 3, 3) for x in ((p, q, r), (p, r, t))])
    face = np.tile(np.repeat(np.arange(len(P)), m * m), 2)
    ids = np.unique((tri.reshape(-1, 3) / 1e-5).round().astype(np.int64), axis=0,
                    return_inverse=True)[1].reshape(-1, 3)
    return tri, ids, face


def crossings(tri, ids, chunk=400_000):
    """Pairs of triangles that share no corner yet pass through each other."""
    c = tri.mean(1)
    size = np.linalg.norm(tri - c[:, None], axis=2).max(1)
    # Size classes bound the search radius. Query blocks limit scratch space
    # even when a few long palm patches sit next to the small wrist triangles.
    bins = np.floor(2 * np.log2(np.maximum(size, 1e-9)))
    groups = [np.flatnonzero(bins == k) for k in np.unique(bins)]
    trees = [cKDTree(c[g]) for g in groups]
    out = []
    for i, a in enumerate(groups):
        for j in range(i, len(groups)):
            b = groups[j]
            for begin in range(0, len(a), 4096):
                block = a[begin:begin + 4096]
                near = cKDTree(c[block]).sparse_distance_matrix(
                    trees[j], size[block].max() + size[b].max(), output_type="coo_matrix")
                p, q = block[near.row], b[near.col]
                keep = near.data < size[p] + size[q]
                if i == j:
                    keep &= p < q
                p, q = p[keep], q[keep]
                keep = ~(ids[p][:, :, None] == ids[q][:, None]).any((1, 2))
                p, q = p[keep], q[keep]
                for k in range(0, len(p), chunk):
                    x, y = p[k:k + chunk], q[k:k + chunk]
                    hit = _pierce(tri[x], tri[y]) | _pierce(tri[y], tri[x])
                    if hit.any():
                        out.append(np.stack([x[hit], y[hit]], 1))
    return np.concatenate(out) if out else np.empty((0, 2), dtype=int)


def _pierce(A, B, eps=1e-7):
    """Does any edge of A go through the inside of B?"""
    a, e1, e2 = B[:, 0], B[:, 1] - B[:, 0], B[:, 2] - B[:, 0]
    any_hit = np.zeros(len(A), bool)
    for k in range(3):
        p, d = A[:, k], A[:, (k + 1) % 3] - A[:, k]
        h = np.cross(d, e2)
        det = np.einsum("ij,ij->i", e1, h)
        f = 1 / np.where(np.abs(det) < 1e-14, np.inf, det)
        s = p - a
        u = f * np.einsum("ij,ij->i", s, h)
        g = np.cross(s, e1)
        v, t = f * np.einsum("ij,ij->i", d, g), f * np.einsum("ij,ij->i", e2, g)
        any_hit |= (u > eps) & (v > eps) & (u + v < 1 - eps) & (t > eps) & (t < 1 - eps)
    return any_hit


def side_line(tri, frame, step=.05):
    """Dense points of the outside on the mid plane of a fingertip, as (Y, Z)."""
    q = (np.asarray(tri).reshape(-1, 3) - frame[:3, 3]) @ frame[:3, :3]
    q = q.reshape(-1, 3, 3)
    q = q[(np.abs(q[:, :, 1]) < 35).all(1) & (np.abs(q[:, :, 2]) < 14).all(1)]
    x = q[:, :, 0]
    ends = []
    for k in range(3):                      # the corner alone on its side of the plane
        i, j = (k + 1) % 3, (k + 2) % 3
        m = (x[:, k] * x[:, i] < 0) & (x[:, k] * x[:, j] <= 0)
        cut = [q[m, k] + (q[m, n] - q[m, k]) * (x[m, k] / (x[m, k] - x[m, n]))[:, None] for n in (i, j)]
        ends.append(np.stack(cut, 1))
    ends = np.concatenate(ends)[:, :, 1:]
    count = np.ceil(np.linalg.norm(ends[:, 1] - ends[:, 0], axis=1) / step).astype(int) + 1
    t = np.concatenate([np.linspace(0, 1, n) for n in count])[:, None]
    a, b = np.repeat(ends[:, 0], count, 0), np.repeat(ends[:, 1], count, 0)
    return a * (1 - t) + b * t


def side_error(tri, frame, y, dorsal, palmar):
    """Distance from each approved side point to the finished skin, mm."""
    line = side_line(tri, frame)
    tree = cKDTree(line)
    return dict(apex_y=float(line[:, 0].max()),
                dorsal=tree.query(np.c_[y, dorsal])[0], palmar=tree.query(np.c_[y, palmar])[0])


def _cuts(tri, y):
    """Where the triangles cross each plane Y = y."""
    e = np.concatenate([tri[:, [0, 1]], tri[:, [1, 2]], tri[:, [2, 0]]])
    lo, hi = e[..., 1].min(1), e[..., 1].max(1)
    for v in y:
        p, q = np.moveaxis(e[(lo <= v) & (hi > v)], 1, 0)
        yield p + ((v - p[:, 1]) / (q[:, 1] - p[:, 1]))[:, None] * (q - p)


def outline_dip(tri, frame, reach, start=2., step=.5):
    """Deepest hollow of a fingertip outline: how far it falls under a line pulled taut from
    ``start`` past the joint to the tip, seen in nine directions round the back. {degrees: (mm, y)}"""
    q = (tri - frame[:3, 3]) @ frame[:3, :3]
    y = np.arange(start, reach - .25, step)
    rows, out = list(_cuts(q, y)), {}
    for a in (0, 30, 45, 60, 90, 120, 135, 150, 180):
        c, s = np.cos(np.radians(a)), np.sin(np.radians(a))
        h = np.array([(r[:, 0] * c + r[:, 2] * s).max() for r in rows])
        slope = (h[None] - h[:, None]) / np.where(y[None] > y[:, None], y[None] - y[:, None], np.inf)
        taut, i = h.copy(), 0
        while i < len(y) - 1:               # next corner of the upper convex line
            k = i + 1 + int(slope[i, i + 1:].argmax())
            taut[i:k + 1] = np.interp(y[i:k + 1], y[[i, k]], h[[i, k]])
            i = k
        out[a] = float((taut - h).max()), float(y[(taut - h).argmax()])
    return out


def digit_mesh(hand, pose, digit, m=10):
    """Outer triangles of one digit alone."""
    lay, (cage, keep) = layout(hand), organic._glove_cage(hand)
    half = (len(cage.quads) - (organic.LIP_ROWS + 1) * organic.LOOP) // 2
    lab = _labels(lay)[keep][np.array(cage.quads[:half])].max(1)
    tri = outside_mesh(hand, pose, m)
    return tri[np.tile(np.repeat(lab, m * m), 2) == DIGITS.index(digit)]


def outside_mesh(hand, pose, m=10):
    """Triangles of the outer skin alone."""
    return _sheet(hand, pose, m, 0)
