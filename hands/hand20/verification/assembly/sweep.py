"""Two tests: free radius around a driver axis, and straight-line insertion."""
from __future__ import annotations

import numpy as np

from .model import transform_box

STEP = .5        # mm between insertion samples
HIT = .02        # mm3, above the noise from 0.03 mm facets
GAP = 2.5        # mm, passing gaps above this are not recorded
REACH = 12.      # mm, free radius is not resolved beyond this


def _segment_distance(a, b):
    """Origin to 2D segments, row by row."""
    d = b - a
    n = (d * d).sum(1)
    t = np.clip(-(a * d).sum(1) / np.where(n > 0, n, 1.), 0, 1)
    return np.linalg.norm(a + t[:, None] * d, axis=1)


def _slab_radius(tri, z0, z1):
    """Least distance from the z axis to triangles, counting only z0 < z < z1."""
    z = tri[:, :, 2]
    tri = tri[(z.max(1) > z0) & (z.min(1) < z1)]
    if not len(tri):
        return np.inf
    best = np.inf
    cuts = {z0: [], z1: []}
    for i in range(3):
        a, b = tri[:, i], tri[:, (i + 1) % 3]
        dz = b[:, 2] - a[:, 2]
        safe = np.where(abs(dz) > 1e-12, dz, 1.)
        lo, hi = np.zeros(len(a)), np.ones(len(a))
        for plane, keep in ((z0, 1), (z1, -1)):
            t = (plane - a[:, 2]) / safe
            cross = (abs(dz) > 1e-12) & (t >= 0) & (t <= 1)
            cuts[plane].append(np.where(cross[:, None], a[:, :2] + t[:, None] * (b - a)[:, :2], np.nan))
            entering = dz * keep > 0
            lo = np.where(cross & entering, np.maximum(lo, t), lo)
            hi = np.where(cross & ~entering, np.minimum(hi, t), hi)
        mid = a[:, 2] + (lo + hi) / 2 * dz
        ok = (hi >= lo) & (mid >= z0) & (mid <= z1)
        if ok.any():
            p, q = (a + t[:, None] * (b - a) for t in (lo, hi))
            best = min(best, _segment_distance(p[ok, :2], q[ok, :2]).min())
    for sides in cuts.values():
        pts = np.stack(sides, 1)
        for i in range(3):
            p, q = pts[:, i], pts[:, (i + 1) % 3]
            ok = np.isfinite(p).all(1) & np.isfinite(q).all(1)
            if ok.any():
                best = min(best, _segment_distance(p[ok], q[ok]).min())
    # A large face can surround the axis without any edge coming near it.
    a, b, c = tri[:, 0], tri[:, 1], tri[:, 2]
    det = (b[:, 0]-a[:, 0])*(c[:, 1]-a[:, 1]) - (c[:, 0]-a[:, 0])*(b[:, 1]-a[:, 1])
    ok = abs(det) > 1e-12
    a, b, c, det = a[ok], b[ok], c[ok], det[ok]
    u = (-a[:, 0]*(c[:, 1]-a[:, 1]) + a[:, 1]*(c[:, 0]-a[:, 0])) / det
    v = (-(b[:, 0]-a[:, 0])*a[:, 1] + (b[:, 1]-a[:, 1])*a[:, 0]) / det
    h = a[:, 2] + u*(b[:, 2]-a[:, 2]) + v*(c[:, 2]-a[:, 2])
    if ((u >= 0) & (v >= 0) & (u + v <= 1) & (h > z0) & (h < z1)).any():
        return 0.
    return float(best)


def free_radius(lane, T, scene, start, stop):
    """Clear radius around the tool axis for each nearby part, nearest first.

    Distances are measured square to the axis, between `start` and `stop` mm
    above the screw head. Zero means that a solid crosses the axis.
    """
    out = T[:3, :3] @ lane.out
    top = T[:3, :3] @ lane.top + T[:3, 3]
    side = np.eye(3)[np.argmin(abs(out))]
    x = np.cross(out, side)
    x /= np.linalg.norm(x)
    R = np.array([x, np.cross(out, x), out])
    a, b = top + out * start, top + out * stop
    lo, hi = np.minimum(a, b) - REACH, np.maximum(a, b) + REACH
    rows = []
    for item, M in scene:
        box = transform_box(item.box, M)
        if (box[0] > hi).any() or (box[1] < lo).any():
            continue
        r = min(_slab_radius(((v @ M[:3, :3].T + M[:3, 3] - top) @ R.T)[f], start, stop)
                for v, f in item.mesh)
        if r < REACH:
            rows.append((round(r, 3), item.name))
    return sorted(rows)


def insertion(movers, scene, out, travel, step=STEP, gaps=None):
    """Back the movers out along `out` and list every solid they pass through.

    The seated position itself is skipped because mating faces touch there.
    Returns {(mover, obstacle): (largest overlap mm3, offset mm)}. Pass a dict
    as `gaps` to collect the least passing gap per pair after 3 mm of travel.
    """
    out = np.asarray(out, float)
    offsets = np.arange(step, travel + step / 2, step)
    pad = 0. if gaps is None else GAP
    still = [(i, M, transform_box(i.box, M)) for i, M in scene]
    hits = {}
    for a, A in movers:
        box = transform_box(a.box, A)
        for b, B, other in still:
            # Interval of travel in which the two boxes overlap on every axis.
            lo, hi = 0., travel
            for k in range(3):
                near, far = other[0, k] - box[1, k] - pad, other[1, k] - box[0, k] + pad
                if abs(out[k]) < 1e-9:
                    if near > 0 or far < 0:
                        lo, hi = 1., 0.
                else:
                    t = sorted((near / out[k], far / out[k]))
                    lo, hi = max(lo, t[0]), min(hi, t[1])
            use = offsets[(offsets >= lo) & (offsets <= hi)]
            if not len(use):
                continue
            left = [s.transform(A[:3]) for s in a.solids]
            right = [s.transform(B[:3]) for s in b.solids]
            for t in use:
                moved = [m.translate(tuple(out * t)) for m in left]
                v = sum((m ^ r).volume() for m in moved for r in right)
                if gaps is not None and t >= 3. and abs(t / 1.5 % 1) < 1e-6:
                    g = min(m.min_gap(r, GAP) for m in moved for r in right)
                    if g < gaps.get((a.name, b.name), (GAP, 0))[0]:
                        gaps[a.name, b.name] = (round(g, 3), float(t))
                if v > hits.get((a.name, b.name), (HIT, 0))[0]:
                    hits[a.name, b.name] = (round(v, 3), float(t))
    return hits


def solid_spans(item, M, lane, u, v):
    """Intervals where a line parallel to the screw axis is inside the part.

    `u, v` offset the line from the axis. Heights are measured from the head
    top toward the tool, so the shank has negative values.
    """
    side = np.eye(3)[np.argmin(abs(lane.out))]
    x = np.cross(lane.out, side)
    x /= np.linalg.norm(x)
    R = np.array([x, np.cross(lane.out, x), lane.out])
    spans = []
    for vertices, faces in item.mesh:
        tri = ((vertices @ M[:3, :3].T + M[:3, 3] - lane.top) @ R.T - [u, v, 0])[faces]
        near = (tri[:, :, :2].min(1) <= 0).all(1) & (tri[:, :, :2].max(1) >= 0).all(1)
        a, b, c = tri[near].transpose(1, 0, 2)
        det = (b[:, 0]-a[:, 0])*(c[:, 1]-a[:, 1]) - (c[:, 0]-a[:, 0])*(b[:, 1]-a[:, 1])
        ok = abs(det) > 1e-12
        a, b, c, det = a[ok], b[ok], c[ok], det[ok]
        s = (-a[:, 0]*(c[:, 1]-a[:, 1]) + a[:, 1]*(c[:, 0]-a[:, 0])) / det
        t = (-(b[:, 0]-a[:, 0])*a[:, 1] + (b[:, 1]-a[:, 1])*a[:, 0]) / det
        hit = (s >= 0) & (t >= 0) & (s + t <= 1)
        z = np.sort((a[:, 2] + s*(b[:, 2]-a[:, 2]) + t*(c[:, 2]-a[:, 2]))[hit])
        z = z[np.r_[True, np.diff(z) > 1e-6]] if len(z) else z
        if len(z) % 2 == 0:
            spans += [tuple(p) for p in z.reshape(-1, 2)]
    return spans


def first_face(items, points, x, reach):
    """Lowest X where a line along +X from (x, points) meets the items.

    Meshes and points share one frame. Faces up to 0.3 behind `x` count too,
    so an overlap gives a value below `x`. Returns one X per point, or inf.
    """
    points = np.asarray(points, float)
    r = np.linalg.norm(points, axis=1)
    best = np.full(len(points), np.inf)
    for vertices, faces in items:
        tri = vertices[faces]
        far = np.linalg.norm(tri[:, :, 1:], axis=2).max(1)
        tri = tri[(tri[:, :, 0].max(1) > x - .3) & (tri[:, :, 0].min(1) < x + reach) & (far >= r.min())]
        a, b, c = tri.transpose(1, 0, 2)
        u, v = b - a, c - a
        det = u[:, 1] * v[:, 2] - u[:, 2] * v[:, 1]
        ok = abs(det) > 1e-9                      # walls parallel to the line cannot be met
        a, u, v, det = a[ok], u[ok], v[ok], det[ok]
        if not len(a):
            continue
        for k in range(0, len(points), 256):
            d = points[k:k + 256, None] - a[None, :, 1:]
            s = (d[..., 0] * v[:, 2] - d[..., 1] * v[:, 1]) / det
            t = (u[:, 1] * d[..., 1] - u[:, 2] * d[..., 0]) / det
            hit = (s >= -1e-9) & (t >= -1e-9) & (s + t <= 1 + 1e-9)
            z = np.where(hit, a[:, 0] + s * u[:, 0] + t * v[:, 0], np.inf)
            z = np.where((z > x - .3) & (z < x + reach), z, np.inf)
            best[k:k + 256] = np.minimum(best[k:k + 256], z.min(1))
    return best
