"""B Pearl: one continuous white skin over the whole HAND20 mechanism.

The skin is a thin fabric backed elastomer dip. It is modelled as a single
closed NURBS solid (outside, rolled lip, inside), re-solved for each pose, and
clamps to the common palm cuff through a printed ring. Units are mm.

``build()`` follows the module contract. The skin deforms, so it opts in to
posed world output. ``build("rest")`` returns a draped skin, never a rigidly
moved neutral one. The drape is geometric. It predicts no stress or force.
"""
from __future__ import annotations

from dataclasses import replace
from functools import lru_cache

import cadquery as cq
import numpy as np
import scipy.sparse as sp
from scipy.sparse.linalg import splu
from scipy.spatial import cKDTree

from .core import Part
from .organic_hand import baseline
from .organic_nails import _bernstein, build_nails
from .organic_shape import (CLEAR, COLS, DENSE, DIGITS, LOOP, T_BODY, T_HINGE, T_TIP, Hand,
                            _labels, creased, fit, layout)
from .organic_surface import Cage, solid, solve_limits

POSED_WORLD = True
SUPPORTED_POSES = ("neutral", "personal", "spread", "rest", "pinch")
WHITE = "#EFECE7"               # fine matte white shell (contrasts with satin nails)
MAX_SHORTFALL = .25             # of the 0.25 mm nominal air (forbids any hard penetration)
FAIR = .3                       # fairing of the wall between its samples
FILL = 6                        # passes that restore the wall in a web floor
BOND = .25                      # air between skin and wrist ring
# Flush tapered wrist hem: wraps inward over wall thickness w with zero outward roll.
LIP_ANGLES = (-30., -90., -150.)
# Rows closing in on the hem, mm above it. Even steps keep the small lip patches
# from overshooting next to the long palm ones.
LIP_RISE = (2.6, 1.1, .4, .0)
LIP_ROWS = len(LIP_ANGLES) + 2 * (len(LIP_RISE) - 1)


@lru_cache(maxsize=4)
def _glove_cage(hand):
    """Outer, lip and inner connectivity. Vertices are outer, lip, inner."""
    lay = layout(hand)
    drop = set(np.concatenate(lay.stub)) | set(lay.end[1:-1, 1:-1].ravel())
    outer = [q for q in lay.quads if not drop.intersection(q)]
    keep = np.array(sorted({v for q in outer for v in q}))
    new = np.full(lay.count, -1)
    new[keep] = np.arange(len(keep))
    n, k = len(keep), LIP_ROWS
    outer = new[np.array(outer)]
    first = new[lay.rows[0]]
    rows = [first, *(n + i * LOOP + np.arange(LOOP) for i in range(k)), first + n + k * LOOP]
    quads = [*map(tuple, outer), *(tuple(q[::-1] + n + k * LOOP) for q in outer)]
    for a, b in zip(rows, rows[1:]):
        quads += [(b[i], b[(i + 1) % LOOP], a[(i + 1) % LOOP], a[i]) for i in range(LOOP)]
    return Cage(quads, 2 * n + k * LOOP), keep


def _down_to_hem(rows, y):
    """Points at height y on the solved surface between the hem and the next row.

    ``rows`` are the control points of the four rows round that strip. Following
    the surface itself keeps its slope, any other curve leaves a groove here.
    """
    c = [(np.roll(r, 1, 0) + 4 * r + np.roll(r, -1, 0)) / 6 for r in rows]
    k = np.stack([c[0] + 4 * c[1] + c[2], 3 * (c[2] - c[0]), 3 * (c[0] - 2 * c[1] + c[2]),
                  c[3] - c[0] + 3 * (c[1] - c[2])]) / 6
    t = np.full((len(c[0]), 1), .5)
    for _ in range(12):
        slope = k[1] + t * (2 * k[2] + 3 * t * k[3])
        t = t - ((k[0] + t * (k[1] + t * (k[2] + t * k[3])))[:, 1:2] - y) / slope[:, 1:2]
    q = k[0] + t * (k[1] + t * (k[2] + t * k[3]))
    q[:, 1] = y
    return q


def glove_points(hand, pose="neutral"):
    """Limit points of the outside, lip and inside, and the fitted shape."""
    s = fit(hand, _key(hand, pose))
    return _points(s), s


def _points(s):
    hand = s.hand
    _, keep = _glove_cage(hand)
    P = s.layout.cage.limit @ s.control
    N = s.layout.cage.vertex_normals(s.control)
    outer, inner = P[keep], _inside(s)[keep]
    row = s.layout.rows[0]
    w = s.thickness[row, None]
    out = N[row] * (1, 0, 1)
    out /= np.linalg.norm(out, axis=1)[:, None]
    near = [s.control[r] for r in (s.layout.stub[0], row, s.layout.rows[1], s.layout.rows[2])]

    def level(rise):
        return _down_to_hem(near, hand.hem + rise)
    # The wrist edge turns inward round half the wall, never proud of the skin.
    base = level(LIP_RISE[-1])
    lip = [level(h) for h in LIP_RISE[1:]]
    for g in np.radians(LIP_ANGLES):
        ring = base - out * (.5 * w * (1 - np.cos(g)))
        ring[:, 1] += .5 * w[:, 0] * np.sin(g)
        lip.append(ring)
    lip += [level(h) - out * w for h in LIP_RISE[:0:-1]]
    at = np.searchsorted(keep, row)
    outer[at] = level(LIP_RISE[0])
    inner[at] = outer[at] - out * w
    return np.concatenate([outer, *lip, inner])


@lru_cache(maxsize=8)
def _inside(s):
    """Limit points of the inner skin, one local thickness under the outside.

    Offsetting the vertices alone leaves the patches between them up to half a
    millimetre off at a web. This fits the whole patch surface to dense samples
    of the true normal offset, with a little fairing against ripple. ``fit`` has
    already opened every crease that is tighter than the wall.
    """
    cage, M = s.layout.cage, s.layout.cage.limit
    S, Su, Sv = cage.sampler(DENSE)
    N = np.cross(Su @ s.control, Sv @ s.control)
    N /= np.maximum(np.linalg.norm(N, axis=1), 1e-9)[:, None]
    goal = S @ s.control - (S @ s.thickness)[:, None] * N
    P = M @ s.control - s.thickness[:, None] * cage.vertex_normals(s.control)
    fixed = np.zeros(s.layout.count)        # the wrist hem is a bonded seat
    fixed[np.r_[s.layout.rows[0], s.layout.end.ravel(), np.concatenate(s.layout.stub)]] = 1e3
    L = cage.laplacian(M @ s.control)
    B = L @ L
    lu = splu((S.T @ S + M.T @ sp.diags(fixed) @ M + FAIR * B.T @ B).tocsc())
    # Fair the wall itself, the vector from outside to inside, not the skin.
    out, hem = S @ s.control, M.T @ (fixed[:, None] * (P - M @ s.control))
    C = s.control + lu.solve(S.T @ (goal - out) + hem)
    # In the floor of a web both sides share one patch and the wall averages
    # thin. Step those samples away from the outside until the wall is back.
    lab = np.repeat(_labels(s.layout)[cage.quads].max(1), DENSE**2)
    trees = [(own, np.flatnonzero((lab == own) | (lab == -1) if own >= 0 else lab > -2))
             for own in range(-1, 5)]
    trees = [(np.flatnonzero(lab == own), cKDTree(out[i]), i) for own, i in trees]
    need = .85 * (S @ s.thickness)
    for _ in range(FILL):
        Q, lack = S @ C, np.zeros((len(goal), 3))
        for i, tree, near in trees:
            r, k = tree.query(Q[i])
            away = Q[i] - out[near[k]]
            thin = np.maximum(need[i] - r, 0.)
            lack[i] = away * (thin / np.maximum(r, .05))[:, None]
        if not lack.any():
            break
        goal = goal + lack
        C = s.control + lu.solve(S.T @ (goal - out) + hem)
    return M @ C


def _key(hand, pose):
    k = hand.skeleton
    if isinstance(pose, str):
        if pose not in k.POSES:
            raise ValueError(f"unknown pose {pose!r}")
        return pose
    return tuple(sorted(k.pose(pose, check_limits=True).items()))


def control(hand, pose="neutral"):
    """Closed cage and its control points, whose limit meets every target."""
    cage, _ = _glove_cage(hand)
    P, s = glove_points(hand, pose)
    return cage, solve_limits(cage, P, P), s


def crossed(s):
    """Vertices of patches where the finished skin of a solved shape passes through itself.

    A fold test sees one patch at a time. Two patches of one crease can meet
    without either folding, so this looks at the closed skin.
    """
    from .organic_fit import crossings, mesh
    cage, keep = _glove_cage(s.hand)
    P = _points(s)
    tri, ids, face = mesh(cage, solve_limits(cage, P, P))
    v = np.unique(cage.quads[np.unique(face[crossings(tri, ids).ravel()])])
    n, m = len(keep), cage.n - len(keep)    # outside first, then the wrist lip, inside last
    lip = s.layout.rows[0][(v[(v >= n) & (v < m)] - n) % LOOP]
    return np.unique(np.r_[keep[np.r_[v[v < n], v[v >= m] - m]], lip])


# The first solve works against conservative hulls, on the outside. A corner
# between samples or the inside of a concave web can still lose its air. Take
# the final constraints on the *finished inner surface* at live CAD points.
def _project(net, p, f, u, v):
    """Local orthogonal projection onto bicubics, seeded by a surface grid."""
    b = net[f]
    at = lambda a, c: np.einsum("ni,nj,nijk->nk", a, c, b)
    dot = lambda a, c: np.einsum("ij,ij->i", a, c)
    for _ in range(5):
        Bu, Du = _bernstein(u)
        Bv, Dv = _bernstein(v)
        r, U, V = p - at(Bu, Bv), at(Du, Bv), at(Bu, Dv)
        a, d, c = dot(U, U), dot(U, V), dot(V, V)
        h, k = dot(r, U), dot(r, V)
        det = np.maximum(a * c - d * d, 1e-16)
        u = np.clip(u + (c * h - d * k) / det, 0., 1.)
        v = np.clip(v + (a * k - d * h) / det, 0., 1.)
    Bu, Du = _bernstein(u)
    Bv, Dv = _bernstein(v)
    r = at(Bu, Bv) - p
    n = np.cross(at(Du, Bv), at(Bu, Dv))
    n /= np.maximum(np.linalg.norm(n, axis=1), 1e-10)[:, None]
    gap = np.sign(dot(r, n)) * np.linalg.norm(r, axis=1)
    return gap, n, u, v


def _weights(cage, f, u, v):
    """Local basis weights from one point back to its cage controls."""
    B = np.outer(_bernstein(u)[0], _bernstein(v)[0]).ravel()
    w = cage.bezier[16*f:16*(f + 1)].T @ B
    k = np.flatnonzero(w)
    return k, w[k]


def _clear_corners(s, points, m=8):
    cage, _ = _glove_cage(s.hand)
    a = _points(s)
    C = solve_limits(cage, a, a)
    # Interior quads have the same order as the exterior, with v reversed.
    half = (len(cage.quads) - (LIP_ROWS + 1) * LOOP) // 2
    b = (cage.bezier @ C).reshape(-1, 4, 4, 3)[half:2 * half, :, ::-1]
    B = _bernstein((np.arange(m) + .5) / m)[0]
    seed = np.einsum("ai,bj,fijk->fabk", B, B, b).reshape(-1, 3)
    r, k = cKDTree(seed).query(points, distance_upper_bound=1.65)
    near = np.isfinite(r)
    f, q = np.divmod(k[near], m*m)
    gap, n, u, v = _project(b, points[near], f, (q // m + .5) / m, (q % m + .5) / m)
    low = float(gap.min())
    if low >= CLEAR:
        return s, low
    # Project the worst constraint per patch first. Both surfaces move
    # together and the inside is re-fitted before the next pass.
    motion = np.zeros_like(s.control)
    hit = np.flatnonzero(gap < CLEAR)
    order = hit[np.argsort(gap[hit])]
    for j in order[np.sort(np.unique(f[order], return_index=True)[1])]:
        i, w = _weights(s.layout.cage, f[j], u[j], v[j])
        lack = CLEAR + .015 - gap[j] - (w @ motion[i]) @ n[j]
        if lack > 0.:
            motion[i] += (min(lack, .45) * w / (w @ w))[:, None] * n[j]
    return replace(s, control=s.control + motion), low


def _separate(s, m=9):
    """Give opposing fingers air by sharing the correction across both walls."""
    cage = s.layout.cage
    labels = np.repeat(_labels(s.layout)[cage.quads].max(1), m*m)
    net = (cage.bezier @ s.control).reshape(-1, 4, 4, 3)
    B, D = _bernstein((np.arange(m) + .5) / m)
    at = lambda b, d: np.einsum("ai,bj,fijk->fabk", b, d, net).reshape(-1, 3)
    dot = lambda a, b: np.einsum("ij,ij->i", a, b)
    P, N = at(B, B), np.cross(at(D, B), at(B, D))
    N /= np.maximum(np.linalg.norm(N, axis=1), 1e-12)[:, None]
    pairs = []
    for digit in range(len(DIGITS)):
        own = np.flatnonzero(labels == digit)
        other = np.flatnonzero((labels >= 0) & (labels != digit))
        r, k = cKDTree(P[other]).query(P[own], distance_upper_bound=.85)
        near = np.isfinite(r)
        a, b = own[near], other[k[near]]
        face = dot(N[a], N[b]) < -.8
        a, b = a[face], b[face]
        gap = .5 * dot(P[b] - P[a], N[a] - N[b])
        hit = gap < .10
        pairs.extend(zip(gap[hit], a[hit], b[hit]))
    if not pairs:
        return s

    def basis(index):
        f, q = divmod(index, m*m)
        return _weights(cage, f, (q // m + .5) / m, (q % m + .5) / m)

    motion = np.zeros_like(s.control)
    for gap, a, b in sorted(pairs):
        i, w = basis(a)
        j, t = basis(b)
        lack = .115 - gap + (w @ motion[i]) @ N[a] + (t @ motion[j]) @ N[b]
        if lack > 0.:
            d = lack / (w @ w + t @ t)
            motion[i] -= (d * w)[:, None] * N[a]
            motion[j] -= (d * t)[:, None] * N[b]
    return replace(s, control=s.control + motion)


def clear_hardware(s, points):
    """Recheck corners after each finger adjustment. Keep every wall at its design thickness."""
    trace = []
    for _ in range(12):
        s, gap = _clear_corners(s, points)
        trace.append(round(gap, 5))
        if gap >= CLEAR:
            apart = _separate(s)
            if apart is not s:
                s = apart
                continue
            # The inside of a flexed hinge can turn over between the coarse
            # samples. Ease just that patch, then check the hardware again.
            folded = np.unique(np.concatenate([creased(s, m) for m in (5, 7, 9)]))
            if not len(folded):
                break
            cage = s.layout.cage
            control = s.control.copy()
            laplace = cage.laplacian(cage.limit @ control)
            control[folded] -= .05 * (laplace @ control)[folded]
            s = replace(s, control=control)
    else:
        raise ValueError(f"could not clear hard parts, separate fingers and remove folds: {trace}")
    report = dict(s.report, corner_gaps_mm=trace, creased=len(folded), crossed=len(crossed(s)))
    return replace(s, report=report)


@lru_cache(maxsize=4)
def _skin(hand, key):
    cage, C, s = control(hand, key if isinstance(key, str) else dict(key))
    miss = s.report["envelope_shortfall_mm"]
    if miss > MAX_SHORTFALL:
        raise ValueError(f"skin did not clear the mechanism, {miss:.2f} mm short")
    if s.report.get("crossed"):
        raise ValueError("skin passes through itself")
    if s.report.get("creased"):
        raise ValueError("skin folds over its inner wall")
    if s.report.get("slipped"):
        raise ValueError("skin missed an obstacle between samples")
    body = solid(cage, C)
    if len(body.Shells()) != 1:
        raise ValueError("skin must be one closed shell")
    return body, s.report, cage, C, s


def skin(hand, pose="neutral") -> cq.Solid:
    """The glove as a valid NURBS solid in world mm."""
    return _skin(hand, _key(hand, pose))[0]


def _opening(hand, pose, gap, y=3., m=8, points=96):
    """Inside of the wrist opening as a closed wire at height y, `gap` smaller.

    Cut from the inner patches themselves, the flare to the thumb is not straight.
    """
    cage, C, _ = control(hand, pose)
    half = (len(cage.quads) - (LIP_ROWS + 1) * LOOP) // 2
    inner = np.r_[half:2 * half, len(cage.quads) - (len(LIP_RISE) - 1) * LOOP:len(cage.quads)]
    level, y = y, max(y, hand.hem + .5)     # straight below a hem that ends higher
    u = np.linspace(0, 1, m + 1)
    B = np.stack([(1 - u)**3, 3*u*(1 - u)**2, 3*u*u*(1 - u), u**3], 1)
    P = np.einsum("ai,bj,fijk->fabk", B, B, (cage.bezier @ C).reshape(-1, 4, 4, 3)[inner])
    a = np.concatenate([P[:, :-1].reshape(-1, 3), P[:, :, :-1].reshape(-1, 3)])
    b = np.concatenate([P[:, 1:].reshape(-1, 3), P[:, :, 1:].reshape(-1, 3)])
    k = (a[:, 1] - y) * (b[:, 1] - y) < 0
    w = ((y - a[:, 1]) / np.where(k, b[:, 1] - a[:, 1], 1.))[k][:, None]
    q = (a[k] * (1 - w) + b[k] * w)[:, [0, 2]]
    c = .5 * (q.min(0) + q.max(0))
    d = q - c
    turn, r = np.arctan2(d[:, 1], d[:, 0]), np.linalg.norm(d, axis=1)
    order = np.argsort(turn)
    even = np.linspace(-np.pi, np.pi, points, endpoint=False)
    r = np.interp(even, turn[order], r[order], period=2 * np.pi)
    ring = np.stack([np.cos(even), np.sin(even)], 1) * r[:, None]
    side = np.roll(ring, -1, 0) - np.roll(ring, 1, 0)       # square to the wall, not the centre
    ring -= gap * np.stack([side[:, 1], -side[:, 0]], 1) / np.linalg.norm(side, axis=1)[:, None]
    return cq.Wire.makePolygon([cq.Vector(c[0] + x, level, c[1] + z) for x, z in ring], close=True)


def cuff(hand, pose="neutral") -> cq.Shape:
    """Common tongue plus the ring that fills the skin's wrist opening."""
    k = hand.cuff()
    # The wrist tapers, so the ring is ruled between its two ends.
    plug = cq.Solid.makeLoft([_opening(hand, pose, BOND, y) for y in (.3, 1.6, 3.)], True)
    w, h, r = k.bore
    bore = (cq.Workplane("XZ", origin=(0, 4, 0)).rect(w, h).extrude(5)
            .edges("|Y").fillet(r).val())
    # Head and driver lanes for the two common screws, from the palm side.
    lanes = [cq.Solid.makeCylinder(k.lane, 20., (x, y, k.land - 20.)) for x, y in k.screws]
    body = plug.cut(bore, *lanes).fuse(k.tongue).clean()
    if len(body.Solids()) != 1:
        raise ValueError("the wrist ring does not reach the common tongue")
    return body.Solids()[0]


def _closed(hand, pose, depth, scale=1.):
    """Solid bounded by the skin at a share of its thickness, wrist capped."""
    s = fit(hand, _key(hand, pose))
    cage = s.layout.cage
    P = cage.limit @ s.control
    P = P + depth * (_inside(s) - P)
    return solid(cage, solve_limits(cage, P, P) * scale)


def inside(hand, pose="neutral", scale=1.) -> cq.Solid:
    """What fills the skin, extended past the wrist. The former for dipping."""
    return _closed(hand, pose, 1., scale)


def outside(hand, pose="neutral", scale=1.) -> cq.Solid:
    """The outer skin surface as a full solid, for cavities and envelopes."""
    return _closed(hand, pose, 0., scale)


def parts(hand: Hand, pose, supported, Part) -> list:
    """Skin, five natural nail plates, and wrist ring in posed world mm."""
    key = _key(hand, pose)
    if isinstance(key, str) and key not in supported:
        raise ValueError(f"organic skin has no verified drape for {pose!r}, supported: {supported}")
    body, report, cage, C, s = _skin(hand, key)
    nails = build_nails(hand, pose, cage, C, s, Part)
    return [
        Part("organic_skin", "palm", body,
             "White silicone dip on seamless knit liner, Shore 10A target", "cast", WHITE,
             "organic", {
                 "pose": key if isinstance(key, str) else "custom",
                 "deformable": True, "link_note": "Export frame only, spans every link",
                 "wall_mm": {"body": T_BODY, "joint": T_HINGE, "drive_ends": hand.side_wall,
                             "ring_to_little": hand.tight_wall, "pads": hand.pad, "tips": T_TIP},
                 "render": "silicone",
                 "finish": "Fine matte white shell, smooth pads. Nails are separate satin plates",
                 "envelope_shortfall_mm": round(report["envelope_shortfall_mm"], 3),
                 "uncertainty": "Uncast. Stretch to fit, tear life, joint torque and grip "
                                "are untested. Drape is geometric, not a stress analysis",
             }),
        Part("organic_cuff", "palm", cuff(hand, "neutral"), "TPU 95A", "print", "#E9E7E3", "organic", {
            "bond": f"None. Fit-up ring only, {BOND} nominal air to the skin. A bonded closed "
                    "ring cannot pass the palm or the arm",
            "fasteners": "Two common M2 palm screws", "interface": "palm.cuff_tongue",
        }),
        *nails,
    ]


def build(pose="neutral") -> list[Part]:
    """Baseline hand, per the module contract."""
    return parts(baseline(), pose, SUPPORTED_POSES, Part)
