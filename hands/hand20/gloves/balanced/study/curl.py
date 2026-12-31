"""Study: drape the A Seam knit in deeper grips than the released poses.

Nothing here feeds a build. The released `targets()` turns every ring about the
axle, which is right on the back of a finger. On the palm side of a sharp bend
those rings pass each other and the skin loops through the drive. Here the palm
side follows the crease instead: two straight lines joined by a small round.

The thumb web has the same fault for another reason. It carries more cloth than
a closing thumb needs, and the spare rolls into a curl. `taut()` pulls the webs
like a light knit under tension, held off by the real parts and looms.
"""
from __future__ import annotations

from contextlib import contextmanager
from dataclasses import replace

import numpy as np
import scipy.sparse as sp
from scipy.sparse.linalg import splu
from scipy.spatial import cKDTree

from handcad import balanced_shape as B

ROUND = 3.5         # mm, radius of the crease at full pad depth
DEEP = 9.7          # mm, axle to palm skin where the crease has its full round
REACH = 21.         # mm each side of an axle that share the change of length
FROM = 25.          # deg, hinges bent less than this keep the released targets
LOOSE = .1          # share of the released pull on the three thumb root rings


def _smooth(x):
    x = np.clip(x, 0., 1.)
    return x * x * (3 - 2 * x)


def crease(y, h, theta, sa, sb):
    """Point of a line at depth h under a bent bone, as (along, depth) in the
    frame of the parent bone. y runs from -sa to sb as if straight."""
    t = np.tan(theta / 2)
    rho = ROUND * np.clip(h / DEEP, 0., 1.)
    cut = (h + rho) * t                         # where the round starts, before the corner
    total = sa + sb - 2 * cut + rho * theta
    u = (y + sa) / (sa + sb) * total
    a, arc = sa - cut, rho * theta
    if u <= a:
        return np.array([u - sa, -h]), 0.
    if u <= a + arc:
        f = (u - a) / max(rho, 1e-9)
        return np.array([-cut + rho * np.sin(f), -h - rho + rho * np.cos(f)]), f
    v = u - a - arc
    p = np.array([-cut + rho * np.sin(theta), -h - rho + rho * np.cos(theta)])
    return p + v * np.array([np.cos(theta), -np.sin(theta)]), theta


def creased(rig, layout, p, T, W):
    """Move palm-side targets of sharply bent hinges onto their crease."""
    F, q = rig.sk.frames(p), rig.sk.pose(p)
    for d, digit in enumerate(B.FINGERS):
        names = rig.sk.JOINTS[4*d + 1:4*d + 4]
        L, bend = rig.sk.lengths(digit), B._bends(rig, digit, p)
        for r, (bone, s) in enumerate(B.stations(rig, digit)):
            if r == 0:
                continue
            # The nearest hinge past the MCP, and the signed way along from it.
            hinge, y = (bone, s) if bone and (bone == 2 or s < L[1] / 2) else (bone + 1, s - L[bone])
            theta = np.radians(q[names[hinge]])
            lo = min(REACH, L[hinge - 1] * (.5 if hinge == 2 else .62))
            hi = min(REACH, L[hinge] * (.5 if hinge == 1 else .55))
            if theta < np.radians(FROM) or not -lo < y < hi:
                continue
            x, z = B._outline(rig, digit, bone, s, bend)
            # Parent axes at this axle, X is the hinge axis itself.
            A, o = F[names[hinge - 1]][:3, :3], F[names[hinge]][:3, 3]
            for i, v in enumerate(layout.rings[digit][r]):
                w = np.clip(-z[i] / 4., 0., 1.)
                if w <= 0:
                    continue
                (a, b), _ = crease(y, -z[i], theta, lo, hi)
                w = _smooth(w)
                T[v] = T[v] * (1 - w) + w * (o + A @ (x[i], a, b))
    W = W.copy()
    for ring in layout.rings["thumb"][:3]:
        W[ring] *= LOOSE
    return T, W


@contextmanager
def study():
    """Use the creased targets inside this block only."""
    released = B.targets
    B.targets = lambda rig, layout, p: creased(rig, layout, p, *released(rig, layout, p))
    try:
        yield
    finally:
        B.targets = released


# --- Webs under tension ----------------------------------------------------------
PULL = 1.5          # tension against a bending stiffness of .1, shape only, not newtons
THUMB_WEB = 24., 38.    # mm from the thumb window: full tension, none
FINGER_WEB = 5., 13.    # mm from the palm side of each finger web
STEP = .6           # size of one relaxation step
HOLD = 80.          # weight of a contact
PRESS = .35         # mm a part may sink into the knit on a finger, where neighbours leave no more room


def hard_points(rig, p):
    """{digit or palm: posed points of parts and looms, direction out of their own bone}.
    All of them: fit() leaves out the flat sides of the links, which show at a crease."""
    D, F, out = rig.sk.delta(p), rig.sk.frames(p), {}
    with np.load(rig.contacts) as d:
        points = {k: d[k].astype(float) for k in d.files}
    for name, q in points.items():
        link, _, only = name.partition("@")
        if not len(q) or only not in ("", p):
            continue
        q = q @ D[link][:3, :3].T + D[link][:3, 3]
        axis, who = F[link][:3, 1], link.split("_")[0]
        r = (q - F[link][:3, 3]) @ (np.eye(3) - np.outer(axis, axis))
        r = 0 * r if who == "palm" else r / np.linalg.norm(r, axis=1)[:, None]
        out.setdefault(who, []).append((q, r))
    return {k: tuple(np.concatenate(x) for x in zip(*v)) for k, v in out.items()}


def web_zone(shape):
    """0..1 per cage vertex: how much of the tension it feels."""
    lay, C = shape.layout, shape.control
    lab = B._labels(lay)
    near = lambda q, c, r: 1 - _smooth((np.linalg.norm(q - c, axis=1) - r[0]) / (r[1] - r[0]))
    z = near(C, C[lay.hole].mean(0), THUMB_WEB) * np.isin(lab, (-1, 4))
    for r, ring in enumerate(lay.rings["thumb"]):
        z[ring] *= 1 - _smooth((r - 3) / 3.)
    M = lay.cage.limit @ C
    for a, b in lay.webs.values():
        ids = np.union1d(a, b)
        z = np.maximum(z, near(M, M[ids][M[ids][:, 2].argsort()[:4]].mean(0), FINGER_WEB) * (lab < 0))
    return z


def taut(rig, shape, p, steps=80):
    """Relax the webs in small steps. The cloth starts outside every part and
    contact is applied at each step, so it cannot be pulled through one."""
    lay, cage, start = shape.layout, shape.layout.cage, shape.control
    S, Su, Sv = cage.sampler(6)
    face = np.repeat(np.arange(len(cage.quads)), 36)
    quads, ts = np.asarray(cage.quads), S @ shape.thickness
    lab, z = B._labels(lay)[quads].max(1)[face], web_zone(shape)

    e = np.unique(np.sort(np.concatenate([quads[:, [k, (k + 1) % 4]] for k in range(4)]), 1), axis=0)
    n, one = np.arange(len(e)), np.ones(len(e))
    D = sp.csr_matrix((np.r_[one, -one], (np.r_[n, n], np.r_[e[:, 0], e[:, 1]])), (len(e), len(start)))
    L = cage.laplacian(start)
    keep = .1 * (L @ L).T @ (L @ L) + sp.diags(4 * (1 - z)**2)      # own curvature, and all that is outside
    K = keep + PULL * D.T @ sp.diags(z[e].min(1)) @ D + sp.identity(len(start)) / STEP

    free, web = (S @ start)[:, 1] > rig.hem, z[quads[face]].max(1) > .02
    zone, skin = np.flatnonzero(web & free), np.flatnonzero((web | (lab >= 0)) & free)
    sink = np.where(web, -B.CLEAR_SIDE, PRESS)
    masks, trees = B.sheets(lay), []
    for who, (q, r) in hard_points(rig, p).items():
        ids = np.intersect1d(np.flatnonzero(masks[who][face]), skin)
        trees.append((ids[lab[ids] < 0] if who == "palm" else ids, cKDTree(q), q, r, who == "palm"))
    beside = {-1: lambda j: not j.endswith(("thumb_mcp", "_ip", "_pip", "_dip")),
              4: lambda j: j == "palm" or j.startswith("thumb")}

    C, moved = start.copy(), 0.
    for _ in range(steps):
        P, N = S @ C, np.cross(Su @ C, Sv @ C)
        N /= np.maximum(np.linalg.norm(N, axis=1)[:, None], 1e-9)
        need = np.full(len(P), -9.)
        for own in range(-1, 5):
            i = zone[lab[zone] == own]
            if len(i):
                d, g, lat = B.distance(rig, P[i], p, beside.get(own))
                along = np.einsum("ij,ij->i", g, N[i])
                miss = ts[i] + np.where(lat, B.CLEAR_SIDE, rig.clear) - d
                need[i] = np.where(along > .3, miss / np.maximum(along, .6), -9.)
        for ids, tree, q, r, palm in trees:
            if not len(ids):
                continue
            d, j = tree.query(P[ids], k=24, distance_upper_bound=2.5)
            ok = np.isfinite(d)
            j = np.where(ok, j, 0)
            to = q[j] - P[ids][:, None]
            h = np.einsum("ikj,ij->ik", to, N[ids])
            ok &= np.linalg.norm(to - h[..., None] * N[ids][:, None], axis=2) < .6
            ok &= (h > -2.) & (h < .8)          # further out it belongs to another layer
            if not palm:                        # as in fit(): a part pushes skin that faces away from its bone
                ok &= np.einsum("ikj,ij->ik", r[j], N[ids]) > .35
            need[ids] = np.maximum(need[ids], np.where(ok, h, -9.).max(1) + ts[ids] - sink[ids])
        on = np.flatnonzero(need > -.08)
        A, goal = S[on], P[on] + np.clip(need[on], 0., .5)[:, None] * N[on]
        new = splu((K + HOLD * A.T @ A).tocsc()).solve(keep @ start + C / STEP + HOLD * A.T @ goal)
        moved, C = float(np.abs(new - C).max()), new
    return replace(shape, control=C, report={**shape.report, "web_need_mm": float(need.max()), "web_moved_mm": moved})


def fit_curl(rig, p):
    """The released fit on creased targets, then taut webs. The released rod
    that fills the thumb web is left out, the cloth creased over its edge."""
    rig = replace(rig, web_fill=())
    with study():
        shape = B.fit.__wrapped__(rig, p)       # past the cache that builds share
    return taut(rig, shape, p)
