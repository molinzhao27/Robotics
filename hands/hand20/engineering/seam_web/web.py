"""Research: a Seam thumb web that follows the thumb past 27 degrees of opposition without folding through itself.

The accepted solver places every pose from scratch. Deep in opposition its targets start out crossed, and each wall of the web ignores
the parts behind the other wall, so nothing can undo the crossing. This one starts from the accepted skin at 20 degrees, turns the
finished thumb as one rigid piece and lets only the patch of knit round the thumb root follow, a few degrees at a time:

* palm and thumb count as one body with narrow slots filled, so skin in a closing gap is led out at its open side,
* the knit resists stretch but may gather, and facing walls keep apart,
* fingers, fingertips and the thumb beyond its MCP motor keep the accepted shape, turned but not changed.

Up to 27 degrees the accepted skin is returned as it is, which covers neutral, open, rest and hero.
"""
from __future__ import annotations
import numpy as np
import scipy.sparse as sp
from scipy import ndimage as nd
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
from handcad import balanced_shape as S
from .parts import PALM, near

LIMIT, START, STEP = 27., 20., 2.5       # degrees: accepted solver up to here, first shape of the swing, largest step
FINE, FIRST, FAR = 4, 7, 8               # samples per face edge, first rigid thumb ring, width of the moving patch in cage edges
AIR, SPARE, GAP = .15, .25, .80          # mm from a part to the inner wall, extra while moving, between facing outer walls
FILL = (1., 3., 55.)                     # slot radius filled at START and after 55 degrees more
SHAPE, FAIR, PULL = .2, .3, .05          # keep the last shape, smooth it, draw it taut
KNIT, GATHER = .5, .45                   # stretch stiffness, shortest edge it may gather to
STAY = 2.                                # hold the back of the hand


class Body:
    """Signed distance to points, hollows and slots narrower than 2 r filled."""
    def __init__(self, points, r, h):
        self.h, self.o = h, points.min(0) - 12; occ = np.zeros(np.ceil((points.max(0) + 12 - self.o) / h).astype(int) + 1, bool); occ[tuple(np.round((points - self.o) / h).astype(int).T)] = True
        grown = nd.binary_fill_holes(nd.distance_transform_edt(~occ) * h < r); full = nd.binary_fill_holes((nd.distance_transform_edt(grown) * h > r) | occ)
        self.d = nd.gaussian_filter(np.where(full, .5 - nd.distance_transform_edt(full), nd.distance_transform_edt(~full) - .5).astype(np.float32) * h, .7)

    def __call__(self, P):
        x = ((P - self.o) / self.h).T; f = lambda y: nd.map_coordinates(self.d, y, order=1, mode='nearest'); past = np.linalg.norm(np.maximum(0, np.maximum(-x, x - np.array(self.d.shape)[:, None] + 1)), axis=0) * self.h
        g = np.stack([f(x + e[:, None]) - f(x - e[:, None]) for e in np.eye(3) * .6], 1); return f(x) + past, g / np.maximum(np.linalg.norm(g, axis=1), 1e-6)[:, None]


def graph(lay):
    q = np.asarray(lay.cage.quads); e = np.concatenate([q[:, [k, (k + 1) % 4]] for k in range(4)]); A = sp.csr_matrix((np.ones(2 * len(e)), (np.r_[e[:, 0], e[:, 1]], np.r_[e[:, 1], e[:, 0]])), (lay.count,) * 2); A.data[:] = 1; return A


def patch(lay, A):
    """Masks of the vertices that move with the web and of those that turn with the thumb, and hops from the web."""
    turn, web, fixed = (np.zeros(lay.count, bool) for _ in range(3))
    for r in lay.rings['thumb'][FIRST:]: turn[r] = True
    turn[lay.caps['thumb'].ravel()] = True; web[lay.hole] = True
    for r in lay.rings['thumb'][1:]: web[r] = True
    hop = np.full(lay.count, 99); hop[web] = 0; seen = web.copy()
    for i in range(1, 12): new = (A @ seen.astype(float) > 0) & ~seen; hop[new] = i; seen |= new
    for ids in (*lay.stub, lay.end.ravel(), lay.rows[0], lay.rows[-1], *(r for g in S.FINGERS for r in lay.rings[g])): fixed[ids] = True
    return (hop <= FAR) & ~fixed & ~turn, turn, hop


def turning(rig, q, a, b):
    """Rigid motion of the whole thumb from opposition a to b."""
    f = lambda t: rig.sk.frames(dict(q, thumb_opposition=t))['thumb_cmc']; return f(b) @ np.linalg.inv(f(a))


def _turned(C, M, share):
    """Each point turned by its share of M about the axis of M."""
    c = np.linalg.pinv(np.eye(3) - M[:3, :3], rcond=1e-6) @ M[:3, 3]; return Rotation.from_rotvec(np.outer(share, Rotation.from_matrix(M[:3, :3]).as_rotvec())).apply(C - c) + c


def fit(rig, pose, hard, watch=None):
    """Skin for a pose. `hard` is parts.hard(cache, pose). `watch(angle, control)` sees every step."""
    q = rig.sk.pose(pose); end = q['thumb_opposition']; key = pose if isinstance(pose, str) else tuple(sorted(pose.items()))
    if end <= LIMIT: return S.fit(rig, key)
    lay = S.layout(rig); cage, C = lay.cage, S.fit(rig, tuple(sorted(dict(q, thumb_opposition=START).items()))).control.copy(); wall, slack = S.thickness(rig, lay), S.fit(rig, 'neutral').control
    A = graph(lay); moves, turn, hop = patch(lay, A); u = np.flatnonzero(moves); deg = np.asarray(A.sum(1)).ravel(); G = (sp.diags(deg) - A).tocsr(); L = (sp.diags(1 / deg) @ G).tocsr()
    share = turn.astype(float); share[u] = np.linalg.solve(G[u][:, u].toarray(), -(G[u] @ share)); share = np.clip(share, 0, 1); going = share > 0
    B = L[np.flatnonzero(np.asarray(abs(L[:, u]).sum(1)).ravel() > 0)]; Bu = B[:, u].toarray(); H, E = Bu.T @ Bu, G[u][:, u].toarray()
    at, du, dv = cage.sampler(FINE); touch = np.unique(at[:, u].nonzero()[0]); X, Xu, Xv = at[touch], du[touch], dv[touch]; Xd = X[:, u].toarray(); need_wall = (at @ wall)[touch] + AIR
    # Facing walls: every palm and thumb sample, only those on the patch give way.
    side = np.full(lay.count, False); ids = np.concatenate([*lay.rows, lay.hole, *lay.rings['thumb']]); side[ids[ids < lay.count]] = True
    f = np.flatnonzero(side[np.asarray(cage.quads)].all(1)); f = (f[:, None] * FINE**2 + np.arange(FINE**2)).ravel(); Y, Yu, Yv = at[f], du[f], dv[f]; mine = np.full(at.shape[0], -1); mine[touch] = np.arange(len(touch)); mine = mine[f]
    ed = np.array(list({tuple(sorted(e)) for e in cage.edge})); ed = ed[moves[ed].any(1)]; n = np.arange(len(ed)); V = sp.csr_matrix((np.r_[n * 0 + 1., n * 0 - 1.], (np.r_[n, n], ed.T.ravel())), (len(ed), lay.count))
    Vu, long = V[:, u].toarray(), np.maximum(np.linalg.norm(V @ slack, axis=1), .6); stiff = (4 / long)**2; VV = Vu.T @ (stiff[:, None] * Vu)
    back = np.zeros(lay.count, bool); back[lay.dorsal[lay.dorsal < lay.count]] = True; hold = (STAY * (.05 * np.clip((hop - 3) / 5, 0, 1)**2 + 4 * back * np.clip(hop - 1, 0, 3) / 3))[u]; first = C[u]
    palm = near(np.concatenate([p for l, p in hard.values() if l in PALM])); M = np.linalg.inv(turning(rig, q, START, end)); thumb = np.concatenate([p for l, p in hard.values() if l.startswith('thumb')]) @ M[:3, :3].T + M[:3, 3]
    steps = int(np.ceil((end - START) / STEP)); angle = np.linspace(START, end, steps + 1)
    for i in range(1, steps + 1):
        C = np.where(going[:, None], _turned(C, turning(rig, q, angle[i - 1], angle[i]), share), C); last = B @ C; s = np.clip((angle[i] - START) / 12, 0, 1); M = turning(rig, q, START, angle[i])
        points = np.concatenate([palm, near(thumb @ M[:3, :3].T + M[:3, 3])]); body = Body(points, FILL[0] + (FILL[1] - FILL[0]) * np.clip((angle[i] - START) / FILL[2], 0, 1), 1. if i == steps else 1.3); tree = cKDTree(points) if i == steps else None
        for it in range(32 if i == steps else 8):
            P = X @ C; d, g = body(P); need = np.clip(need_wall + SPARE - d, 0, 1); push = 3.75
            if i == steps and it >= 8:                                   # settle on the parts themselves
                t, j = tree.query(P); more = np.clip(need_wall + .05 - t, 0, 1); m = (more > need) & (t > .15); g = np.where(m[:, None], (P - points[j]) / np.maximum(t, 1e-6)[:, None], g); need = np.where(m, more, need); push = 15.
            x = np.flatnonzero(need > 0); W = Y @ C; N = np.cross(Yu @ C, Yv @ C); N /= np.linalg.norm(N, axis=1)[:, None]
            t, j = cKDTree(W).query(W, k=24, distance_upper_bound=3.); ok = np.isfinite(t); j = np.where(ok, j, 0); v = W[j] - W[:, None]; ahead = np.einsum('ij,ikj->ik', N, v)
            ok &= (np.einsum('ij,ikj->ik', N, N[j]) < -.3) & (np.linalg.norm(v - ahead[..., None] * N[:, None], axis=2) < 1); room = np.where(ok, ahead, 9.).min(1); y = np.flatnonzero((room < GAP) & (mine >= 0)); away = W[y] - np.clip(.6 * (GAP - room[y]), 0, .6)[:, None] * N[y]
            rest = C.copy(); rest[u] = 0; Q, R = Xd[x], Xd[mine[y]]; v = V @ C; l = np.maximum(np.linalg.norm(v, axis=1), 1e-6); v *= (np.clip(l, GATHER * long, long) / l)[:, None]
            K = SHAPE * H + s * (FAIR * H + PULL * E + KNIT * VV) + push * Q.T @ Q + 12.5 * R.T @ R + np.diag(hold)
            r = SHAPE * Bu.T @ (last - B @ rest) - s * (FAIR * Bu.T @ (B @ rest) + PULL * (G[u] @ rest)) + s * KNIT * Vu.T @ (stiff[:, None] * (v - V @ rest)) + push * Q.T @ (P[x] + need[x, None] * g[x] - X[x] @ rest) + 12.5 * R.T @ (away - Y[y] @ rest) + hold[:, None] * first
            C[u] = np.linalg.solve(K, r)
        if watch: watch(float(angle[i]), C.copy())
    return S.Shape(lay, C, wall, {'pose': pose if isinstance(pose, str) else 'custom', 'web': 'swing'})
