"""How each piece leaves the cast skin, in lengths only. No force, friction, suction or tear is predicted.

A loop that does not stretch can pass a rigid piece if the shadow of that piece along the pull has a hull no longer than the
loop. That is the test used here, so a girth below the lip's own length asks for bending, not stretch.
"""
from __future__ import annotations
import fcl
import numpy as np
import trimesh
from scipy.spatial import ConvexHull
from . import cavity as V, parts as T

AXES = {'index': (0., 1.), 'middle': (.0175, 1.), 'ring': (.05, 1.), 'little': (.05, 1.), 'thumb': (-.6428, .7660)}


def lip_length(scale=V.SHRINK): return T.GIRTHS[0] * scale
def hull_girth(q): return float(ConvexHull(q).area)


def shadow(v, d):
    """Hull girth of a piece seen along d."""
    d = np.asarray(d, float) / np.linalg.norm(d); a = np.cross(d, [0, 0, 1.] if abs(d[2]) < .9 else [1., 0, 0]); a /= np.linalg.norm(a); return hull_girth(np.c_[v @ a, v @ np.cross(d, a)])


def least_shadow(v, start):
    """Least girth over straight pulls within 24 degrees of the piece's own axis."""
    d = np.asarray(start, float) / np.linalg.norm(start); a = np.cross(d, [0, 0, 1.]); a /= np.linalg.norm(a); b = np.cross(d, a); v = v[ConvexHull(v).vertices]
    k = np.tan(np.radians(np.arange(-24, 25, 3))); return min((shadow(v, d + p * a + q * b), round(float(np.degrees(np.arctan(np.hypot(p, q)))))) for p in k for q in k)


def cut(tri, n, s):
    """Points where triangles cross the plane n.p = s."""
    h = tri @ n - s; out = []
    for i, j in ((0, 1), (1, 2), (2, 0)):
        k = h[:, i] * h[:, j] < 0; w = (h[k, i] / (h[k, i] - h[k, j]))[:, None]; out.append(tri[k, i] * (1 - w) + tri[k, j] * w)
    return np.concatenate(out)


def one_piece(tri, step=2., tilts=range(-60, 61, 5)):
    """The same shape as one rigid piece: least peak girth of a taut loop that starts round the wrist and tilts freely about Z
    until it is off the fingers and the thumb. `tri` is the closed inside with its wrist extension. Only tilts about Z are tried, so another path could be a little shorter."""
    A = np.radians(list(tilts)); N = np.c_[-np.sin(A), np.cos(A), 0 * A]; S = np.arange(-30., 204., step); G = np.full((len(A), len(S)), np.inf)
    for i, n in enumerate(N):
        lo, hi = (tri @ n).min(), (tri @ n).max(); e = np.array([n[1], -n[0], 0])
        for j, s in enumerate(S):
            p = cut(tri, n, s) if lo < s < hi else tri[:0, 0]
            if s >= hi: G[i, j] = 0.
            elif len(p) > 3 and p[:, 1].min() > V.END + 1.: G[i, j] = hull_girth(np.c_[p @ e, p[:, 2]])     # a loop may not slip off the cut end of the wrist
    import heapq                    # least worst path over (tilt, height), 8 neighbours
    i0, j0 = int(np.argmin(abs(A))), int(np.argmin(abs(S))); best = np.full(G.shape, np.inf); best[i0, j0] = G[i0, j0]; Q = [(G[i0, j0], i0, j0)]
    while Q:
        g, i, j = heapq.heappop(Q)
        if G[i, j] == 0: return dict(least_peak_girth_mm=round(float(g), 1), square_to_hand_mm=round(float(G[i0][np.isfinite(G[i0])].max()), 1), tilt_step_deg=5, height_step_mm=step)
        for a in (-1, 0, 1):
            for b in (-1, 0, 1):
                u, v = i + a, j + b
                if 0 <= u < len(A) and 0 <= v < len(S) and max(g, G[u, v]) < best[u, v]: best[u, v] = max(g, G[u, v]); heapq.heappush(Q, (best[u, v], u, v))
    raise ValueError('no path')


def own_skin(m, axis):
    """Largest stretch of a finger's own skin while its block slides out straight: what still has to pass over what is there."""
    d = np.array([*axis, 0.]); d /= np.linalg.norm(d); t = m.triangles; h = m.vertices @ d; s = np.arange(h.min() + 3., h.max() - .5, 1.); g = []
    for h in s: p = cut(t, d, h); g.append(hull_girth(np.c_[p @ np.array([d[1], -d[0], 0]), p[:, 2]]))
    g = np.array(g); ahead = np.maximum.accumulate(g[::-1])[::-1]; i = int(np.argmax(ahead / g)); return dict(percent=round(100 * float(ahead[i] / g[i] - 1), 1), at_mm=round(float(s[i]), 1))


def _obj(m): b = fcl.BVHModel(); b.beginModel(len(m.vertices), len(m.faces)); b.addSubModel(np.asarray(m.vertices, float), np.asarray(m.faces, np.int64)); b.endModel(); return fcl.CollisionObject(b)


def path(mover, rest, moves, step=1.):
    """Carry a piece along straight moves past the pieces still in place. True overlap depth is the measure, because the
    clamped joints start in contact."""
    a = _obj(mover); R = {n: _obj(m) for n, m in rest.items()}; at = np.zeros(3); worst = (0., None, None); nearest = np.inf
    for mv in moves:
        mv = np.asarray(mv, float); n = max(1, int(np.ceil(np.linalg.norm(mv) / step)))
        for k in range(1, n + 1):
            p = at + mv * k / n; a.setTranslation(p)
            for name, o in R.items():
                r = fcl.CollisionResult()
                if fcl.collide(a, o, fcl.CollisionRequest(num_max_contacts=200, enable_contact=True), r): worst = max(worst, (max(abs(c.penetration_depth) for c in r.contacts), name, p.round(1).tolist()), key=lambda w: w[0])
                elif np.linalg.norm(p) > 4: nearest = min(nearest, fcl.distance(a, o, fcl.DistanceRequest(), fcl.DistanceResult()))
        at = at + mv
    return dict(overlap_mm=round(worst[0], 3), against=worst[1], at=worst[2], least_after_4mm=round(float(nearest), 2))


# In this order. The foot and the two keys are off, all five joint screws are out.
ORDER = [('core', [(0, -150, 0)]),
         ('side_thumb', [(3, -3, 0), (17, 0, 0), (0, -150, 0)]),
         ('side_little', [(-3, -3, 0), (-9, 0, 0), (0, -150, 0)]),
         ('thumb', [(.6428 * 70, -.7660 * 70, 0)]),
         # Each finger block widens a little toward the tip, so it leaves along the border it shares with the next one.
         *[(n, [(-k * 60, -60, 0)]) for n, k in (('index', .011), ('middle', .030), ('ring', .058), ('little', .05))]]


def paths(M):
    left = dict(M); out = {}
    for n, moves in ORDER: m = left.pop(n); out[n] = path(m, left, moves) if left else dict(overlap_mm=0.)
    return out


def girths(M):
    """Each piece's own need at the lip. `stretch_percent` 0 means the lip only has to change shape."""
    L = lip_length(); out = {}
    for n, m in M.items():
        g, tilt = least_shadow(m.vertices, (*AXES.get(n, (0., 1.)), 0.)); out[n] = dict(girth_mm=round(g, 1), pull_tilt_deg=tilt, lip_stretch_percent=round(max(0., 100 * (g / L - 1)), 1))
        if n in AXES: out[n]['own_skin_stretch'] = own_skin(m, AXES[n])
    return out
