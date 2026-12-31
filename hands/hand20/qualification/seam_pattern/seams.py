"""Where the seams run on the hand, and the exact cut along them.

Two height functions say which panel a point of the skin belongs to. Above both
is BACK, below both is PALM. Between them, on the sides of two fingers that face
each other, are two strips (fourchettes), one per finger, joined by a short seam
along the valley of the web. A shorter pair, the quirk, fills the thumb web.
Everywhere else the two functions are one, and BACK
meets PALM in a single seam:

    index tip, down its thumb side, through the thumb web, up the thumb, under
    the thumb nail, down the outer side of the thumb, to the hem

and on the other side from the little fingertip to the hem. At every tip the
seam crosses under the free edge of the nail, above the
grip dots.
"""
from __future__ import annotations

import numpy as np
import trimesh
from scipy.interpolate import PchipInterpolator, RBFInterpolator
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components

from slim import profile

from .surface import END, FINGERS

LIP = {'thumb': 2.4, 'index': 3.3, 'middle': 3.3, 'ring': 3.3, 'little': 2.6}
# Seam level at the tips, in the end bone's frame. It runs midway between the underside of the nail
# (4.3 on the thumb, 4.9 to 5.1 on the fingers) and the top grip dots (2.9, and 1.8 to 2.0; little -0.1).
# The thumb is lower: at 3.0 the palm side of its seam came out 4 % too long. New nails or dots need these set again.
SIDE, WEB = 8.2, 8.               # fourchette half height on the finger sides and over the web
TAPER = (7.6, 21.6)             # it narrows to a point between these stations past the last joint, 6 to 8 mm short of the tip.
                                # On longer tips move both by the same length: ended early, the flat fingers come out so wide that they overlap
TWIST = (-6., 44.)              # the thumb seam turns from the hand's plane to the nail's over this length
PAIRS = {'FOURCHETTE_IM': ('index', 'middle'), 'FOURCHETTE_MR': ('middle', 'ring'), 'FOURCHETTE_RL': ('ring', 'little'), 'QUIRK': ('thumb', 'index')}
SIDES = tuple(f'FOURCHETTE_{d.upper()}_{s}' for a, b in PAIRS.values() for d, s in ((a, 'OUTER'), (b, 'INNER')))
PANELS = ('BACK', 'PALM', *SIDES)      # OUTER is the side toward the little finger, INNER toward the index
QUIRK, REACH = 9.5, (6., 34.)     # half height of the thumb web strips, and where they narrow to a point, from the web
ASIDE = ((-8., 0.), (2., .4), (12., 1.8), (22., 5.2), (32.5, 11.), (38.5, 10.2), (48., 6.4), (57., 6.6), (64.5, 6.2), (70.5, 2.4), (77., 0.))
# (height Y, mm toward the back of the hand, to first order: where the skin curves the line moves less, 7 mm at most): the seam and slit on the outer side of the thumb root stand aside from the loose
# wires, which run under the PALM side of the middle line there. The lap and the flap of BACK then lie over empty room.
SNAP = .15                      # a cut this close to a vertex, as part of the edge, moves the vertex


def _ease(x, a, b):
    t = np.clip((x - a) / (b - a), 0., 1.)
    return t * t * (3 - 2 * t)


def _level():
    """Height of the single seam round the palm, wrist and thumb root, over world X, Y."""
    F = profile.frames('neutral')
    i, t, w, li = (F[k][:3, 3] for k in ('index_mcp', 'thumb_mcp', 'thumb_cmc', 'little_mcp'))
    at = [(-34., -23., 0.), (-34., 3., 0.), (34., -23., 0.), (34., 3., 0.), (0., -23., 0.),
          (w[0] - 4., w[1] - 12., w[2] * .75), (t[0] - 8., t[1] - 8., t[2]), (t[0], t[1], t[2]),
          (-50., 66., -8.), (-46., 80., -2.), (i[0] - 11., i[1], i[2]), (i[0] - 11., i[1] + 25., i[2]),
          (49., 42., -1.5), (li[0] + 11., li[1], li[2]), (li[0] + 11., li[1] + 20., li[2])]
    at = np.array(at)
    return RBFInterpolator(at[:, :2], at[:, 2], kernel='thin_plate_spline', smoothing=1.)


def _axes(p, F):
    """Finger-local coordinates of each point, for the four fingers."""
    return {d: (p - F[f'{d}_mcp'][:3, 3]) @ F[f'{d}_mcp'][:3, :3] for d in FINGERS}


def crests(skin, frames=None) -> tuple[list[float], np.ndarray]:
    """World Y of the three finger webs, and the finger each vertex above them belongs to (-1 none)."""
    F = frames or profile.frames('neutral')
    V, E = np.asarray(skin.vertices), skin.edges_unique
    tips = []
    for d in FINGERS:
        T = F[END[d]]
        tips.append(int(np.linalg.norm(V - (T[:3, 3] + T[:3, 1] * profile.lengths(d)[2]), axis=1).argmin()))

    def parts(level):
        up = V[:, 1] > level
        e = E[up[E].all(1)]
        return connected_components(coo_matrix((np.ones(len(e)), e.T), (len(V),) * 2), directed=False)[1]
    out = []
    for i in range(3):
        lo, hi = 80., min(V[tips[i], 1], V[tips[i + 1], 1])
        while hi - lo > .05:
            m = (lo + hi) / 2
            g = parts(m)
            lo, hi = (m, hi) if g[tips[i]] == g[tips[i + 1]] else (lo, m)
        out.append(hi)
    who = np.full(len(V), -1)
    for i, t in enumerate(tips):
        level = max(out[max(i - 1, 0):i + 1])
        g = parts(level)
        who[(g == g[t]) & (V[:, 1] > level)] = i
    return out, who


def _height(p, who, F):
    """Height of each point over the single seam round the palm, wrist and thumb."""
    f = p[:, 2] - _level()(p[:, :2])
    # Thumb. The plane through its axis turns until it is parallel to the nail.
    T = F['thumb_mcp']
    q = (p - T[:3, 3]) @ T[:3, :3]
    near = (np.hypot(q[:, 0], q[:, 2]) < 19.) & (q[:, 1] > TWIST[0]) & (who < 0)
    w = _ease(q[near, 1], *TWIST)
    up = T[2, :3]                                            # hand's dorsal direction in the thumb frame
    a0 = np.arctan2(up[2], up[0])
    a = a0 + w * (np.pi / 2 - a0)
    turned = q[near, 0] * np.cos(a) + q[near, 2] * np.sin(a) - w * LIP['thumb']
    blend = _ease(q[near, 1], TWIST[0], TWIST[0] + 10.)
    f[near] = blend * turned + (1 - blend) * f[near]
    return f


def fields(skin, frames=None) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    """Signed height over the upper and lower seam, which pair of fingers faces the point (-1 none),
    and the side of that pair's web seam (+ toward the little finger)."""
    F = frames or profile.frames('neutral')
    p = np.asarray(skin.vertices, float)
    web, who = crests(skin, F)
    f = _height(p, who, F)
    T = F['thumb_mcp']
    # Thumb web. One seam through this deep saddle cannot lie flat, so a pair of short strips fills it.
    out, over = T[:3, 1] + [0., 1., 0.], np.array([0., 1., 0.]) - T[:3, 1]
    out, over = out / np.linalg.norm(out), over / np.linalg.norm(over)
    v = np.flatnonzero((np.abs(f) < 1.) & (who < 0) & (p[:, 0] > T[0, 3] - 4.) & (p[:, 0] < F['index_mcp'][0, 3] - 5.) & (p[:, 1] > T[1, 3] - 14.))
    crotch = p[v[(p[v] @ out).argmin()]]
    # Toward the back by so many mm of skin: the height gained per mm along the skin is the slope of the height, without its part across the skin.
    o = np.flatnonzero((p[:, 1] > ASIDE[0][0]) & (p[:, 1] < ASIDE[-1][0]) & (p[:, 0] < -20.))
    on = np.maximum(_ease(-(p[o] - T[:3, 3]) @ T[:3, 0], -3., 2.), 1 - _ease(p[o, 1], 30., 42.))       # not in the thumb web
    g = np.stack([_height(p[o] + e, who[o], F) - _height(p[o] - e, who[o], F) for e in np.eye(3) * .05], 1) / .1
    n = np.asarray(skin.vertex_normals)[o]
    f[o] -= on * PchipInterpolator(*np.array(ASIDE).T)(p[o, 1]) * np.linalg.norm(g - (g * n).sum(1)[:, None] * n, axis=1)
    hi, lo, pair = f.copy(), f.copy(), np.full(len(p), -1)
    away = p - crotch
    dist = np.linalg.norm(away, axis=1)
    quirk = (dist < REACH[1] + 12.) & (away @ out > -14.) & (p[:, 0] < F['index_mcp'][0, 3]) & ((p - T[:3, 3]) @ T[:3, 0] > 0)      # not on the outer side
    h = QUIRK * (1 - _ease(np.linalg.norm(away - np.outer(away[:, 2], [0, 0, 1.]), axis=1), *REACH))
    hi[quirk], lo[quirk], pair[quirk] = (f - h)[quirk], (f + h)[quirk], 3
    loc = _axes(p, F)
    x = np.stack([loc[d][:, 0] for d in FINGERS])
    y = np.stack([loc[d][:, 1] for d in FINGERS])
    z = np.stack([loc[d][:, 2] for d in FINGERS])
    who = np.where(who >= 0, who, np.abs(x).argmin(0))
    n = np.arange(len(p))
    xi, yi, zi = x[who, n], y[who, n], z[who, n]
    past = np.array([F[END[d]][:3, 3] @ F[f'{d}_mcp'][:3, 1] - F[f'{d}_mcp'][:3, 3] @ F[f'{d}_mcp'][:3, 1] for d in FINGERS])
    end = yi - past[who]
    lip = np.array([LIP[d] for d in FINGERS])[who]
    other = np.where(xi > 0, who, who - 1)
    faces = (other >= 0) & (other < 3)
    # Both fingers must agree at the web, so the level runs straight across from axis to axis there.
    k = np.clip(other, 0, 2)
    t = np.clip(x[k, n] / np.maximum(x[k, n] - x[k + 1, n], 1e-6), 0, 1)
    across = (1 - t) * z[k, n] + t * z[k + 1, n]
    above = p[:, 1] - np.array(web)[k]
    zs = across + _ease(above, 1., 12.) * (zi - across)
    half, drop = (WEB + (SIDE - WEB) * _ease(above, 2., 20.)) * (1 - _ease(end, *TAPER)), lip * _ease(end, *TAPER)
    band = faces & (above > -12.)
    hi[band], lo[band], pair[band] = (zs - drop - half)[band], (zs - drop + half)[band], other[band]
    # Outer sides of the index and little finger: one seam that climbs to the lip.
    side = ~faces & ~quirk & (yi > 4.) & (np.abs(xi) < 16.) & (p[:, 0] > F['index_mcp'][0, 3] - 16.)
    root = _ease(yi, 4., 18.)
    one = root * (zi - lip * _ease(end, -30., 2.)) + (1 - root) * f
    hi[side], lo[side] = one[side], one[side]
    mid = np.where(faces, np.where(who > other, 1., -1.), 1.)
    low = faces & (above < 12.)
    face_up = np.asarray(skin.vertex_normals)[:, 1]
    for j in range(3):                                       # the valley of each web is where the skin faces the fingertips
        on = low & (k == j)
        v = on & (np.abs(p[:, 2] - zs) < SIDE + 1) & (above < 2.) & (face_up > .5) & (np.abs(x[j] + x[j + 1]) < 14.)
        w = np.clip(face_up[v] - .5, 0, None) ** 2
        line = np.polyfit(p[v, 2], p[v, 0], 1, w=np.sqrt(w))
        mid[on] = p[on, 0] - np.polyval(line, p[on, 2])
    N = np.asarray(skin.vertex_normals)
    v = quirk & (np.abs(f) < QUIRK + 1.) & (np.abs(away @ over) < 9.) & (N @ out > .5) & (away @ out < 6.)
    line = np.polyfit(p[v, 2], (away @ over)[v], 1, w=N[v] @ out - .5)
    mid[quirk] = (away @ over - np.polyval(line, p[:, 2]))[quirk]
    return hi, lo, pair, mid


def _split(V, F, f, extra):
    """Cut every triangle along f = 0. Vertices close to the cut are moved onto it."""
    V, f = V.copy(), f.copy()
    E = np.sort(F[:, [0, 1, 1, 2, 2, 0]].reshape(-1, 2), axis=1)
    E = np.unique(E, axis=0)
    a, b = E.T
    c = f[a] * f[b] < 0
    a, b = a[c], b[c]
    t = f[a] / (f[a] - f[b])
    for v, w, s in ((a, b, t), (b, a, 1 - t)):
        k = np.flatnonzero(s < SNAP)
        k = k[np.argsort(-s[k])]
        V[v[k]] += s[k, None] * (V[w[k]] - V[v[k]])
        f[v[k]] = 0.
    c = f[a] * f[b] < 0
    a, b = a[c], b[c]
    t = (f[a] / (f[a] - f[b]))[:, None]
    new = {(int(i), int(j)): len(V) + n for n, (i, j) in enumerate(zip(a, b))}
    extra = [np.r_[e, e[a] * (1 - t[:, 0]) + e[b] * t[:, 0]] for e in extra]
    V = np.vstack([V, V[a] * (1 - t) + V[b] * t])
    f = np.r_[f, np.zeros(len(a))]
    sg = np.sign(f[F])
    keep = ~((sg.min(1) < 0) & (sg.max(1) > 0))
    out = [F[keep]]
    more = []
    mid = lambda i, j: new[(i, j) if i < j else (j, i)]
    for tri in F[~keep].tolist():
        s = [np.sign(f[v]) for v in tri]
        if 0 in s:
            k = s.index(0)
            u, v, w = tri[k], tri[(k + 1) % 3], tri[(k + 2) % 3]
            m = mid(v, w)
            more += [(u, v, m), (u, m, w)]
        else:
            k = next(k for k in range(3) if s[k] != s[(k + 1) % 3] and s[k] != s[(k + 2) % 3])
            u, v, w = tri[k], tri[(k + 1) % 3], tri[(k + 2) % 3]
            m, n = mid(u, v), mid(u, w)
            more += [(u, m, n), (m, v, w), (m, w, n)]
    return V, np.vstack([*out, np.array(more, int).reshape(-1, 3)]), f, extra


def cut(skin, frames=None) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Skin vertices and triangles split along the seams, and the panel number of each triangle."""
    F = np.asarray(skin.faces)
    hi, lo, pair, mid = fields(skin, frames)
    V, F, hi, (lo, pair, mid) = _split(np.asarray(skin.vertices, float), F, hi, [lo, pair.astype(float), mid])
    V, F, lo, (hi, pair, mid) = _split(V, F, lo, [hi, pair, mid])
    between = ((hi[F].mean(1) <= 0) & (lo[F].mean(1) >= 0))
    kept = np.unique(F[between])
    use = np.ones(len(V))                                    # no crossing anywhere but in the strips
    use[kept] = mid[kept]
    V, F, use, (hi, lo, pair) = _split(V, F, use, [hi, lo, pair])
    h, l, side = hi[F].mean(1), lo[F].mean(1), use[F].mean(1) > 0
    lab = np.where(h > 0, 0, np.where(l < 0, 1, 2 + 2 * np.round(pair[F].max(1)).astype(int) + side))
    return V, F, tidy(V, F, lab)


def tidy(V, F, lab, least=40.):
    """Give stray islands under `least` mm2 to the panel they share most seam with. Each panel must end in one piece."""
    m = trimesh.Trimesh(V, F, process=False)
    adj, shared = m.face_adjacency, m.face_adjacency_edges
    long = np.linalg.norm(V[shared[:, 0]] - V[shared[:, 1]], axis=1)
    for _ in range(6):
        same = lab[adj[:, 0]] == lab[adj[:, 1]]
        n, g = connected_components(coo_matrix((np.ones(same.sum()), adj[same].T), (len(F),) * 2), directed=False)
        area = np.bincount(g, m.area_faces, n)
        biggest = {k: max(np.unique(g[lab == k]), key=lambda c: area[c]) for k in np.unique(lab)}
        stray = [c for c in range(n) if c not in biggest.values()]
        if not stray:
            return lab
        for c in stray:
            if area[c] > least:
                raise ValueError(f'A stray {area[c]:.1f} mm2 patch of {PANELS[lab[g == c][0]]}')
            a, b = g[adj[:, 0]] == c, g[adj[:, 1]] == c
            e = a ^ b
            to = np.where(a[e], lab[adj[e, 1]], lab[adj[e, 0]])
            lab[g == c] = np.bincount(to, long[e]).argmax()
    raise ValueError('Stray patches remain')
