"""Printed helpers for a scrap or prototype skin: a cutting block and a guide for each side, a flat guide and a loop bar.

Everything is made from the exported skin, so a new skin needs no manual change. Sizes are for the cured skin, not for the mould.
The skin itself is never written by the glove build with these cuts. `cut_skin` is a reference body for pictures and checks.
"""
from __future__ import annotations
import cadquery as cq
import numpy as np
from qualification.pearl_tooling import cavity as V
from . import skin as S

V3 = cq.Vector
SLOT, FIT, WALL = 1.0, .15, 3.2                # slot for a 0.4 mm blade, air between guide and skin, guide wall
GROOVE = (1.4, 2.0)                            # groove in the block under the blade: width and depth
BLOCK = 11.                                    # thickness of the cutting block
SPAN = dict(thumb=(13., 13.), little=(12., 12.))              # guide reaches this far to the palm and to the back of the cut
PUNCH = .15                                    # room round a 5 mm punch
PEG, STRING = 6., 1.                           # loop bar
FREE, BOND, START, ROOT = 6., 4.5, 9.5, 5.     # flap: under the palm side, glued to the back side, its arm-side end (Y), glued all round beyond the hole


def _one(s, name):
    if len(s.Solids()) != 1 or not s.isValid(): raise ValueError(f'{name}: {len(s.Solids())} solids, valid {s.isValid()}')
    return s.Solids()[0]


def box(x0, x1, y0, y1, z0, z1): return cq.Solid.makeBox(x1 - x0, y1 - y0, z1 - z0, V3(x0, y0, z0))


def ribbon(side, width, y0, y1):
    """Straight-sided wall that follows the cut, through the whole wrist along X."""
    y = np.linspace(y0, y1, 25); z = S.z_cut(side, y); t = np.gradient(z, y); n = np.c_[-t, np.ones_like(t)] / np.sqrt(1 + t**2)[:, None]; w = width / 2
    a, b = np.c_[y, z] + w * n, np.c_[y, z] - w * n; up = cq.Edge.makeSpline([V3(0, *q) for q in a]); dn = cq.Edge.makeSpline([V3(0, *q) for q in b[::-1]])
    wire = cq.Wire.assembleEdges([up, cq.Edge.makeLine(up.endPoint(), dn.startPoint()), dn, cq.Edge.makeLine(dn.endPoint(), up.startPoint())]); d = S.SIGN[side] * 110.; return cq.Solid.extrudeLinear(wire, [], V3(d, 0, 0))


def hole(k, side):
    """Centre of the hole on the outside of the skin, and the way out square to the skin there."""
    y = k.centre(side); z = float(S.z_cut(side, y)); f = lambda yy, zz: np.array([k.section(yy).at(side, zz, 'out'), yy, zz]); p = f(y, z); n = np.cross(f(y + 1, z) - f(y - 1, z), f(y, z + 1) - f(y, z - 1)); n /= np.linalg.norm(n); return p, n * np.sign(n[0]) * S.SIGN[side]


def punch(k, side, r, out=12., into=6.):
    p, n = hole(k, side); return cq.Solid.makeCylinder(r, out + into, V3(*(p - into * n)), V3(*n))


def cut_skin(solid, k, kerf=.2):
    """The skin with both cuts and holes, closed. Reference only."""
    s = solid
    for side in ('thumb', 'little'): s = s.cut(ribbon(side, kerf, -8., k.centre(side)), punch(k, side, S.HOLE))
    return _one(s, 'cut skin')


def _region(k, side, y0, y1, extra=0.):
    """The corner round one cut: a band in Z, and not farther inward than BLOCK + 3 behind the skin, which keeps it off the thumb web."""
    z = S.z_cut(side, np.linspace(-3, 40, 30)); a, b = SPAN[side]; p, _ = k.line(side, 'out'); p = p[p[:, 1] < S.TOP[side] + 2]; q = S.SIGN[side]; t = (p[-1, 0] - p[-20, 0]) / (p[-1, 1] - p[-20, 1]); d = BLOCK + 3 + extra
    x = lambda y: np.interp(y, p[:, 1], p[:, 0]) + np.maximum(y - p[-1, 1], 0) * t; y = np.linspace(y0, y1, 12); edge = [V3(v - q * d, u, 0) for v, u in zip(x(y), y)]
    w = cq.Wire.makePolygon([*edge, V3(q * 110, y1, 0), V3(q * 110, y0, 0)], close=True); lo, hi = z.min() - a - extra / 2, z.max() + b + extra / 2; return cq.Solid.extrudeLinear(w, [], V3(0, 0, hi - lo)).translate(V3(0, 0, lo))


def outward(k, side):
    """Mean way out of the skin along the cut."""
    p, _ = k.line(side, 'out'); q = p[(p[:, 1] < S.TOP[side] + 3)]; t = q[-1] - q[0]; n = np.array([t[1], -t[0], 0.]) * S.SIGN[side]; return n / np.linalg.norm(n)


def tools(solid, k, side, inside=None):
    """(cutting block that lies inside the wrist, guide that lies on the skin)."""
    inside = V.cavity(solid, 1.)[0] if inside is None else inside; far = _region(k, side, -14., S.TOP[side] + 14., 12.)      # only this corner is needed, which is much faster
    inside, solid = max(inside.intersect(far).Solids(), key=lambda q: q.Volume()), solid.intersect(far); full = max(inside.fuse(solid).Solids(), key=lambda q: q.Volume()); n = outward(k, side); mv = lambda s, d: s.translate(V3(*(n * d))); top = S.TOP[side]
    near = _region(k, side, -9., top + 8.); body = inside.intersect(near)
    block = body.cut(mv(inside, -BLOCK)); block = max(block.Solids(), key=lambda q: q.Volume())
    groove = ribbon(side, GROOVE[0], -10., k.centre(side)).cut(mv(inside, -GROOVE[1])); block = max(block.cut(groove).Solids(), key=lambda q: q.Volume())
    near = _region(k, side, S.HEM - 3.4, top + 8.); shell = mv(full, WALL + FIT).intersect(near).cut(mv(full, FIT))
    ledge = mv(inside, WALL + FIT).intersect(_region(k, side, S.HEM - 3.4, S.HEM - .4)).cut(inside); guide = shell.fuse(ledge)
    guide = guide.cut(ribbon(side, SLOT, S.HEM - .6, k.centre(side)), punch(k, side, S.HOLE + PUNCH)); guide = max(guide.Solids(), key=lambda q: q.Volume())
    return _one(block, f'{side} block'), _one(guide, f'{side} guide')


def flat_guide():
    """For scrap sheets: the same slot and hole, 40 mm long, with notches 100, 105, 110 and 120 mm apart to mark stretch."""
    b = cq.Workplane('XY').box(140, 60, 3).edges('|Z').fillet(4).cut(cq.Workplane('XY').center(0, -12.5).rect(SLOT, 40).extrude(9, both=True)).cut(cq.Workplane('XY').center(0, 7.5).circle(S.HOLE + PUNCH).extrude(9, both=True))
    for w in (100, 105, 110, 120):
        for s in (-1, 1): b = b.cut(cq.Workplane('XY').center(s * w / 2, 30).rect(.8, 5.).extrude(9, both=True))
    return _one(b.val(), 'flat guide')


def loop_bar(loops=(300., 350.)):
    """A string tied taut round the first peg and another one is a loop of that inside length."""
    c = [(L - np.pi * (PEG + STRING)) / 2 for L in loops]; b = cq.Workplane('XY').box(max(c) + 16, 14, 4, centered=(False, True, False)).translate((-8, 0, 0))
    for x in (0., *c): b = b.union(cq.Workplane('XY').center(x, 0).circle(PEG / 2).extrude(14))
    return _one(b.val(), 'loop bar'), [round(float(x), 2) for x in c]


def flap(k, side, face='inn', lift=0.):
    """Net of points of the flap on the inside of the skin, rows along the cut, columns from the palm side to the back side."""
    end = S.TOP[side]; p, s = k.line(side); y1 = float(np.interp(np.interp(end, p[:, 1], s) + ROOT, s, p[:, 1])); Y = np.linspace(START, y1, 40); W = np.linspace(-FREE, BOND, 12); G = np.zeros((len(Y), len(W), 3))
    for i, y in enumerate(Y):
        q = k.section(float(y)); q = getattr(q, face)[:-1]; z = float(S.z_cut(side, y)); x = k.section(float(y)).at(side, z, face); j = np.linalg.norm(q - (x, z), axis=1).argmin(); q = np.roll(q, -j + len(q) // 2, 0); d = np.r_[0, np.cumsum(np.linalg.norm(np.diff(q, axis=0), axis=1))]; m = len(q) // 2; d -= d[m] + (q[m + 1] - q[m]) @ (np.array([x, z]) - q[m]) / max(np.linalg.norm(q[m + 1] - q[m]), 1e-9)
        up = np.sign(q[min(m + 30, len(q) - 1), 1] - q[m - 30, 1]); w = W if up > 0 else -W; G[i] = np.c_[np.interp(w, d, q[:, 0]), np.full(len(W), y), np.interp(w, d, q[:, 1])]
    return G


def flat(G):
    """The flap laid flat with its lengths kept as well as they can be, and the largest change of any length."""
    from scipy.optimize import least_squares
    n, m = G.shape[:2]; I = np.arange(n * m).reshape(n, m); E = np.concatenate([np.c_[I[:-1].ravel(), I[1:].ravel()], np.c_[I[:, :-1].ravel(), I[:, 1:].ravel()], np.c_[I[:-1, :-1].ravel(), I[1:, 1:].ravel()], np.c_[I[:-1, 1:].ravel(), I[1:, :-1].ravel()]]); P = G.reshape(-1, 3); L = np.linalg.norm(P[E[:, 0]] - P[E[:, 1]], axis=1)
    from scipy.sparse import csr_matrix
    row = np.r_[0, np.cumsum(np.linalg.norm(np.diff(G[:, 6], axis=0), axis=1))]; x0 = np.stack([np.repeat(np.linspace(-FREE, BOND, m)[None], n, 0), np.repeat(row[:, None], m, 1)], -1).ravel()
    f = lambda x: (lambda q: (np.linalg.norm(q[E[:, 0]] - q[E[:, 1]], axis=1) - L) / L)(x.reshape(-1, 2)); e = np.arange(len(E)); S_ = csr_matrix((np.ones(4 * len(E)), (np.tile(e, 4), np.r_[2 * E[:, 0], 2 * E[:, 0] + 1, 2 * E[:, 1], 2 * E[:, 1] + 1])), (len(E), 2 * n * m))
    r = least_squares(f, x0, jac_sparsity=S_, max_nfev=60); return r.x.reshape(n, m, 2), round(100 * float(np.abs(f(r.x)).max()), 2)
