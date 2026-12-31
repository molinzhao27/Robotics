# /// script
# requires-python = ">=3.11"
# dependencies = ["numpy", "scipy", "scikit-image"]
# ///
"""HAND20 Slim surface study: anatomical implicit hand on the measured skeleton.

uv run shell.py --pose reach --out build/reach.npz [--step 0.8 --refine 2]

Edit targets.json for proportions and poses, the profile tables below for form.
Writes a dense triangle mesh plus knit coordinates for scene.py. Concept
surface only: no wall thickness, no mechanism clearance.
"""
import argparse, json, time
from pathlib import Path
import numpy as np
from scipy.interpolate import PchipInterpolator
from scipy.spatial import cKDTree
from skimage.measure import marching_cubes

WORKERS = int(__import__("os").environ.get("HAND20_WORKERS", "1"))
HERE = Path(__file__).resolve().parent
CFG = json.loads((HERE / "targets.json").read_text())
NAMES = ("index", "middle", "ring", "little", "thumb")


def rot(axis, deg):
    a = np.deg2rad(deg); c, s = np.cos(a), np.sin(a)
    x, y, z = axis
    k = np.array([[0, -z, y], [z, 0, -x], [-y, x, 0]])
    return np.eye(3) + s * k + (1 - c) * k @ k


RX = lambda a: rot((1, 0, 0), a)
RY = lambda a: rot((0, 1, 0), a)
RZ = lambda a: rot((0, 0, 1), a)


def smin(a, b, k):
    """Cubic smooth union, C2, never inflates where the surfaces are far apart."""
    k = np.maximum(k, 1e-4)
    h = np.maximum(k - np.abs(a - b), 0) / k
    return np.minimum(a, b) - h ** 3 * k / 6


def ss(x, a, b):
    t = np.clip((x - a) / (b - a), 0, 1)
    return t * t * (3 - 2 * t)


class Digit:
    """A swept, waisted tube whose bends all share one lateral axis."""

    def __init__(self, name, params, tier):
        d = CFG["tiers"][tier]["digits"][name]; Q = CFG["tiers"][tier]["squareness"]
        self.name, self.thumb = name, name == "thumb"
        fan, roll, f1, f2, f3 = params
        L = np.array(d["lengths"]); w = np.array(d["widths"]) / 2; h = np.array(d["depths"]) / 2
        self.L, self.root = L, np.array(d["root"], float)
        if self.thumb:
            base = RZ(-fan) @ RX(-f1) @ RY(-roll)
        else:                                     # spread turns 24 mm behind the knuckle
            y = np.array([0, CFG["spread_pivot"], 0.])
            self.pivot = self.root - RZ(-d["fan"]) @ y
            self.root = self.pivot + RZ(-d["fan"] - fan) @ y
            base = RZ(-d["fan"] - fan) @ RY(roll) @ RX(-f1)
        self.X = base[:, 0]                       # lateral, constant along the digit
        self.A, self.B = base[:, 1], base[:, 2]   # in-plane axes at the root
        # centreline in the (A,B) plane with softened bends
        total = L.sum(); ds = 0.25
        self.back = 34.0 if not self.thumb else 30.0
        s = np.arange(-self.back, total + 12, ds)
        bend = np.zeros_like(s)
        r = 6.5 if not self.thumb else 8.0
        for at, ang in ((L[0], f2), (L[0] + L[1], f3)):
            bend += np.deg2rad(ang) * ss(s, at - r, at + r)
        if not self.thumb:                        # metacarpal side stays in the palm
            bend += np.deg2rad(f1) * (ss(s, -9, 9) - 1)
        t = np.stack([np.cos(bend), -np.sin(bend)], 1)
        c = np.cumsum(t * ds, 0); c -= c[np.argmin(np.abs(s))]
        self.s, self.c, self.t, self.total = s, c, t, total
        self.tree = cKDTree(c)
        # --- form tables: station, half width, dorsal, palmar depth, squareness
        # One long taper. Joints are held to the covered drive envelope and the
        # bone between them only relaxes about a millimetre per side.
        a, b = L[0], L[0] + L[1]; e = total
        if self.thumb:
            rows = [(-30, .45*w[0], .5*h[0], .5*h[0], 2.1), (-12, .72*w[0], .78*h[0], .78*h[0], 2.1),
                    (10, .97*w[0], .95*h[0], 1.02*h[0], 2.2), (28, .95*w[0], .92*h[0], 1.02*h[0], 2.35),
                    (a-15, w[1], 1.03*h[1], 1.06*h[1], .8*Q)]
        else:
            rows = [(-34, .70*w[0], .60*h[0], .7*h[0], 2.3), (-16, .92*w[0], .84*h[0], .88*h[0], 2.5),
                    (0, w[0], 1.02*h[0], h[0], Q), (.42*a, w[1], h[1], 1.02*h[1], Q)]
        q = e - b                                 # last bone: one convex line, no shoulder
        rows += [(a-4, w[2], h[2], h[2], Q), (a+4, w[2], .985*h[2], h[2], Q), (.5*(a+b), w[3], .97*h[3], 1.01*h[3], Q),
                 (b-3, w[4], .985*h[4], h[4], Q), (b+.12*q, .985*w[4], .95*h[4], h[4], .97*Q),
                 (b+.36*q, .70*w[4]+.30*w[5], .84*h[4], .98*h[4], .5*Q+1.2), (b+.60*q, .30*w[4]+.72*w[5], .82*h[5], 1.13*h[5], .2*Q+1.75),
                 (b+.80*q, .94*w[5], .65*h[5], 1.03*h[5], 2.25), (e, .84*w[5], .52*h[5], .88*h[5], 2.15),
                 (e+12, .7*w[5], .42*h[5], .7*h[5], 2.1)]
        self.cap = 1.25 * w[5]
        q = np.array(rows)
        self.pw, self.pd, self.pp, self.pn = (PchipInterpolator(q[:, 0], q[:, i]) for i in (1, 2, 3, 4))
        self.end = total - self.cap
        # nail bed: centre station, half length, half width (as arc length)
        g = w[5] / 8.4
        self.nail = (total - 9.1 * g, 6.1 * g, 5.1 * g)

    def world(self, u, a, b):
        return self.root + np.multiply.outer(u, self.X) + np.multiply.outer(a, self.A) + np.multiply.outer(b, self.B)

    def point(self, s, u=0., v=0.):
        """World point at arc station s, lateral u, dorsal v."""
        c = np.array([np.interp(s, self.s, self.c[:, i]) for i in (0, 1)])
        t = np.array([np.interp(s, self.s, self.t[:, i]) for i in (0, 1)])
        n = np.array([-t[1], t[0]])
        q = c + v * n
        return self.root + u * self.X + q[0] * self.A + q[1] * self.B

    def coords(self, P):
        q = P - self.root
        u = q @ self.X; ab = np.stack([q @ self.A, q @ self.B], 1)
        _, i = self.tree.query(ab, workers=WORKERS)
        t = self.t[i]; e = ab - self.c[i]
        ds = np.einsum("ij,ij->i", e, t)
        s = self.s[i] + ds
        v = e[:, 1] * t[:, 0] - e[:, 0] * t[:, 1]
        return u, v, s

    def section(self, s, u, v):
        sc = np.clip(s, -self.back, self.total + 12)
        w, hd, hp = self.pw(sc), self.pd(sc), self.pp(sc)
        h = np.where(v > 0, hd, hp)
        n = self.pn(sc)
        rho = ((np.abs(u) / w) ** n + (np.abs(v) / h) ** n) ** (1 / n)
        r = np.hypot(u, v)
        return rho, np.where(r > 1e-6, r / np.maximum(rho, 1e-6), np.minimum(w, h))

    def dist(self, P, full=False):
        u, v, s = self.coords(P)
        rho, R = self.section(s, u, v)
        m = np.maximum(s - self.end, 0) / self.cap
        m0 = np.maximum(-s - self.back + 7, 0) / 7
        g = (rho ** 2.25 + m ** 2.25 + m0 ** 2.25) ** (1 / 2.25)
        d = (g - 1) * np.minimum(R, 14)
        return (d, u, v, s) if full else d


class Web:
    """Skin between two digits: a ruled sheet with a concave free edge."""

    def __init__(self, a, b, sa, sb, dip, ra, rm, va=0., vb=0.):
        pts, rad = [], []
        for t in np.linspace(0, 1, 36):
            edge = 1 - dip * (4 * t * (1 - t)) ** .8
            for f in np.linspace(0, 1, 34) ** .9:
                pa = a.point(sa[0] + (sa[1] - sa[0]) * f * edge, 0, va)
                pb = b.point(sb[0] + (sb[1] - sb[0]) * f * edge, 0, vb)
                pts.append((1 - t) * pa + t * pb)
                thick = ra + (rm - ra) * (4 * t * (1 - t)) ** .7
                rad.append(thick * (1 - .35 * f ** 3))
        self.pts, self.rad, self.tree = np.array(pts), np.array(rad), cKDTree(np.array(pts))

    def dist(self, P):
        d, i = self.tree.query(P, k=6, workers=WORKERS)
        e = d - self.rad[i]; k = .8
        m = e.min(1)
        return m - k * np.log(np.exp(-(e - m[:, None]) / k).mean(1)) - .2


class Hand:
    def __init__(self, pose, tier="slim"):
        p = CFG["poses"][pose]; self.pose, self.k = pose, CFG["tiers"][tier]["palm_scale"]
        self.d = {n: Digit(n, p[n], tier) for n in NAMES}
        q = np.array(CFG["palm_sections"]["rows"], float)
        self.y0, self.y1 = q[0, 0], CFG["palm_sections"]["end_y"]
        self.cap = CFG["palm_sections"]["end_cap"]
        self.sec = [PchipInterpolator(q[:, 0], q[:, i]) for i in range(1, 6)]
        d = self.d
        self.webs = [Web(d[a], d[b], (-6, sa), (-6, sb), .16, 6.0, 4.6, -1.2, -1.2)
                     for a, b, sa, sb in (("index", "middle", 17.5, 15.5), ("middle", "ring", 14.5, 18.0),
                                          ("ring", "little", 11.5, 19.5))]
        self.thumb_web = self._thumb_web()
        # thenar mass follows the thumb metacarpal, everything else the palm
        t = d["thumb"]
        self.thenar = (t.point(13, 3.5, -6.0), np.stack([t.X, t.A, t.B]), np.array([13.5, 40.0, 12.6]))
        self.lo = np.array([-120., CFG['cuff_y'][pose] - 3, -90.]); self.hi = np.array([75., 206., 32.])

    def _thumb_web(self):
        t, i = self.d["thumb"], self.d["index"]
        w = object.__new__(Web); pts, rad = [], []
        for f in np.linspace(0, 1, 40):
            pa0, pa1 = t.point(4), t.point(53)
            pb0, pb1 = np.array([-24., 34, -1]), np.array([-34, 89, -2.0])
            for g in np.linspace(0, 1, 44):
                edge = 1 - .47 * (4 * f * (1 - f)) ** 1.3
                a, b = pa0 + (pa1 - pa0) * g * edge, pb0 + (pb1 - pb0) * g * edge
                pts.append((1 - f) * a + f * b)
                rad.append(7.2 - 3.6 * (4 * f * (1 - f)) ** .8 * g ** .7 - 1.0 * g ** 4)
        w.pts, w.rad, w.tree = np.array(pts), np.array(rad), cKDTree(np.array(pts))
        return w

    def arch(self, x, y):
        a = np.interp(y, [-20, 10, 80], [0, 1.4, 4.4])
        return -a * ((x + 5) / 40) ** 2 * np.where(x < -5, .4, 1.)

    def palm(self, P, full=False):
        x, y, z = P.T
        yc = np.clip(y, self.y0, self.y1)
        xr, xu, zb, zp, n = (f(yc) for f in self.sec)
        q = 1 + (self.k - 1) * ss(yc, 5, 60)      # a leaner row only narrows the knuckle end
        xr, xu = xr * q, xu * q
        # knuckle line runs from the middle finger down to the little finger
        y = y + np.where(x > -7, .0066 * (x + 7) ** 2, .0030 * (x + 7) ** 2) * ss(y, 40, 90)
        cx, hw = (xr + xu) / 2, (xu - xr) / 2
        z = z - self.arch(x, y)
        cz = (zb + zp) / 2; hh = (zb - zp) / 2
        u, v = x - cx, z - cz
        rho = ((np.abs(u) / hw) ** n + (np.abs(v) / hh) ** n) ** (1 / n)
        r = np.hypot(u, v); R = np.where(r > 1e-6, r / np.maximum(rho, 1e-6), hh)
        m = np.maximum(y - self.y1, 0) / self.cap
        g = (rho ** 2.2 + m ** 2.2) ** (1 / 2.2)
        d = (g - 1) * np.minimum(R, 24)
        return (d, u, v, hw, hh, n) if full else d

    @staticmethod
    def ell(P, c, axes, r):
        q = (P - c) @ np.asarray(axes).T / r
        k = np.linalg.norm(q, axis=1)
        k2 = np.linalg.norm(q / r, axis=1)
        return k * (k - 1) / np.maximum(k2, 1e-6)

    def capsule(self, P, a, b, ra, rb, flat=1.0):
        a, b = np.asarray(a, float), np.asarray(b, float)
        ab = b - a; h = np.clip((P - a) @ ab / (ab @ ab), 0, 1)
        e = P - a - h[:, None] * ab
        return np.linalg.norm(e, axis=1) - (ra + (rb - ra) * h)

    def core(self, P):
        d = self.palm(P)
        # metacarpal heads: a hint under a taut dorsal panel, no tendon lines
        for n, r in (("index", 10.2), ("middle", 10.4), ("ring", 10.0), ("little", 9.6)):
            m = self.d[n].root
            d = smin(d, self.capsule(P, (m[0] * .55, 22, .5), m + [0, -5, 1.6 if n != "little" else 1.2], 8.0, r), 9)
        I = np.eye(3)
        d = smin(d, self.ell(P, np.array([26.5, 42, -4.6]), RZ(11), np.array([14.0, 40, 13.0])), 13)     # hypothenar
        d = smin(d, self.ell(P, np.array([4.0, 80, -5.6]), RZ(9), np.array([37, 14, 8.4])), 9)       # distal pads
        return d

    def eval(self, P, full=False):
        c = self.core(P)
        t = self.d["thumb"]
        th = self.ell(P, *self.thenar)
        td, tu, tv, ts = t.dist(P, True)
        tk = 9 * (1 - ss(ts, 34, 80)) + .3
        w = self.thumb_web.dist(P)
        body = smin(td, th, 12 * (1 - ss(ts, 44, 84)) + .4)
        body = smin(body, w, 8 * (1 - ss(ts, 42, 86)) + .3)
        acc = smin(c, body, tk)
        best = np.full(len(P), 0); info = {"thumb": (td, tu, tv, ts)}
        for n in NAMES[:4]:
            d, u, v, s = self.d[n].dist(P, True)
            flat = ss(np.abs(v) / (np.hypot(u, v) + 1e-6), .35, .9)     # parallel skins must not swell
            acc = smin(acc, d, (1.4 if n == "little" else 1.) * (6 + 6 * ss(s, -14, 6)) * (1 - .55 * flat) * (1 - ss(s, 13, 31)) + .05)
            info[n] = (d, u, v, s)
        for k, wb in enumerate(self.webs):
            s1, s2 = info[NAMES[k]][3], info[NAMES[k + 1]][3]
            near = 1 - ss(np.maximum(s1, s2), 17, 30)
            acc = smin(acc, wb.dist(P) + 40 * ss(np.minimum(s1, s2), 24, 40), .05 + 6.5 * near)
        cut = CFG["cuff_y"][self.pose] - P[:, 1]
        acc = np.maximum(acc, cut)
        return (acc, info) if full else acc


def batched(f, P, n=400000):
    return np.concatenate([f(P[i:i + n]) for i in range(0, len(P), n)])


def surface(hand, step):
    lo, hi = hand.lo, hand.hi; C = 5
    nb = np.ceil((hi - lo) / (step * C)).astype(int)
    ax = [lo[i] + (np.arange(nb[i]) + .5) * step * C for i in range(3)]
    G = np.stack(np.meshgrid(*ax, indexing="ij"), -1).reshape(-1, 3)
    dc = batched(hand.eval, G).reshape(nb)
    near = np.abs(dc) < step * C * 1.9 + 2.5
    vol = np.repeat(np.repeat(np.repeat(np.sign(dc) * 9, C, 0), C, 1), C, 2).astype(np.float32)
    ii = np.argwhere(near)
    off = np.stack(np.meshgrid(*[np.arange(C)] * 3, indexing="ij"), -1).reshape(-1, 3)
    idx = (ii[:, None] * C + off[None]).reshape(-1, 3)
    vol[tuple(idx.T)] = batched(hand.eval, lo + (idx + .5) * step)
    v, f, _, _ = marching_cubes(vol, 0, spacing=(step,) * 3)
    v = v + lo + .5 * step
    f = f[:, ::-1] if np.einsum("i,i", *(lambda a, b, c: (np.cross(b - a, c - a)[:, 2], (a + b + c)[:, 2] / 6))(*v[f].transpose(1, 0, 2))) < 0 else f
    return v, f


def grad(hand, P, h=.06):
    g = np.stack([batched(hand.eval, P + h * e) - batched(hand.eval, P - h * e) for e in np.eye(3)], 1) / (2 * h)
    return g


def project(hand, v, n=2):
    for _ in range(n):
        d = batched(hand.eval, v); g = grad(hand, v)
        v = v - (np.clip(d, -.6, .6) / np.maximum((g ** 2).sum(1), .3))[:, None] * g
    return v


def relax(v, f, n=3):
    """Tangential smoothing so marching cubes slivers do not shade."""
    from scipy.sparse import coo_matrix, diags
    e = np.concatenate([f[:, [0, 1]], f[:, [1, 2]], f[:, [2, 0]]]); e = np.concatenate([e, e[:, ::-1]])
    A = coo_matrix((np.ones(len(e)), e.T), shape=(len(v),) * 2).tocsr(); A.data[:] = 1
    A = diags(1 / np.asarray(A.sum(1)).ravel()) @ A
    for _ in range(n):
        v = .4 * v + .6 * (A @ v)
    return v


def subdivide(v, f):
    e = np.sort(np.concatenate([f[:, [0, 1]], f[:, [1, 2]], f[:, [2, 0]]]), 1)
    key = e[:, 0].astype(np.int64) * len(v) + e[:, 1]
    u, inv = np.unique(key, return_inverse=True)
    m = .5 * (v[u // len(v)] + v[u % len(v)])
    a, b, c = (inv.reshape(3, -1) + len(v))
    return np.vstack([v, m]), np.concatenate([np.stack(q, 1) for q in
            ((f[:, 0], a, c), (a, f[:, 1], b), (c, b, f[:, 2]), (a, b, c))])


def arcfrac(u, v, w, hd, hp, n=2.2):
    """Fraction around a superellipse section, wrap line on the palmar side."""
    th = np.arctan2(u / w, v / np.where(v > 0, hd, hp))      # 0 = dorsal midline
    k = .055                                                 # stretch correction
    return (th - k * np.sin(2 * th)) / (2 * np.pi)


def sleeve(u, v, w, h, n):
    """Palm wales by position across the broad faces, so valleys cannot bend them."""
    x = np.clip(np.abs(u) / w, 0, 1)
    flat = arcfrac(u, np.where(v > 0, 1, -1) * h * np.maximum(1 - x ** n, 1e-6) ** (1 / n), w, h, h)
    k = ss(np.abs(u) / w, .80, 1.0); a = arcfrac(u, v, w, h, h)
    a = a + np.round(flat - a)
    return flat * (1 - k) + a * k


def rrect(x, y, hx, hy, r):
    qx, qy = np.abs(x) - hx + r, np.abs(y) - hy + r
    return np.hypot(np.maximum(qx, 0), np.maximum(qy, 0)) + np.minimum(np.maximum(qx, qy), 0) - r


WALE, COURSE = .80, .64


def fields(hand, v, f, nrm):
    """Knit coordinates and panel masks at the vertices."""
    parts = [hand.eval(v[i:i + 400000], True)[1] for i in range(0, len(v), 400000)]
    info = {n: [np.concatenate([p[n][k] for p in parts]) for k in range(4)] for n in NAMES}
    D = np.stack([info[n][0] for n in NAMES], 1)
    S = np.stack([info[n][3] for n in NAMES], 1)
    # choose the owning digit only where the digit is really the surface
    start = np.array([6, 7, 7, 1, 0.])
    score = D + 60 * (S < start - 15)
    own = score.argmin(1)
    r = np.arange(len(v))
    # the thumb knit wraps its own muscle and meets the palm in the thenar crease
    crease = batched(hand.core, v) - np.minimum(D[:, 4], batched(lambda P: hand.ell(P, *hand.thenar), v))
    own = np.where((own == 4) & (crease < -3) & (D[:, :4].min(1) < 3), D[:, :4].argmin(1), own)
    s = S[r, own]; val = D[r, own]
    uv = np.zeros((len(v), 2)); md = np.zeros(len(v)); dot = np.zeros(len(v)); flex = np.zeros(len(v))
    tip = np.zeros(len(v)); nail = np.full(len(v), 9.); side = np.zeros(len(v))
    nailc = np.zeros((len(v), 2))
    per = np.zeros(5, int)
    NP = int(round(np.pi * (43 + 14) * 1.02 / WALE / 2) * 2)
    for k, n in enumerate(NAMES):
        d = hand.d[n]; q = own == k
        u, vv, sk = info[n][1][q], info[n][2][q], info[n][3][q]
        sc = np.clip(sk, -d.back, d.total + 12)
        w, hd, hp = d.pw(sc), d.pd(sc), d.pp(sc)
        fr = arcfrac(u, vv, w, hd, hp)
        girth = np.pi * (d.pw(d.L[0] * .7) + .5 * (d.pd(d.L[0] * .7) + d.pp(d.L[0] * .7)))
        per[k] = N = int(round(girth / WALE / 2) * 2)
        shift = np.zeros(2)
        if n != "thumb":                                               # carry the back panel into the finger
            o = d.point(2., 0, d.pd(2.)); _, a0, b0, w0, h0, n0 = hand.palm(o[None], True)
            shift = np.array([sleeve(a0, b0, w0, h0, n0)[0] * NP, (o[1] - 2.) / COURSE])
        uv[q] = np.stack([fr * N + shift[0], sk / COURSE + shift[1]], 1)
        back = np.cos(2 * np.pi * fr)                                   # +1 dorsal, -1 palmar
        a, b = d.L[0], d.L[0] + d.L[1]
        st = start[k] - 9 - 3 * back if n != "thumb" else -9.0         # just past the knuckle, front and back
        md[q] = ss(sk, st - 1.6, st + 1.6) * (1 - ss(val[q], 2.0, 3.6) if n != "thumb" else ss(crease[q], -.7, .7))
        # flex gauge only on the palmar half; the back stays one quiet field
        half = 4.6 if n != "thumb" else 5.4
        soft = 1.7                                                     # feather, never a stripe
        fl = np.maximum.reduce([1 - ss(np.abs(sk - a), half - soft, half + soft),
                                1 - ss(np.abs(sk - b), half * .8 - soft, half * .8 + soft),
                                1 - ss(sk, 11.0, 16.0) if n != "thumb" else 1 - ss(sk, a + half - soft, a + half + soft)])
        pal = 1 - ss(back, -.22, .10)
        dot[q] = pal * (1 - fl); flex[q] = fl * pal; side[q] = back
        tip[q] = .8 * ss(sk, d.total - 5.0, d.total - 1.0)                  # knit closes quietly at the pole
        c, hl, hw = d.nail
        lat = np.arctan2(u, np.maximum(vv + 2.2, .2)) * (hd + 2.2) * 1.05
        nl = rrect(lat, sk - c, hw * (1 + .04 * (sk - c) / hl), hl, hw * .80)
        nail[q] = np.where(vv > -1.5, nl, 9.)
        nailc[q] = np.stack([lat, sk - c], 1)
    # palm sleeve
    _, pu, pv, hw, hh, n = hand.palm(v, True)
    N = NP; fr = sleeve(pu, pv, hw, hh, n)
    uvp = np.stack([fr * N, v[:, 1] / COURSE], 1)
    x, y, z = v.T
    volar = ss(-nrm[:, 2], .12, .30)
    def tear(cx, cy, ang, a, b, taper):
        q = np.stack([x - cx, y - cy], 1) @ RZ(ang)[:2, :2]
        wv = a * (1 - taper * q[:, 1] / b)
        return (np.hypot(q[:, 0] / wv, q[:, 1] / b) - 1) * min(a, b)
    # three calm grip fields on the palm: thenar oval, heel teardrop, knuckle pill
    t = hand.d["thumb"]
    def pill(cx, cy, ang, hx, hy, rad):
        q = np.stack([x - cx, y - cy], 1) @ RZ(ang)[:2, :2]
        return rrect(q[:, 0], q[:, 1], hx, hy, rad)
    c = t.point(23, 3, -12); ang = np.degrees(np.arctan2(-t.A[0], t.A[1]))
    q = np.stack([x - c[0], y - c[1]], 1) @ RZ(ang)[:2, :2]
    then = (np.hypot(q[:, 0] / 10.5, q[:, 1] / 20.0) - 1) * 10.5
    hypo = tear(29.0 * hand.k, 28, 9, 10.5, 24.0, .22)
    plate = pill(4.5 * hand.k, 77.5, -9, 37.0 * hand.k, 9.0, 9.0)
    dotp = (1 - ss(np.minimum(np.minimum(hypo, plate), then), -1.6, 1.4)) * volar
    dot = np.maximum(dot * md, dotp)
    flex = flex * md
    side = side * md + (1 - volar * 2) * (1 - md)
    # one digit per face, then unwrap the periodic coordinate per corner
    fo = np.sort(own[f], 1)[:, 1]
    cu = uv[f].copy()
    for k in range(5):
        for c in range(3):
            bad = own[f[:, c]] != fo
            cu[bad, c] = np.nan
    cu = np.where(np.isnan(cu), np.nanmean(cu, 1, keepdims=True), cu)
    P = per[fo][:, None]
    cu[..., 0] += P * np.round((cu[:, :1, 0] - cu[..., 0]) / P)
    cp = uvp[f].copy(); cp[..., 0] += N * np.round((cp[:, :1, 0] - cp[..., 0]) / N)
    return dict(uv_digit=cu.astype(np.float32), uv_palm=cp.astype(np.float32), m_digit=md, m_dot=dot, m_flex=flex, m_tip=tip,
                nail=nail, nail_u=nailc[:, 0], nail_v=nailc[:, 1], back=side)


def nails(v, n, a):
    """Tiny plates set flush in the knit: a soft sulcus and a proud free edge."""
    d, vv = a["nail"], a["nail_v"]
    ins = 1 - ss(d, -.35, .15)
    groove = -.34 * np.exp(-((d - .12) / .42) ** 2)
    lift = .18 * ins * ss(vv, 0, 6)
    return v + n * (groove + lift)[:, None]


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--pose", default="reach"); ap.add_argument("--tier", default="slim"); ap.add_argument("--out", required=True)
    ap.add_argument("--step", type=float, default=.9); ap.add_argument("--refine", type=int, default=1)
    o = ap.parse_args(); t0 = time.time()
    h = Hand(o.pose, o.tier)
    v, f = surface(h, o.step); print("mc", len(v), round(time.time() - t0, 1), flush=True)
    v = project(h, relax(v, f, 4), 2)
    for _ in range(o.refine):
        v, f = subdivide(v, f); v = project(h, v, 1)
    g = grad(h, v, .12); g /= np.maximum(np.linalg.norm(g, axis=1, keepdims=True), 1e-9)
    a = fields(h, v, f, g)
    v = nails(v, g, a)
    Path(o.out).parent.mkdir(parents=True, exist_ok=True)
    marks = {n: [h.d[n].point(s).tolist() for s in (0, *np.cumsum(h.d[n].L))] for n in NAMES}
    np.savez(o.out, v=v.astype(np.float32), f=f.astype(np.int32), marks=json.dumps(marks), pose=o.pose, tier=o.tier,
             **{k: np.asarray(x, np.float32) for k, x in a.items()})
    print("done", len(v), len(f), v.min(0).round(1), v.max(0).round(1), round(time.time() - t0, 1))


if __name__ == "__main__":
    main()
