"""Signed-ish distance field of the outer cover surface for any pose.

Every digit is a chain of straight bones. A point is judged against each bone in its own link frame; past a
joint the section turns with the point about the hinge, so the back of a bent joint is a true arc of the
section and the pulp side folds. Smooth unions grow with the bend, then digits meet the palm slab and thenar.
"""
from __future__ import annotations
import numpy as np
from numba import njit
from contour.layout import frames as fr
from contour.glove import sections as sc

ORDER = fr.DIGITS
REACH = 19.                                  # no section corner lies farther than this from its bone, mm
FAR = 47.                                    # past this a radial bound is enough: FAR-REACH must exceed every blend radius


def smin_k(bend):                              # fold softness in mm for a joint bend in degrees
    return 5.2*float(sc.smoother(abs(bend)/70.))+.012*abs(bend)


def build(p, tip_profile=None, cfg=None):
    """Packed arrays for the kernels at pose p (name or dict)."""
    c = cfg or sc.shape(); F = fr.frames(p); q = fr.pose(p); D = []
    for d in ORDER:
        a, b, L = fr.lengths(d); s0, T = sc.table(d, c, tip_profile); th = d == 'thumb'
        links = ('thumb_cmc', 'thumb_mcp', 'thumb_ip') if th else tuple(f'{d}_{k}' for k in ('spread', 'mcp', 'pip', 'dip'))
        A, S, N, K = [], [], [], []; E = np.diag([1., 1, 1, 1]) if th else fr.embed(d)
        for i, l in enumerate(links):
            M = F[l].copy()
            if not th and i == 0: M = F[f'{d}_spread']@fr._BY[f'{d}_mcp'].origin       # MCP frame before flexion
            A.append(E@np.linalg.inv(M))
            if th: S.append((0, a, a+b)[i]); N.append((a, b, 1e3)[i]); K.append(smin_k(q[('thumb_cmc', 'thumb_mcp', 'thumb_ip')[i]]) if i else 0.)
            else: S.append((0, 0, a, a+b)[i]); N.append((0, a, b, 1e3)[i]); K.append(smin_k(q[l])*(.42 if i == 3 else 1.) if i else 0.)    # a crisper last fold keeps the pulp on the approved line
        bend = max(abs(q[f'{d}_{k}']) for k in fr.SUFFIX[d][1:]); D.append((np.array(A), np.array(S, float), np.array(N, float), np.array(K, float), s0, T, float(sc.smoother((bend-30)/16))))
    PT, arc = palm_table(c)
    t = c['thenar']; TM = np.linalg.inv(F['thumb_opposition']@fr.T(t['centre'], (0, 0, 1), t.get('yaw', 0.)))
    return dict(digits=D, palm=PT, arc=arc, thenar=(TM, np.array(t['axes'], float), float(t['n'])), blend=c['blend'], pose=q)


def palm_table(c):
    pc = c['palm']; s = np.array(pc['s']); y = np.arange(-40, 130, sc.STEP); PT = np.zeros((len(y), 9))
    for i, k in enumerate(('x0', 'w', 'zm', 'h', 'nd', 'np')): PT[:, i] = sc.spline(s, pc[k], y)
    e = c['web']; u0, u1 = e['close']; u = np.clip((y-u0)/(u1-u0), 0, 1.3); PT[:, 7] = np.where(u > 0, u**e['power'], 0)
    x = np.array([fr.CONFIG['digits'][d]['mcp'][0] for d in fr.FINGERS]); yk = np.array([fr.CONFIG['digits'][d]['mcp'][1] for d in fr.FINGERS])
    gx = np.arange(-120, 80, .5); arc = np.interp(gx, np.r_[x[0]-14, x, x[-1]+12], np.r_[yk[0]-7, yk, yk[-1]-9]); from scipy.ndimage import gaussian_filter1d
    arc = gaussian_filter1d(arc, 12)-yk.max()
    return PT, arc


@njit(cache=True, fastmath=True)
def _G(T, s0, s, x, z, side):
    f = (s-s0)/0.05; i = int(f); n = T.shape[0]
    if i < 0: i = 0; f = 0.
    if i > n-2: i = n-2; f = n-1.
    f -= i; r0 = T[i]; r1 = T[i+1]
    x0 = r0[0]+f*(r1[0]-r0[0]); w = r0[1]+f*(r1[1]-r0[1]); zm = r0[2]+f*(r1[2]-r0[2]); h = r0[3]+f*(r1[3]-r0[3])
    be = r0[6]+f*(r1[6]-r0[6]); u = r0[7]+f*(r1[7]-r0[7])
    dx = x-x0; dz = z-zm; q = min(max(side/h+.5, 0.), 1.); q = q*q*(3-2*q); e = r0[5]+f*(r1[5]-r0[5]); e += q*(r0[4]+f*(r1[4]-r0[4])-e)
    R = ((abs(dx)/w)**e+(abs(dz)/h)**e)**(1/e)
    if be > 1e-5:
        t = np.degrees(np.arctan2(abs(dz), dx))-132.; R /= 1+be*q*np.exp(-(t/34.)**2)
    return R*R-1+u


@njit(cache=True, fastmath=True)
def _dist(T, s0, s, x, z, side):
    # side: height above the section centre before any hinge turn. It only picks the dorsal or palmar exponent.
    e = .02; g = _G(T, s0, s, x, z, side)
    a = (_G(T, s0, s+e, x, z, side)-_G(T, s0, s-e, x, z, side))/(2*e); b = (_G(T, s0, s, x+e, z, side)-_G(T, s0, s, x-e, z, side))/(2*e); c = (_G(T, s0, s, x, z+e, side)-_G(T, s0, s, x, z-e, side))/(2*e)
    m = np.sqrt(a*a+b*b+c*c)
    if m < .02: m = .02
    return g/m*2/(1+1/np.sqrt(max(1+g, .05)))         # exact for an ellipse section, good to a few % elsewhere


@njit(cache=True, fastmath=True)
def smin(a, b, k):
    if k < 1e-6: return min(a, b)
    h = max(k-abs(a-b), 0.)/k; return min(a, b)-h*h*h*k/6.


@njit(cache=True, fastmath=True)
def _twist(T, s0, s, x, z):
    t = T[min(max(int((s-s0)/.05), 0), T.shape[0]-1), 8]
    if t == 0.: return x, z
    c = np.cos(t); q = np.sin(t); return c*x-q*z, q*x+c*z


@njit(cache=True, fastmath=True)
def digit(A, S, N, K, s0, T, hinge, X, out):
    """hinge 0: one smoothly curved tube (small bends). hinge 1: rigid bones with true hinge arcs (deep bends)."""
    m = A.shape[0]
    for j in range(X.shape[0]):
        r = 1e9; near = 1e9; cs = cx = cz = py = 0.
        for i in range(m):
            x = A[i, 0, 0]*X[j, 0]+A[i, 0, 1]*X[j, 1]+A[i, 0, 2]*X[j, 2]+A[i, 0, 3]
            y = A[i, 1, 0]*X[j, 0]+A[i, 1, 1]*X[j, 1]+A[i, 1, 2]*X[j, 2]+A[i, 1, 3]
            z = A[i, 2, 0]*X[j, 0]+A[i, 2, 1]*X[j, 1]+A[i, 2, 2]*X[j, 2]+A[i, 2, 3]
            o = 0.; s = S[i]+y
            if y > N[i]: o = y-N[i]; s = S[i]+N[i]
            elif y < 0 and i > 0: o = -y; s = S[i]
            if s < s0: o = s0-s; s = s0
            q = np.sqrt(x*x+z*z+o*o); near = min(near, q)
            a, b = _twist(T, s0, S[i]+y, x, z) if i == 0 else (x, z)      # later bones already carry the roll
            if i == 0: cs, cx, cz = S[0]+y, a, b
            else:
                w = min(max((py-N[i-1]+y)/22.+.5, 0.), 1.); w = w*w*w*(10-15*w+6*w*w)
                cs += w*(S[i]+y-cs); cx += w*(a-cx); cz += w*(b-cz)
            py = y
            if hinge <= 0.: continue
            if q > FAR: r = min(r, q-REACH); continue        # beyond any blend radius a radial bound is enough
            far = q-REACH                                    # the gradient estimate runs short far from a closing tip
            if i == 0: x, z = _twist(T, s0, s, x, z)
            zm = T[min(max(int((s-s0)/.05), 0), T.shape[0]-1), 2]; dz = z-zm; back = min(max(dz/9.+.6, 0.), 1.); back = back*back*(3-2*back)      # only the palm side folds softly
            if o > 0:
                h = np.sqrt(dz*dz+o*o); z = zm+(h if dz > 0 else -h); q = min(abs(dz)/6., 1.); dz += q*q*(3-2*q)*(z-zm-dz)
            r = smin(r, max(_dist(T, s0, s, x, z, dz), far), K[i]*(1-.93*back))
        if near > FAR: out[j] = min(near-REACH, 60.); continue
        if hinge < 1.:
            if cs < s0: q = np.sqrt(cx*cx+cz*cz)+1e-9; o = np.sqrt(q*q+(cs-s0)**2)/q; cx *= o; cz *= o; cs = s0
            v = _dist(T, s0, cs, cx, cz, cz-T[min(max(int((cs-s0)/.05), 0), T.shape[0]-1), 2]); v = max(v, near-REACH); r = v if hinge <= 0. else hinge*r+(1-hinge)*v
        out[j] = min(r, 60.)


@njit(cache=True, fastmath=True)
def palm(PT, arc, X, out):
    n = PT.shape[0]
    for j in range(X.shape[0]):
        f = min(max((X[j, 0]+120)/.5, 0.), len(arc)-1.001); i = int(f); e = arc[i]+(f-i)*(arc[i+1]-arc[i])
        t = min(max((X[j, 1]-18)/62., 0.), 1.); y = X[j, 1]-e*t*t*(3-2*t)
        g = y+40
        v = _dist(PT, 0., g, X[j, 0], X[j, 2], X[j, 2]-PT[min(max(int(g/.05), 0), n-1), 2])
        out[j] = max(min(v, 60.), -30.)


@njit(cache=True, fastmath=True)
def blob(M, ax, n, X, out):
    for j in range(X.shape[0]):
        r = 0.; g = 0.
        q = [M[k, 0]*X[j, 0]+M[k, 1]*X[j, 1]+M[k, 2]*X[j, 2]+M[k, 3] for k in range(3)]
        for k in range(3): r += (abs(q[k])/ax[k])**n
        R = r**(1/n)
        if R < 1e-4: out[j] = -ax.min(); continue
        for k in range(3): g += ((abs(q[k])/ax[k])**(n-1)/ax[k])**2
        g = np.sqrt(g)*r**(1/n-1); out[j] = min((R-1)/max(g, 1e-4), 60.)


@njit(cache=True, fastmath=True)
def _join(V, kf, kp, kt, kw, heel, air, shift, root, X, out):
    """V rows: index middle ring little thumb palm thenar.

    Two closed fingers are cut apart along their mid-surface by a gap of constant width with a rounded floor
    `root` mm above the palm. `shift` moves the cut between a pair towards the first finger (+) by half its value,
    where the other one has less room over its hard parts. A gap that fades to nothing instead ends in a crease thinner than any mesh cell,
    and there the two walls trade places.
    """
    for j in range(V.shape[1]):
        p = V[5, j]; f = V[0, j]; k = kf*min(max((3.-p)/6., 0.), 1.); cut = -9.          # fingers merge softly only inside the palm
        for i in range(1, 4): f = smin(f, V[i, j], k)
        for i in range(3):
            a, b = V[i, j], V[i+1, j]
            if a < 6. and b < 6.: cut = max(cut, .5*(air-abs(a-b+shift[i])))
        b = smin(f, p, kp)
        if cut > -3.: b = -smin(-b, -smin(cut, p-root, .8*air), .35)
        q = min(max((34.-X[j, 1])/26., 0.), 1.)                    # softer where the thumb mound runs into the wrist
        out[j] = smin(b, smin(V[4, j], V[6, j], kt), kw+heel*q*q*(3-2*q))


class Field:
    def __init__(self, p='neutral', tip_profile=None, cfg=None):
        self.b = build(p, tip_profile, cfg); self.p = p

    def parts(self, X):
        X = np.ascontiguousarray(X, float); V = np.empty((7, len(X)))
        for i, d in enumerate(self.b['digits']): digit(*d, X, V[i])
        palm(self.b['palm'], self.b['arc'], X, V[5]); blob(*self.b['thenar'], X, V[6]); return V

    def crowd(self, X):
        """0..1, 1 where two fingers squeeze the knit between them outside the palm."""
        V = self.parts(X); g = np.sort(V[:5], 0)[1]; return sc.smoother((1.9-g)/1.)*sc.smoother((V[5]-.5)/4)

    def __call__(self, X):
        V = self.parts(X); k = self.b['blend']; o = np.empty(V.shape[1]); _join(V, k['finger'], k['palm'], k['thenar'], k['web'], k['heel'], k['air'], np.array(k['shift'], float), k['root'], np.ascontiguousarray(X, float), o); return o
