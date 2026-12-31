"""Wire route from tangents and wheel positions. Plane y,z of each link frame; D = dorsal strand, P = palmar strand.

P in a link is the mirror image of D in z. Headings are degrees above +Y for the D strand.
"""
from math import asin, atan2, cos, degrees, hypot, pi, radians, sin
import numpy as np
import a1_digit as A1
import params as C


def tangent(c0, r0, c1, r1):
    """Outer top tangent of two circles: heading and the two touch points."""
    dy, dz = c1[0] - c0[0], c1[1] - c0[1]
    f = atan2(dz, dy) + asin((r1 - r0)/hypot(dy, dz)); n = (-sin(f), cos(f))
    return f, (c0[0] + r0*n[0], c0[1] + r0*n[1]), (c1[0] + r1*n[0], c1[1] + r1*n[1])


def circles(d):
    """Per link: circles the D strand rides on, first to last. radius 0 is the spread eyelet."""
    r1, r2, r3 = C.radii(d); L1, L2, _ = A1.DIGITS[d]['L']
    car, pro = [((A1.SPREAD_Y, 8.9), 0.)], [((0., 0.), r1)]
    if A1.DIGITS[d].get('short'):                  # shoes over the motor ears, tops where A1 put them
        car.append(((-A1.MCPD[d] - 7., 8.65 - C.SHOE_R), C.SHOE_R)); pro.append(((L1 - A1.DIGITS[d]['pipd'] - 8.05, 8.65 - C.SHOE_R), C.SHOE_R))
    return dict(carrier=car + [((0., 0.), r1)], proximal=pro + [((L1, 0.), r2)], middle=[((0., 0.), r2), ((L2, 0.), r3)])


def runs(d):
    """Pose-independent straight runs of the D strand in each link: list of (heading, start, end)."""
    return {k: [tangent(*a, *b) for a, b in zip(v, v[1:])] for k, v in circles(d).items()}


def turns(d, q):
    """Contact angle in degrees on each wheel. P makes one extra full turn at MCP and PIP."""
    R = runs(d); h = lambda k, i: degrees(R[k][i][0]); _, m, p, t = q
    a1, a2 = h('carrier', -1) - h('proximal', 0), h('proximal', -1) - h('middle', 0)
    return dict(D1=a1 + m, P1=360 + a1 - m, D2=a2 + p, P2=360 + a2 - p, D3=h('middle', -1) + C.TIP_D_EXIT + t,
                P3=C.TIP_P_ANCHOR + h('middle', -1) - t)


def fixed(d):
    """Length of the runs and shoe arcs, one strand, eyelet to fingertip wheel."""
    R = runs(d); K = circles(d); s = 0.
    for k, v in R.items():
        s += sum(hypot(b[0]-a[0], b[1]-a[1]) for _, a, b in v)
        s += sum(K[k][i+1][1]*(v[i][0] - v[i+1][0]) for i in range(len(v)-1))
    return s


def length(d, q, s):
    """Strand length, spread eyelet to fingertip anchor. s = 'D' or 'P'."""
    r = C.radii(d); t = turns(d, q)
    return fixed(d) + sum(r[i]*radians(t[f'{s}{i+1}']) for i in range(3))


def wheel_turn(d, q):
    """Rotation of the MCP wheel in the carrier and the PIP wheel in the first bone, positive in flexion."""
    r1, r2, r3 = C.radii(d); _, m, p, t = q
    return m + (r2*p + r3*t)/r1, p + r3*t/r2


def drum_turn(d, q):
    r1, r2, r3 = C.radii(d); _, m, p, t = q
    return (r1*m + r2*p + r3*t)/C.DRUM_R - degrees(.3*sin(radians(q[0]))/C.DRUM_R)


def cross_half(r): return degrees(C.CROSS_L/r)/2


def margins(d, q, a0):
    """Angle between crossover ends and the wire's touch points: entry and exit on both wheels."""
    r = C.radii(d); t = turns(d, q); w = wheel_turn(d, q); out = []
    for i in (0, 1):
        c = cross_half(r[i]); out += [a0[i] - c - w[i], t[f'P{i+1}'] - a0[i] - c + w[i]]
    return out


def allowed(d, q): return d != 'little' or wheel_turn(d, q)[0] <= C.LITTLE_WHEEL_MAX + 1e-6


def corners(d):
    l = C.limits(d); return [(s, m, p, t) for s in l['spread'] for m in l['mcp'] for p in l['pip'] for t in l['dip']]


def clock(d):
    """Crossover position at neutral, degrees round from the palmar touch point, equal margin both ends."""
    out = []
    for i in (0, 1):
        lo = max(wheel_turn(d, q)[i] for q in corners(d)); lo = min(lo, C.LITTLE_WHEEL_MAX) if d == 'little' and i == 0 else lo; hi = min(turns(d, q)[f'P{i+1}'] + wheel_turn(d, q)[i] for q in corners(d)); out.append((lo + hi)/2)
    return out


def grid(d, n=(3, 9, 9, 7)):
    l = C.limits(d); import itertools
    return [q for q in itertools.product(*(np.linspace(*l[k], m) for k, m in zip(('spread', 'mcp', 'pip', 'dip'), n))) if allowed(d, q)]


def drum_wrap(d, s):
    """Wrap on the drum at neutral, deg, so that DRUM_WRAP_MIN is left at the worst command."""
    t = [drum_turn(d, q) for q in grid(d)]; return C.DRUM_WRAP_MIN + (max(t) if s == 'D' else -min(t))


# --- 3D centreline -------------------------------------------------------------------------------------------
def _pt(x, y, z, s): return (x, y, z if s == 'D' else -z)


def _wheel(r, a, u, x, s, cy=0., cz=0.):
    """Point on a wheel: u degrees past the entry touch point, entry heading a (deg)."""
    t = radians(u - a); return _pt(x, cy + r*sin(t), cz + r*cos(t), s)


def cross_x(u, u0, c):
    """Crossover x: smooth half cosine between the two lanes, u0 centre, c half width."""
    k = min(1, max(0, (u - u0 + c)/(2*c))); return .5 - .5*cos(pi*k)


def centreline(d, q, s, step=6.):
    """Route of one strand at pose q: list of (link, points). Points are link-local; 'digit' is the fixed neutral MCP frame."""
    r1, r2, r3 = C.radii(d); H = runs(d); t = turns(d, q); w = wheel_turn(d, q); a0 = clock(d); dt = drum_turn(d, q); out = []
    x1, xb, x2 = (C.X_D,)*3 if s == 'D' else (C.X_P1, C.X_P2, C.X_P1); deg = lambda k, i: degrees(H[k][i][0])
    def sweep(r, a, u0, u1, xf, cy=0., cz=0., extra=()):
        us = sorted({*np.linspace(u0, u1, max(2, int(abs(u1-u0)/step)+1)), *(e for e in extra if u0 < e < u1)}); return [_wheel(r, a, u, xf(u), s, cy, cz) for u in us]
    # palm: wrap on the drum, then straight to the eyelet
    c, _ = C.drum(d); m = 1 if s == 'D' else -1; E = A1.frames(d, q)['carrier']@[x1, A1.SPREAD_Y, m*8.9, 1]
    f, a, _ = tangent((c[1], m*c[2]), C.DRUM_R, (E[1], m*E[2]), 0.); xg = c[0] + C.drum_groove(d, s)
    wd = drum_wrap(d, s) + (-dt if s == 'D' else dt)
    out.append(('digit', sweep(C.DRUM_R, degrees(f), -wd, 0, lambda u: xg, c[1], m*c[2]) + [tuple(E[:3])]))
    K = circles(d)
    # carrier and first bone. A dorsal strand that would lift off its wheel follows the hold-down lip instead.
    import lips as L
    def wrap(r, i, xin, xout, a, u0=0.):
        if s == 'D': return sweep(r, a, u0, t[f'D{i+1}'], lambda u: xin)
        k = a0[i] - w[i]; c = cross_half(r); return sweep(r, a, 0, t[f'P{i+1}'], lambda u: xin + (xout-xin)*cross_x(u, k, c), extra=np.linspace(k-c, k+c, 17))
    L1, L2, _ = A1.DIGITS[d]['L']; X = (x1, xb, x2); carry = None
    for i, k in enumerate(('carrier', 'proximal')):
        u0 = deg(k, -1) - degrees(carry[0]) if carry and len(H[k]) == 1 else 0.
        bend = q[1+i]; lifted = s == 'D' and t[f'D{i+1}'] < 0; S = L.run(d, i, bend)[1] if lifted else None
        pts = [_pt(X[i], *(carry[1] if carry else H[k][0][1]), s)]
        if len(H[k]) > 1:
            g = K[k][1]; h0 = degrees(carry[0]) if carry else deg(k, 0); h1 = degrees(S[0][0]) if lifted else deg(k, 1); pts += sweep(g[1], h0, 0, h0-h1, lambda u: X[i], *g[0])
        cz = L1*i
        if lifted:
            c, rho = L.lip(d, i); hs = np.linspace(S[0][0], S[1][0], 5); pts += [_pt(X[i], c[0] + rho*sin(h), c[1] - rho*cos(h), s) for h in hs]
            h = radians(bend); y, z = S[1][2][0] - cz, S[1][2][1]; carry = (S[1][0] + h, (y*cos(h) - z*sin(h), y*sin(h) + z*cos(h)))
        else: pts += [(x, y+cz, z) for x, y, z in wrap(C.radii(d)[i], i, X[i], X[i+1], deg(k, -1), u0)]; carry = None
        out.append((k, pts))
    a = deg('middle', 0); n = t[f'{s}3']
    out.append(('middle', [_pt(x2, *(carry[1] if carry else H['middle'][0][1]), s)] + sweep(r3, a, a - degrees(carry[0]) if carry else 0, n, lambda u: x2, L2)))
    if s == 'D': out.append(('distal', bay_path()))
    else: out.append(('distal', tip_stop()[:2]))
    return out


def tip_stop():
    """P stop pocket on the fingertip wheel: lip, stop start, stop end. Direction leans 15 deg inward."""
    a = radians(C.TIP_P_ANCHOR); r = C.TIP_R; y, z = r*sin(a), -r*cos(a); h = a + radians(15); u = (cos(h), sin(h))
    f = lambda k: (C.X_P1, y + k*u[0], z + k*u[1]); return [f(0), f(.8), f(.8 + C.STOP_L)]


def bay_xy(n=13):
    """Side-access tension bay, wire in plan: (v along bay lead-in, x across fingertip toward +X)."""
    B = C.BAY; R = B['bend_r']; vt = B['v_turn']
    # Straight lead-in from DIP wheel exit (v=0, x=X_D) to (v=vt, x=X_D), then 90 deg arc around (vt, X_D + R)
    arc = [(vt + R*sin(t), C.X_D + R*(1 - cos(t))) for t in np.linspace(0, pi/2, n)]
    return [(0., C.X_D)] + arc


def bay_to_tip(x, v, n):
    t = radians(C.BAY['tilt']); return (x, C.TIP_R*sin(t) + v*cos(t) + n*sin(t), C.TIP_R*cos(t) - v*sin(t) + n*cos(t))


def bay_path(slide=None):
    B = C.BAY; x0 = B['x_start'] + (C.TENSION_STROKE/2 if slide is None else slide)
    return [bay_to_tip(x, v, 0) for v, x in bay_xy()] + [bay_to_tip(x0 + .8, B['v_wire'], 0)]


def world(d, q, s, **k):
    """Strand polyline in the neutral MCP frame."""
    F = A1.frames(d, q); F['digit'] = np.eye(4); out = []
    for l, p in centreline(d, q, s, **k):
        P = np.c_[np.array(p, float), np.ones(len(p))]@F[l].T
        for x in P[:, :3]:
            if not out or np.linalg.norm(x - out[-1]) > 3e-2: out.append(x)
    return np.array(out)
