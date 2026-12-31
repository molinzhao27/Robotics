"""Cable drive solids, each in the frame of the link that carries it (wire on local -X)."""
from math import acos, atan2, cos, degrees, pi, radians, sin, sqrt
import numpy as np, cadquery as cq
import a1_digit as A1, params as C, route as R, lips as L
cyl, box, V = A1.cyl, A1.box, cq.Vector


def torus(r, x, m=None, c=(0, 0)):
    m = C.GROOVE_R if m is None else m
    return cq.Workplane(obj=cq.Solid.makeTorus(r, m, V(x, *c), V(1, 0, 0)))
def ring(ri, ro, x0, x1, c=(0, 0)): return cyl('X', ro, x0, x1, (0, *c)).cut(cyl('X', ri, x0-1, x1+1, (0, *c)))


def tube(pts, r):
    """Exact positive-volume round sweep along polyline points (cylinders + joint spheres)."""
    p = [V(*map(float, q)) for q in pts]
    out = []
    for i, (a, b) in enumerate(zip(p, p[1:])):
        d = b - a
        L = d.Length
        if L < 1e-4:
            continue
        out.append(cq.Solid.makeCylinder(r, L, a, d))
        if i > 0:
            out.append(cq.Solid.makeSphere(r, a))
    return out


# --- wheels --------------------------------------------------------------------------------------------------
def crossover(d, i, dr=0.):
    """Crossover centreline on wheel i in the joint frame at neutral."""
    r = C.radii(d)[i]; k = ('carrier', 'proximal')[i]; a = degrees(R.runs(d)[k][-1][0]); a0 = R.clock(d)[i]; c = R.cross_half(r)
    xi, xo = ((C.X_P1, C.X_P2), (C.X_P2, C.X_P1))[i]
    return [R._wheel(r+dr, a, u, xi + (xo-xi)*R.cross_x(u, a0, c), 'P') for u in np.linspace(a0-c, a0+c, 17)]


def _crossover_cutter(d, i):
    """Clean single-solid U-slot cutter for the S-crossover groove (radial depth from r-GROOVE_R to r+RIM+0.3)."""
    pts = [V(*map(float, q)) for q in crossover(d, i, 0.)]
    path = cq.Wire.assembleEdges([cq.Edge.makeSpline(pts)])
    # Sweep a U-slot profile (semicircle of radius GROOVE_R at bottom + straight walls outward to r+RIM+0.35)
    p0 = pts[0]
    t0 = path.tangentAt(0).normalized()
    # Radial outward direction at p0 (in YZ plane)
    rad = V(0, p0.y, p0.z).normalized()
    side_v = t0.cross(rad).normalized()
    rad = side_v.cross(t0).normalized()
    g = C.GROOVE_R
    h_out = C.RIM + 0.35
    pln = cq.Plane(origin=p0, xDir=side_v, normal=t0)
    # Profile in (side_v, rad): bottom semicircle at rad=-g..0, walls up to rad=h_out
    prof = (
        cq.Workplane(pln)
        .moveTo(-g, h_out)
        .lineTo(-g, 0)
        .threePointArc((0, -g), (g, 0))
        .lineTo(g, h_out)
        .close()
        .val()
    )
    return cq.Workplane(obj=cq.Solid.sweep(prof, [], path, True, True))


def wheel(d, i):
    r = C.radii(d)[i]; x0, x1 = C.WHEEL_X; xs = (C.X_P1 + C.X_D)/2
    w = cyl('X', r + C.RIM, x0, xs).union(cyl('X', r + C.D_RIM, xs, x1)).cut(torus(r, C.X_D))
    for x in (C.X_P1, C.X_P2):
        # Single clean U-groove revolve cut (avoids tangent-seam B-rep fault between separate torus and ring cuts)
        g = C.GROOVE_R
        prof = (
            cq.Workplane('XY')
            .moveTo(x - g, r + C.RIM + 0.3)
            .lineTo(x - g, r)
            .threePointArc((x, r - g), (x + g, r))
            .lineTo(x + g, r + C.RIM + 0.3)
            .close()
            .revolve(360, (0, 0, 0), (1, 0, 0))
        )
        w = w.cut(prof)
    w = w.cut(_crossover_cutter(d, i))
    w = w.cut(cyl('X', A1.SHAFT + .03, -10, 0)).cut(cyl('X', .5, -10, 0, (0, -4.05, 0)))
    if r > 7: # lighten: pocket from the cheek side, leaves 0.9 web and a 1.2 rim wall
        w = w.cut(ring(5.1, r - 1.4, x0-1, x0+.9))
    return w


def lip(d):
    """Dorsal hold-down at the MCP, screwed to the wire-side cheek. Carrier frame."""
    c, rho = L.lip(d, 0); r = C.radii(d)[0]; q = (0, C.limits(d)['mcp'][0], 0, 0); S = L.run(d, 0, q[1])[1]
    h0, h1 = S[0][0], S[1][0] + radians(3); ys, ye = c[0] + rho*sin(h0), c[0] + rho*sin(h1)
    zb = r + C.RIM + .1; top = r + 2.45; xs = (C.X_P1 + C.X_D)/2
    body = box(C.CHEEK_X[1], xs, ys-2.9, ye+.1, zb, top)
    nose = box(xs, C.WHEEL_X[1]-.05, ys-2.9, ye+.1, r-1, top).intersect(cyl('X', C.LIP_R + C.LIP_CRADLE, -9, 0, (0, *c)))
    nose = nose.cut(torus(rho, C.X_D, C.GROOVE_R, c))
    s = body.union(nose); hole = (0, ys-1.35, r+1.45)
    return s.cut(cyl('X', .625, -9, C.X_D-.35, hole)), hole, (ys-2.9, ye+.1, zb, top)


def keeper_pin(d): return cyl('X', C.KEEPER_D/2, C.CHEEK_X[0], C.WHEEL_X[1], (0, -1., C.radii(d)[1] + C.KEEPER_R))


# --- spread eyelet -------------------------------------------------------------------------------------------
EYE_BOX = (-8.25, -5.35, 7.4, 9.9)


def eyelet(s):
    """Two halves split on the wire, carrier frame. s = 'D' top strand, 'P' palmar strand."""
    x = C.X_D if s == 'D' else C.X_P1; h = C.EYE_HALF; n = 13; ys = np.linspace(-h-.01, h+.01, n)
    prof = [(ys[0], 0.)] + [(y, C.EYE_HOLE + C.EYE_R - sqrt(C.EYE_R**2 - y*y)) for y in ys] + [(ys[-1], 0.)]
    hole = cq.Workplane('YX').moveTo(*prof[0]).lineTo(*prof[1]).spline(prof[2:-1], includeCurrent=True).lineTo(*prof[-1]).close().revolve(360, (0, 0, 0), (1, 0, 0)).translate((x, 0, 8.9))
    b = box(EYE_BOX[0], EYE_BOX[1], -h, h, EYE_BOX[2], EYE_BOX[3]).cut(hole).translate((0, A1.SPREAD_Y, 0))
    parts = [b.intersect(box(-9, -5, -40, 0, 0, 8.9)), b.intersect(box(-9, -5, -40, 0, 8.9, 12))]
    return [p if s == 'D' else p.mirror('XY') for p in parts]


# --- drum ----------------------------------------------------------------------------------------------------
def drum(d):
    """Palm drum in its own centre frame at neutral, motor on +X or -X as laid out."""
    m = C.drum(d)[1]; r = C.DRUM_R; a, b = sorted((m*C.DRUM_X[0], m*C.DRUM_X[1])); w = cyl('X', r + C.RIM, a, b); E = {}
    c0 = C.drum(d)[0]
    for s in 'DP':
        x = C.drum_groove(d, s); w = w.cut(torus(r, x)).cut(ring(r, r+1, x-C.GROOVE_R, x+C.GROOVE_R))
        pts = R.centreline(d, (0, 0, 0, 0), s)[0][1]; p = np.array(pts[0]) - c0; q = np.array(pts[1]) - c0       # anchor and next wound point
        u = p - q; t = np.array([0, *(np.array([[0, -1], [1, 0]])@p[1:])]); t = t/np.linalg.norm(t); t *= np.sign(t@u)
        nrm = -np.array([0, *p[1:]])/np.linalg.norm(p); k = radians(20); v = cos(k)*t + sin(k)*nrm; p[0] = x; chord = 2*r*sin(k)
        cy = lambda rad, l0, l1: cq.Workplane(obj=cq.Solid.makeCylinder(rad, l1-l0, V(*(p + l0*v)), V(*v)))
        w = w.cut(cy(C.STOP_BORE/2, .9, chord+3)).cut(cy(C.WIRE_SLOT_R, -.6, 1.))
        o = np.cross(v, [1, 0, 0]); o *= -np.sign(o@nrm)                                                   # slot side, outward
        for f in np.linspace(0, 2.2, 12): w = w.cut(cq.Workplane(obj=cq.Solid.makeCylinder(C.WIRE_SLOT_R, chord+3.6, V(*(p - .6*v + f*o)), V(*v))))
        E[s] = (p, v)
    for t in (30, 150, 210, 270, 330):
        y, z = 5.1*cos(radians(t)), 5.1*sin(radians(t)); lo, hi = sorted((m*(C.DRUM_X[1]-1.2), m*C.DRUM_X[0]*1.5))
        w = w.cut(cyl('X', .875, -5, 5, (0, y, z))).cut(cyl('X', 1.6, lo, hi, (0, y, z)))
    return w, E


# --- fingertip (serviceable +X side adjuster, unbroken dorsal nail surface) -----------------------------------
def to_bay(w):
    t = C.BAY['tilt']; return w.rotate((0, 0, 0), (1, 0, 0), -t).translate(R.bay_to_tip(0, 0, 0))


SX, SV, SN = C.BAY['slider']
V_SL = (C.BAY['v_wire'] - 1.1, C.BAY['v_wire'] - 1.1 + SV)  # [7.9, 12.1] covers wire (9.0) and M1.6 screw (11.1)


def distal(d):
    """One-piece fingertip: anchor wheel, +X cheek, body, and +X side-access tensioner bay (dorsal nail unbroken)."""
    L3 = A1.DIGITS[d]['L'][2]; r = C.TIP_R; x0, x1 = C.TIP_X; xs = (C.X_P1 + C.X_D)/2; B = C.BAY; tip = None
    for y0, y1, w0, w1, z0, z1 in ((5.8, L3-7, 7.4, 7.0, 5.9, 5.6), (L3-7, L3-2, 7.0, 4.2, 5.6, 3.0)):
        f = cq.Workplane('XZ', origin=(0, y0, 0)).ellipse(w0, z0).workplane(offset=-(y1-y0)).ellipse(w1, z1).loft(combine=True); tip = f if tip is None else tip.union(f)
    b = tip.union(box(x0, x1, 0, 9, -3.4, 4.2)).union(box(5.7, 7.4, 0, 9, -3.4, 4.2))
    b = b.cut(cyl('X', r + .85, -9, xs))                                        # open room for the palmar strand
    # Small -X lead-in shroud from DIP wheel exit into internal guide (stays at X <= -5.0, clear of dorsal nail)
    shroud = box(-6.95, -5.0, -.2, B['v_turn'] + .8, -1.2, 1.1)
    b = b.union(to_bay(shroud)).cut(cyl('X', r + .1, -9, x1)).union(cyl('X', r + C.RIM, x0, x1)).union(cyl('X', 4.6, 5.7, 7.7)).union(cyl('X', 1.5, x0, 7.7))
    # Grooves only where wire can lie: palmar from the bottom to its stop, dorsal over the back to TIP_D_EXIT
    def arc(a0, a1):                                                             # angle from +Z toward +Y
        pts = [(0, 0)] + [(12*sin(radians(a)), 12*cos(radians(a))) for a in np.linspace(a0, a1, 24)]; return cq.Workplane('YZ', origin=(-9, 0, 0)).polyline(pts).close().extrude(9)
    def ugroove(x):
        g = C.GROOVE_R
        return (
            cq.Workplane('XY')
            .moveTo(x - g, r + C.RIM + 0.4)
            .lineTo(x - g, r)
            .threePointArc((x, r - g), (x + g, r))
            .lineTo(x + g, r + C.RIM + 0.4)
            .close()
            .revolve(360, (0, 0, 0), (1, 0, 0))
        )
    b = b.cut(ugroove(C.X_P1).intersect(arc(180-C.TIP_P_ANCHOR, 200))).cut(ugroove(C.X_D).intersect(arc(-98, C.TIP_D_EXIT + 4)))
    a, s0, s1 = map(np.array, R.tip_stop()); u = (s1-s0)/np.linalg.norm(s1-s0)
    slot = lambda rad, p, q: cq.Workplane(obj=cq.Solid.makeCylinder(rad, float(np.linalg.norm(q-p)), V(*p), V(*u)))
    b = b.cut(slot(C.WIRE_SLOT_R, a-.3*u, s1)).cut(slot(C.STOP_BORE/2, s0, s1+.4*u))
    for k in np.linspace(.2, 1.4, 6): b = b.cut(slot(C.WIRE_SLOT_R, a-.3*u+[-k, 0, 0], s1+[-k, 0, 0])).cut(slot(C.STOP_BORE/2, s0+[-k, 0, 0], s1+.4*u+[-k, 0, 0]))
    # Internal side-access tension bay (open ONLY on +X side; dorsal +Z nail roof remains solid and unbroken):
    # 1) Straight lead-in tunnel along v at x=X_D (Ø1.6 allows threading swaged Ø1.3 stop straight in from DIP wheel)
    # 2) Enclosed curved-guide clearance pocket around static R=4.0 guide post at (x=X_D+bend_r, v=v_turn)
    # 3) Transverse slider tunnel open on +X (x_start-0.1 .. plate_x[0]), plus recessed seat for +X side retainer plate
    p0, p1 = B['plate_x']; xc, vc = C.X_D + B['bend_r'], B['v_turn']
    lead = cyl('Y', .80, -.5, vc + 1.2, (C.X_D, 0, 0))
    # Guide cavity: annular channel of radius bend_r +- 0.9 around (xc, vc) in bay XY, leaving the R=bend_r-0.9 post solid
    post_clear = cyl('Z', B['bend_r'] + .95, -SN/2-.05, SN/2+.05, (xc, vc, 0)).cut(cyl('Z', B['bend_r'] - .45, -SN/2-1, SN/2+1, (xc, vc, 0)))
    post_quad = post_clear.intersect(box(-7.5, xc + .1, vc - .1, vc + B['bend_r'] + 1.1, -3, 3))
    # Cut actual wire groove into the static R=bend_r guide post
    post_groove = cq.Workplane(obj=cq.Solid.makeTorus(B['bend_r'], C.GROOVE_R + .05, V(xc, vc, 0), V(0, 0, 1)))
    slider_cav = box(B['x_start'] - .1, p0 + .05, V_SL[0] - .1, V_SL[1] + .1, -SN/2 - .08, SN/2 + .08)
    # Recessed pocket on +X side face for the side retainer plate and hex driver access
    plate_seat = box(p0, 9.5, V_SL[0] - 1.6, V_SL[1] + 1.6, -SN/2 - .6, SN/2 + .6)
    # Two M1.2 tapped holes into fingertip body from +X side (at v=6.9 and v=13.1, n=0) to hold the side retainer plate
    taps = cyl('X', .50, p0 - 2.6, 9.5, (0, V_SL[0] - .9, 0)).union(cyl('X', .50, p0 - 2.6, 9.5, (0, V_SL[1] + .9, 0)))
    b = b.cut(to_bay(lead.union(post_quad).union(post_groove).union(slider_cav).union(plate_seat).union(taps)))
    return b


def slider():
    """Transverse tension slider in bay coordinates at zero slide: stop pocket on v_wire, M1.6 thread on v_screw."""
    B = C.BAY; x0 = B['x_start']; vw, vs = B['v_wire'], B['v_screw']
    s = box(x0, x0 + SX, V_SL[0], V_SL[1], -SN/2, SN/2).edges('|X').fillet(.25)
    # Wire entry hole & swaged stop counterbore along +X at v=vw, plus +n drop-in slot so stop loads cleanly when slider is pulled out +X
    s = s.cut(cyl('X', C.WIRE_SLOT_R, x0 - .5, x0 + 1.1, (0, vw, 0))).cut(cyl('X', C.STOP_BORE/2, x0 + .8, x0 + SX + .5, (0, vw, 0)))
    s = s.cut(box(x0 - .5, x0 + .9, vw - C.WIRE_SLOT_R, vw + C.WIRE_SLOT_R, 0, 3)).cut(box(x0 + .8, x0 + SX + .5, vw - C.STOP_BORE/2, vw + C.STOP_BORE/2, 0, 3))
    # M1.6 tapped hole along X at v=vs
    s = s.cut(cyl('X', .625, x0 - .5, x0 + SX + .5, (0, vs, 0)))
    return s


def tension_screw(length=7.8):
    """M1.6 low-head socket cap screw entering from +X side face through side retainer plate into slider."""
    p1 = C.BAY['plate_x'][1]; vs = C.BAY['v_screw']
    head = cyl('X', 1.45, p1, p1 + 1.25, (0, vs, 0))
    shank = cyl('X', .8, p1 - length, p1, (0, vs, 0))
    hex_sock = cq.Workplane('YZ', origin=(p1 + 1.30, vs, 0)).polygon(6, 1.3/cos(pi/6)).extrude(-.85)
    return shank.union(head).cut(hex_sock)


def side_plate():
    """Removable +X side retainer / thrust plate: holds tension screw, clears hex driver, zero contact with dorsal nail."""
    p0, p1 = C.BAY['plate_x']; vs = C.BAY['v_screw']
    pl = box(p0, p1, V_SL[0] - 1.5, V_SL[1] + 1.5, -SN/2 - .5, SN/2 + .5).edges('|X').fillet(.35)
    # Center clearance bore for M1.6 tension screw (serviceable from +X with hex key without removing plate)
    pl = pl.cut(cyl('X', .88, p0 - 1, p1 + 1, (0, vs, 0)))
    # Two M1.2 clearance + counterbore holes for plate mounting screws
    for v in (V_SL[0] - .9, V_SL[1] + .9):
        pl = pl.cut(cyl('X', .65, p0 - 1, p1 + 1, (0, v, 0))).cut(cyl('X', 1.15, p1 - .55, p1 + 1, (0, v, 0)))
    return pl


def cover():
    """Alias for side_plate() (dorsal nail cover removed; serviceable side retainer on +X)."""
    return side_plate()


def dorsal_dowel(joint):
    """Dorsal-only Ø2 torque dowel in child frame (palmar dowel deleted due to clash, per contour-gears.md)."""
    z0, z1 = C.DOWEL_MCP_Z if joint == 'mcp' else C.DOWEL_PIP_Z
    return cyl('Z', C.DOWEL_D/2, z0, z1, (C.DOWEL_X, 0., 0.))


def stop(p, v):
    """Swaged end stop, axis from p along v."""
    return cq.Workplane(obj=cq.Solid.makeCylinder(C.STOP_D/2, C.STOP_L, V(*map(float, p)), V(*map(float, v))))
