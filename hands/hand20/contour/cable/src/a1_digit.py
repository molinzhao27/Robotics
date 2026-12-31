# PINNED COPY of slim-alternative/src/digit.py (A1), unmodified below this line. sha256 9f1616d5ceb49857c3b9b115ab3380e48fabd43cfc0c9ff0f27d17bf157f6567
"""Slim digit: lengthwise J1506s with miter gears at MCP and PIP, wire loop to DIP only.

Digit frame, mm: origin on the MCP axis, +X to little side, +Y distal, +Z dorsal.
Every link is modelled in its own joint frame (origin on its proximal joint axis).
Gears are pitch cones plus addendum and dedendum, not tooth flanks.
"""
from __future__ import annotations
from dataclasses import dataclass
from math import cos, pi, radians, sin, sqrt
import cadquery as cq
import numpy as np

# personal.json design_skeleton_slim: native lengths and MCP Y,Z on every finger. X is a design choice (21.5 pitch).
# Little: native bones force a 5.4 MCP idler, wire shoes over the ears, a longer MCP pinion and side leads.
PITCH, ROW0 = 21.5, -27.2
DIGITS = dict(
    index=dict(mcp=(ROW0, 92.55, .63), L=(46.06, 25.24, 24.61), pipd=11.0),
    middle=dict(mcp=(ROW0 + PITCH, 94.76, 1.47), L=(49.96, 27.34, 26.19), pipd=11.0),
    ring=dict(mcp=(ROW0 + 2*PITCH, 90.24, 0.), L=(45.78, 25.49, 23.86), pipd=11.0),
    little=dict(mcp=(ROW0 + 3*PITCH, 79.40, -3.68), L=(35.97, 17.77, 21.45), pipd=10.4, short=True))
LIMITS = dict(spread=(-18, 18), mcp=(-5, 95), pip=(0, 110), dip=(0, 80))
SPREAD_Y = -24.; LANE = -6.5              # spread pivot stands in the cable lane
R_MCP = {d: 5.4 if v.get('short') else 8.9 for d, v in DIGITS.items()}
R_PIPD = {d: 7.7 if v.get('short') else 8.3 for d, v in DIGITS.items()}
MCPD = {d: 14.0 if v.get('short') else 11.4 for d, v in DIGITS.items()}
D2 = 11.4                                 # MCP axis to MCP motor output face
R_IDLER, R_PIP, R_DIP, R_DRUM = 8.9, 8.3, 7.2, 9.5    # wire pitch radii at MCP, PIP, DIP, palm motor
WIRE = .54
MOD, Z, FACE = .5, 20, 2.3
RP = MOD*Z/2
SHAFT = 2.8                               # radius of cross shaft between cheeks


def cyl(axis, r, a, b, p=(0, 0, 0)):
    """Solid cylinder on a coordinate axis from a to b, other two coordinates from p."""
    i = 'XYZ'.index(axis); o = list(p); o[i] = a
    d = [0, 0, 0]; d[i] = 1
    return cq.Workplane(obj=cq.Solid.makeCylinder(r, b - a, cq.Vector(*o), cq.Vector(*d)))


def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane('XY').box(x1-x0, y1-y0, z1-z0, centered=False).translate((x0, y0, z0))


def motor(face, side_leads=False):
    """J1506 with output toward +Y at y=face. Ears are the full 16 square (conservative)."""
    c = face - 9.55
    s = cyl('Y', 8., c - 9.55, c + 9.45).union(
        box(-8, 8, c + .75, c + 2.25, -8, 8).intersect(cyl('Y', 10.745, c, c + 3)))
    if side_leads:      # clocked 90 deg, only the +X pad row wired: 0.5 termination + 0.8 wire + 0.2
        s = s.union(box(4.7, 6.2, c - 11.05, c - 9.5, -3.7, 3.7))
    else:
        s = s.union(box(-4., 4., c - 11.55, c - 9.5, -6.3, 6.3))  # shoe 1.2 + flat loom 0.8
    rotor = cyl('Y', 6.7, c + 9.45, c + 9.55)
    return s, rotor


def bevel(axis, back, bore=0.):
    """Miter blank on `axis` with apex at origin, large end at -5 (Y) or +5 (X)."""
    k = 1/sqrt(2); a = MOD*k; b = 1.2*MOD*k; t = FACE*k
    pts = [(RP - t - .1, 0), (RP - t + a*.7, RP - t + a*.7), (RP - a, RP + a), (RP + b + .1, RP - b),
           (RP + back, RP - b), (RP + back, 0)]
    w = cq.Workplane('XY').polyline(pts).close().revolve(360, (0, 0, 0), (1, 0, 0))
    if bore: w = w.cut(cyl('X', bore, -20, 20))
    return w if axis == 'X' else w.rotate((0, 0, 0), (0, 0, 1), -90)


def pinion(d):
    """Pinion, 6 mm bearing journal and flange bolted on five M1.6 taps. d = apex to motor face."""
    p = bevel('Y', .6).union(cyl('Y', 3., -d + 2.0, -5.5)).union(cyl('Y', 6.6, -d, -d + 2.0))
    a = [30, 150, 210, 270, 330]
    heads = cq.Workplane('XY')
    for t in a:
        x, z = 5.1*cos(radians(t)), 5.1*sin(radians(t))
        p = p.cut(cyl('Y', .95, -d - 1, -d + 2.1, (x, 0, z))).cut(cyl('Y', 1.3, -d + 1.45, -d + 2.1, (x, 0, z)))
    return p


def sector(x_axis_gear, upto):
    """Keep only the arc of a joint gear that ever meets its pinion, +-22 deg tooth allowance."""
    lo, hi = -22., upto + 22.
    n = 24; R = 9
    # contact direction in the child frame starts at -Y and walks toward -Z
    pts = [(0, 0)] + [(-R*cos(radians(t)), -R*sin(radians(t))) for t in np.linspace(lo, hi, n)]
    w = cq.Workplane('YZ', origin=(0, 0, 0)).polyline(pts).close().extrude(12)
    return x_axis_gear.intersect(w.union(cyl('X', SHAFT, 0, 12)))


CHEEK_P, CHEEK_N = (6.6, 8.8), (-9.5, -8.3)  # gear side, wire side


def housing(d, rear, lane=8.38, r_wire=None):
    """17.6 wide motor sleeve, bearing nose and two hinge cheeks. Origin at the driven joint."""
    c = -d - 9.55
    y0 = -d - 19.1 - rear
    b = box(-8.8, 8.8, y0, -d + .2, -8.6, 8.6).edges('|Y').fillet(2.2)
    b = b.cut(cyl('Y', 8.15, y0 - 1, c + .8)).cut(box(-8.15, 8.15, c + .75, -d + 1, -8.15, 8.15)
                                               .intersect(cyl('Y', 10.95, -60, 10)))
    for x in (-6.788, 6.788):
        for z in (-6.788, 6.788):            # ear screws from behind, open driver lanes
            b = b.cut(cyl('Y', .95, c - 5, c + 1, (x, 0, z))).cut(cyl('Y', 1.6, y0 - 1, c - 1.75, (x, 0, z)))
    # Nose plate: 6x10x3 ball bearing directly behind the pinion teeth
    nose = box(-8.8, 8.8, -d + .2, -d + 2.4, -8.6, 8.6).edges('|Y').fillet(2.2).cut(cyl('Y', 7., -d, -d + 2.41))
    ne = min(-5.85, -d + 5.55)
    nose = nose.union(cyl('Y', 6.2, -d + 2.4, ne)).cut(cyl('Y', 5.0, -d + 2.2, ne + .05))
    web = box(-8.8, 8.8, -d + 2.4, -d + 3.4, -5.6, 8.6).edges('|Y and >Z').fillet(2.2).cut(cyl('Y', 6.1, -20, 0))
    cheeks = None
    for a, e in (CHEEK_P, CHEEK_N):
        arm = box(a, e, -d + .2, 0, -2.0, 5.6).union(cyl('X', 3.6, a, e))
        cheeks = arm if cheeks is None else cheeks.union(arm)
    cheeks = cheeks.cut(cyl('X', 1.55, -12, 12))
    s = b.union(nose).union(web).union(cheeks)
    # wire lanes over and under the motor
    for z in (1, -1):
        s = s.cut(box(-8.3, -5.5, -60, 5, lane if z > 0 else -12, 12 if z > 0 else -lane))
    return s.cut(cyl('X', (r_wire or R_IDLER) + .75, CHEEK_N[1] - .01, -5.5))  # idler pocket


def flexed(s, deg):
    return s.rotate((0, 0, 0), (1, 0, 0), -deg)


def pinion_sweep(upto, back=False):
    """Space the parent pinion takes in the child frame over the joint range, 0.35 larger."""
    e = cq.Workplane('XY').polyline([(2.85, 0), (2.85, 4.3), (4.7, 6.05), (6.4, 6.05), (6.4, 0)]).close()\
        .revolve(360, (0, 0, 0), (1, 0, 0)).rotate((0, 0, 0), (0, 0, 1), 180)
    e = e.rotate((0, 0, 0), (0, 0, 1), 90)
    out = None
    for a in np.linspace(-6, upto + 1, 12):
        k = e.rotate((0, 0, 0), (1, 0, 0), a)
        out = k if out is None else out.union(k)
    return out


MID = lambda L2, g=0.: [(5.6 - g, -2.0 - g), (6.2, -2.0 - g), (9.6, -5.6 - g), (L2 + 6, -5.7 - g), (L2 + 6, 9), (5.6 - g, 9)]


def shaft():
    """Cross shaft: 5.6 body between cheeks, 3 mm journals through both."""
    return cyl('X', SHAFT, -8.2, 6.5).union(cyl('X', 1.5, CHEEK_N[0], CHEEK_P[1]))


def tangent(L, r0, r1, s):
    k = (r0 - r1)/L; c = sqrt(1 - k*k); return (r0*k, s*r0*c), (L + r1*k, s*r1*c)


def wire_path(digit, link, s):
    """(y, z) polyline of one wire in its link frame. s=+1 dorsal, -1 palmar."""
    L1, L2, _ = DIGITS[digit]['L']; r = R_MCP[digit]; short = DIGITS[digit].get('short')
    if link == 'middle': return list(tangent(L2, R_PIPD[digit], R_DIP, s))
    if link == 'carrier':
        if not short: return [(SPREAD_Y, s*8.9), (0, s*8.9)]
        g = (-MCPD[digit] - 7.0, 8.65); k = np.arctan2(g[1] - r, -g[0])   # shoe over the ears, then down to the idler
        return [(SPREAD_Y, s*8.9), (g[0], s*g[1]), (r*sin(k), s*r*cos(k))]
    if not short: return list(tangent(L1, r, R_PIPD[digit], s))
    e = L1 - DIGITS[digit]['pipd'] - 8.05; k = np.arctan2(8.65 - r, e); (_, b) = tangent(L1 - e, 8.65, R_PIPD[digit], s)
    return [(-r*sin(k), s*r*cos(k)), (e, s*8.65), (e + b[0], b[1])]


def lane_cut(digit, link):
    """Open slot outward of each wire, 0.13 clear below it."""
    out = None
    for s in (1, -1):
        q = [(y, z - s*.4) for y, z in wire_path(digit, link, s)]
        q = [(q[0][0] - 60*(link == 'carrier'), q[0][1])] + q if link == 'carrier' else q
        w = cq.Workplane('YZ', origin=(-8.3, 0, 0)).polyline(q + [(q[-1][0], s*12), (q[0][0], s*12)]).close().extrude(2.85)
        out = w if out is None else out.union(w)
    return out


def idler(r=R_IDLER):
    w = cyl('X', r + .35, -8.15, -5.7)
    for x in (-6.1, -6.9, -7.7):
        g = cq.Workplane(obj=cq.Solid.makeTorus(r, WIRE/2 + .02, cq.Vector(x, 0, 0), cq.Vector(1, 0, 0)))
        w = w.cut(g)
    return w.cut(cyl('X', SHAFT + .03, -10, 0))


@dataclass
class P:
    name: str; link: str; shape: cq.Shape; color: str


STEEL, GOLD, WHITE, DARK, RED = '#C9CBCA', '#C79A4B', '#F2F1EC', '#3A3F43', '#B5483A'


def build(digit) -> list[P]:
    L1, L2, L3 = DIGITS[digit]['L']; d3 = DIGITS[digit]['pipd']; short = DIGITS[digit].get('short', False); d2, rm = MCPD[digit], R_MCP[digit]
    out = []
    add = lambda n, l, s, c: out.append(P(n, l, s.val() if isinstance(s, cq.Workplane) else s, c))
    # carrier, turns on the palm about (LANE, SPREAD_Y)
    st, ro = motor(-d2)
    add('mcp_motor', 'carrier', st, STEEL); add('mcp_rotor', 'carrier', ro, STEEL)
    add('mcp_pinion', 'carrier', pinion(d2), GOLD)
    car = housing(d2, 1.6, r_wire=rm).cut(lane_cut(digit, 'carrier'))
    for s in (1, -1):                       # spread journals bridge the wire lane
        lo, hi = sorted((s*9.4, s*10.6)); a, b = sorted((s*8.0, s*9.5)); j0, j1 = sorted((s*10.5, s*13.2))
        br = box(-8.8, -1., SPREAD_Y - 4, SPREAD_Y + 4, lo, hi).union(box(-5.3, -1., SPREAD_Y - 4, SPREAD_Y + 4, a, b))
        br = br.union(cyl('Z', 3., j0, j1, (LANE, SPREAD_Y, 0)))
        car = car.union(br.cut(cyl('Y', 8.15, -60, 10)))
    wl = box(-8.25, -5.4, 0, 30, -9.65, -8.2)
    for a in np.linspace(55, 95, 9): car = car.cut(flexed(wl, a))
    add('carrier', 'carrier', car, DARK)
    # proximal
    g = sector(bevel('X', 1.4), 95)
    add('mcp_gear', 'proximal', g.union(shaft()), GOLD)
    st, ro = motor(-d3, short)
    mv = lambda s: s.translate((0, L1, 0))
    add('pip_motor', 'proximal', mv(st), STEEL); add('pip_rotor', 'proximal', mv(ro), STEEL)
    add('pip_pinion', 'proximal', mv(pinion(d3)), GOLD)
    rear = 0. if short else 1.6
    h = mv(housing(d3, rear, 8.1, R_PIPD[digit]))
    y0 = L1 - d3 - 19.1 - rear
    # two dorsal/lateral straps from the sleeve to the MCP shaft, clear of gear and idler
    hub = box(-5.4, 2.6, -2.6, y0 + 6.0, 2.0, 8.3).union(cyl('X', 4.2, -5.4, 2.4)).cut(cyl('X', SHAFT, -9, 9))
    hub = hub.cut(cyl('Y', 8.15, L1 - d3 - 19.1 - .3, 60)).cut(box(-4.4, 4.4, L1 - d3 - 21.6, 60, -6.6, 6.6))
    hub = hub.cut(cyl('X', SHAFT, -9, 9))
    if short: hub = hub.cut(box(-9, 9, 5.5, 60, -9, 8.15).intersect(cyl('Y', 8.15, 5, 60)))
    hub = hub.cut(pinion_sweep(95))
    h = h.cut(lane_cut(digit, 'proximal'))
    if short:                                # MCP nose and bearing pass under the sleeve in deep flexion
        nz = cyl('Y', 6.65, -20, min(-5.85, -d2 + 5.55) + .45)
        for a in np.linspace(50, 96, 12): k = nz.rotate((0, 0, 0), (1, 0, 0), a); h = h.cut(k); hub = hub.cut(k)
    rel = cq.Workplane('YZ', origin=(-6., 0, 0)).polyline(MID(L2, .45)).close().extrude(12.)
    wl = box(-8.25, -5.4, 0, L2 + 4, -9.0, -6.6)
    for a in np.linspace(60, 110, 11):
        h = h.cut(mv(flexed(rel, a))).cut(mv(flexed(wl, a)))
    add('proximal_body', 'proximal', h.union(hub), WHITE)
    add('mcp_idler', 'carrier', idler(rm), RED)
    add('pip_idler', 'proximal', mv(idler(R_PIPD[digit])), RED)
    # middle: central tongue on PIP shaft, no motor
    g = sector(bevel('X', 1.4), 110)
    add('pip_gear', 'middle', g.union(shaft()), GOLD)
    core = cyl('X', 4.4, -5.4, 2.4).union(
        cq.Workplane('YZ', origin=(-5.4, 0, 0)).polyline(
            [(0, -1.5), (6.2, -1.5), (9.6, -5.4), (L2 - 6.6, -5.6), (L2 - 3.2, -3.2), (L2, -3.6), (L2, 3.6),
             (L2 - 3.2, 5.8), (6., 6.8), (0, 4.4)]).close().extrude(10.8))
    core = core.union(cyl('X', 3.6, -5.4, 5.4, (0, L2, 0)))
    core = core.cut(pinion_sweep(110)).cut(cyl('X', SHAFT, -9, 9)).cut(cyl('X', 6.9, 2.4, 9)).cut(cyl('X', 1.55, -9, 9, (0, L2, 0)))
    add('middle_body', 'middle', core, WHITE)
    # distal: fork outside the tongue, wire drum is its -X cheek
    dr = cyl('X', R_DIP + .35, -8.1, -5.7)
    for x in (-6.2, -7.6):
        dr = dr.cut(cq.Workplane(obj=cq.Solid.makeTorus(R_DIP, WIRE/2 + .02, cq.Vector(x, 0, 0), cq.Vector(1, 0, 0))))
    fork = dr.union(cyl('X', 4.6, 5.7, 7.7)).union(cyl('X', 1.5, -8.1, 7.7))
    tip = None
    for y0, y1, w0, w1, z0, z1 in ((5.8, L3 - 7, 7.4, 7.0, 5.9, 5.6), (L3 - 7, L3 - 2, 7.0, 4.2, 5.6, 3.0)):
        f = cq.Workplane('XZ', origin=(0, y0, 0)).ellipse(w0, z0).workplane(offset=-(y1 - y0)).ellipse(w1, z1).loft(combine=True)
        tip = f if tip is None else tip.union(f)
    arms = box(-7.4, -5.7, 0, 9, -3.4, 4.2).union(box(5.7, 7.4, 0, 9, -3.4, 4.2))
    add('distal', 'distal', fork.union(tip).union(arms), WHITE)
    # straight wire runs, one compound per carrying link
    def run(a, b):
        a, b = cq.Vector(*a), cq.Vector(*b); return cq.Solid.makeCylinder(WIRE/2, (b - a).Length, a, b - a)
    lanes = dict(carrier=((1, LANE + .4, -6.1), (-1, LANE - .4, -6.9)), proximal=((1, -6.1, -6.1), (-1, -7.7, -6.9)),
                 middle=((1, -6.1, -6.2), (-1, -7.7, -7.6)))
    for link, ln in lanes.items():
        w = []
        for sg, x0, x1 in ln:
            p = wire_path(digit, link, sg); xs = np.interp([v[0] for v in p], [p[0][0], p[-1][0]], [x0, x1])
            pts = [(float(x), float(y), float(z)) for x, (y, z) in zip(xs, p)]; w += [run(u, v) for u, v in zip(pts, pts[1:])]
        add('wire_' + link, link, cq.Compound.makeCompound(w), RED)
    return out


def rot(axis, deg):
    c, s = cos(radians(deg)), sin(radians(deg)); T = np.eye(4)
    if axis == '-X': T[1:3, 1:3] = [[c, s], [-s, c]]
    else: T[:2, :2] = [[c, s], [-s, c]]     # about -Z, positive toward little
    return T


def tr(x, y, z):
    T = np.eye(4); T[:3, 3] = x, y, z; return T


def frames(digit, q):
    """link -> 4x4 in the digit frame (MCP neutral at the origin). q = spread, mcp, pip, dip deg."""
    L1, L2, _ = DIGITS[digit]['L']
    C = tr(LANE, SPREAD_Y, 0) @ rot('-Z', q[0]) @ tr(-LANE, -SPREAD_Y, 0)
    A = C @ rot('-X', q[1]); B = A @ tr(0, L1, 0) @ rot('-X', q[2]); D = B @ tr(0, L2, 0) @ rot('-X', q[3])
    return dict(carrier=C, proximal=A, middle=B, distal=D)


def tip(digit, q):
    return (tr(*DIGITS[digit]['mcp']) @ frames(digit, q)['distal'] @ [0, DIGITS[digit]['L'][2], 0, 1])[:3]
