"""Contour digit metal (v3): split housings, spread bridges, links, pins, screws, and anatomical half-pointy hard tips.

Native handing (wire on -X, gear on +X), link frames as A1: carrier and proximal origin on the MCP axis, middle on
PIP, distal on DIP. +Y distal, +Z dorsal. `s` is distance back from a gear apex, y = -s.
Index, middle and ring are the X mirror of what is built here (adapter.py places them).
Screws are drawn at major diameter less 0.02, taps at major diameter.
"""
from __future__ import annotations
from dataclasses import dataclass
from functools import lru_cache
from math import acos, atan2, cos, hypot, pi, radians, sin, sqrt
from .base import *

# ---- fits and purchased sizes ------------------------------------------------------------------
BORE, SEAT = 8.15, 8.15                # radius round the 16.0 barrel, half gap for the 16.0 ear square
EAR_REAR, EAR_FRONT = 8.8, 7.3         # ear plate, behind the motor face
EAR = 6.7882
BUSH, JOURNAL = 2.25, 1.5              # cheek bush outer radius (dia 4.5 H7), pin radius (dia 3)
WIRE_D, WIRE_AIR = .45, .30            # air is kept for the 0.45 wire (also clears 0.35 tungsten)
LANE = (-8.3, -5.5)
LX = dict(carrier=(-6.2, -6.8), proximal=(-6.2, -7.4), middle=(-6.2, -6.8))   # dorsal, palmar wire X
WHEEL = (-7.95, -5.75)
SHOE_WIRE_Z, SHOE_WIRE_R = 8.65, 5.5   # c0.3 ss045 datum: |Z|=8.65 & R=5.5 are WIRE CENTRE
SHOE, SHOE_R = SHOE_WIRE_Z - WIRE_D / 2, SHOE_WIRE_R - WIRE_D / 2  # contact surface: |Z|=8.425, R=5.275
SCREW_Z, SCREW_S, SUNK = 6.0, 3.7, .15 # cap side screws: |Z|, s - d, head below the face
BRIDGE_TOP, YOKE_IN = 10.6, 10.75
LITTLE_LIMIT = 1588.                   # 5.4 MCP + 7.7 PIP + 7.2 DIP, deg

# ---- c0.2 fingertip side-access tensioner datums (from contour/cable c0.2) ---------------------
TIP_X = (-7.6, -5.7)
TIP_D_EXIT = 36.0                      # dorsal wire exit angle from +Z toward +Y
TIP_P_ANCHOR = 120.0
TIP_GROOVE_R = 0.24                    # accommodates both 0.35 tungsten and 0.45 SS 7x19
BAY = dict(tilt=TIP_D_EXIT, bend_r=4.0, v_turn=5.0, v_wire=9.0, v_screw=11.1,
           x_start=-2.0, slider=(3.2, 4.2, 2.4), plate_x=(4.5, 5.7))
V_SL = (BAY['v_wire'] - 1.1, BAY['v_wire'] - 1.1 + BAY['slider'][1])  # [7.9, 12.1]
Y_SPLIT = 16.2                         # 7075-T6 fork encloses entire c0.2 bay (y=8.55..16.10); PA12 cap distal

# Subtle anatomical lateral lean in local digit frame (side=-1 mirrors X for index/middle/ring)
LATERAL_LEAN_LOCAL = dict(index=-0.25, middle=0.0, ring=0.25, little=-0.30, thumb=0.35)


@dataclass(frozen=True)
class Drive:
    d: float; r: float; rear: float; lane: float; brg: float; lim: tuple; side_lead: bool = False
    @property
    def cavity(self):
        """s where the dia 14 rotor pocket meets the dia 10 H6 bearing seat (no rear lip)."""
        return max(self.d - 2.4, 5.85 + self.brg)


@dataclass(frozen=True)
class Digit:
    name: str; L: tuple; side: int; mcp: Drive; pip: Drive; dip: tuple; r_dip: float; short: bool


def digit(name) -> Digit:
    c = PROFILE['digits'][name]; r = c['r_wire']; short = name == 'little'; lim = PROFILE['limits']
    return Digit(name, tuple(c['lengths']), c['side'],
                 Drive(c['d_mcp'], r[0], 1.6, 8.38, 3.0, tuple(lim['mcp'][name])),
                 Drive(c['d_pip'], r[1], 0. if short else 1.6, 8.1, 2.5 if c['d_pip'] < 10.9 else 3.0, tuple(lim['pip']), short),
                 tuple(lim['dip']), r[2], short)


@dataclass
class Part:
    name: str; link: str; shape: cq.Shape; material: str; process: str; owner: str = 'metal'; note: str = ''


def safe_fillet(wp, selector, r):
    """Apply fillet if valid and single-solid, else fall back cleanly."""
    try:
        out = wp.edges(selector).fillet(r)
        if out.val().isValid() and len(out.val().Solids()) == len(wp.val().Solids()):
            return out
    except Exception:
        pass
    return wp


# ---- wire lanes --------------------------------------------------------------------------------
def _ext_tangent(c1, r1, c2, r2, s):
    dy, dz = c2[0] - c1[0], c2[1] - c1[1]
    dist = hypot(dy, dz)
    ang = atan2(dz, dy) + s * acos(max(-1., min(1., (r1 - r2) / dist)))
    ny, nz = cos(ang), sin(ang)
    return (c1[0] + r1 * ny, c1[1] + r1 * nz), (c2[0] + r2 * ny, c2[1] + r2 * nz)


def _arc_pts(cy, cz, r, p0, p1, n=9):
    """Sample arc on circle (cy, cz, r) from p0 to p1 so straight wire segments stay outside the shoe."""
    a0, a1 = atan2(p0[1] - cz, p0[0] - cy), atan2(p1[1] - cz, p1[0] - cy)
    da = (a1 - a0 + np.pi) % (2 * np.pi) - np.pi
    return [(cy + r * cos(a0 + da * t), cz + r * sin(a0 + da * t)) for t in np.linspace(0, 1, n)]


def wire_path(D: Digit, link, s):
    """(y, z) wire centre line in its link frame. A1 tangents; little rides exact R5.5 centre curve (|Z|=8.65)."""
    L1, L2, _ = D.L; r = D.mcp.r; rs = SHOE_WIRE_R + .02; zs = s * (SHOE_WIRE_Z - SHOE_WIRE_R)
    if link == 'middle': return list(A1.tangent(L2, D.pip.r, D.r_dip, s))
    if link == 'carrier':
        if not D.short: return [(-24., s * r), (0., s * r)]
        ys = -21.0
        p1, p2 = _ext_tangent((ys, zs), rs, (0., 0.), r, s)
        return [(-24., s * r_pivot(D)), *_arc_pts(ys, zs, rs, (ys, s * (SHOE_WIRE_Z + .02)), p1, 7), p2]
    if not D.short: return list(A1.tangent(L1, r, D.pip.r, s))
    ys = 17.52
    a1, a2 = _ext_tangent((0., 0.), r, (ys, zs), rs, s)
    b1, b2 = _ext_tangent((ys, zs), rs, (L1, 0.), D.pip.r, s)
    return [a1, *_arc_pts(ys, zs, rs, a2, b1, 9), b2]


def r_pivot(D): return 8.9


def lane_cut(D, link):
    out = None
    for s in (1, -1):
        q = [(y, z - s * (WIRE_D / 2 + WIRE_AIR)) for y, z in wire_path(D, link, s)]
        if link == 'carrier': q = [(q[0][0] - 60, q[0][1])] + q
        w = cq.Workplane('YZ', origin=(LANE[0], 0, 0)).polyline(q + [(q[-1][0], s * 13), (q[0][0], s * 13)]).close().extrude(LANE[1] - LANE[0])
        out = add(out, w)
    return out


def wires(D, link):
    out = []
    for s, x in zip((1, -1), LX[link]):
        p = [cq.Vector(x, y, z) for y, z in wire_path(D, link, s)]
        out += [cq.Solid.makeCylinder(WIRE_D / 2, (b - a).Length, a, b - a) for a, b in zip(p, p[1:]) if (b - a).Length > 1e-4]
    return cq.Compound.makeCompound(out)


# ---- fasteners ---------------------------------------------------------------------------------
def csk(p, d, L, drive=.45):
    """M1.6 countersunk screw, head face at p, pointing along d. Head 3.0 x 0.8."""
    d = np.array(d, float); p = np.array(p, float)
    return add(rod(p, d, 1.5, .12), cone(p + .12 * d, d, 1.5, .79, .71), rod(p, d, .79, L)).cut(rod(p - .1 * d, d, drive, .55))


def csk_hole(p, d, thru):
    """Seat for csk(): head face at p, open outward."""
    d = np.array(d, float); p = np.array(p, float)
    return add(rod(p - 3 * d, d, 1.56, 3.14), cone(p + .14 * d, d, 1.56, .88, .68), rod(p, d, .88, thru))


def cap_screw(p, d, L):
    """M1.6 socket head screw (ISO 4762), underside of head at p."""
    d = np.array(d, float); p = np.array(p, float)
    return add(rod(p - 1.6 * d, d, 1.5, 1.6), rod(p, d, .79, L)).cut(rod(p - 1.7 * d, d, .86, .9))


def low_head_screw(p, d, L):
    """NBK SNZCXS extra-low-head M1.6 screw (head dia 2.4 x 0.5), underside of head at p."""
    d = np.array(d, float); p = np.array(p, float)
    return add(rod(p - .5 * d, d, 1.2, .5), rod(p, d, .79, L)).cut(rod(p - .6 * d, d, .55, .45))


def corners(): return [(sx * EAR, sz * EAR) for sx in (1, -1) for sz in (1, -1)]
def side_screws(v): return [(sx, sz, (sx * (8.8 - SUNK), -v.d - SCREW_S, sz * SCREW_Z)) for sx in (1, -1) for sz in (1, -1)]


def _ear_low_head(v: Drive, x):
    return v.side_lead and x < 0


def _cut_ear_holes(b, v: Drive):
    y0, sh = -v.d - 19.1 - v.rear, -v.d - EAR_REAR
    for x, z in corners():
        if _ear_low_head(v, x):
            b = b.cut(cyl('Y', .95, sh - 5, sh + 1, (x, 0, z))).cut(cyl('Y', 1.32, y0 - 1, sh - 1.5, (x, 0, z)))
        else:
            b = b.cut(cyl('Y', .95, sh - 6, sh + 1, (x, 0, z))).cut(cyl('Y', 1.6, y0 - 1, sh - 2.5, (x, 0, z)))
    return b


# ---- motor sleeve and front cap ----------------------------------------------------------------
def sleeve(v: Drive, cut_ears=True):
    """Rear body. Motor enters from the front; the ears stop on the shoulder at s = d + 8.8."""
    y0, sh = -v.d - 19.1 - v.rear, -v.d - EAR_REAR
    b = rrect(y0, -v.d + .15).cut(cyl('Y', BORE, y0 - 1, 0)).cut(box(-SEAT, SEAT, sh, 1, -20, 20))
    if cut_ears: b = _cut_ear_holes(b, v)
    for sx, sz, p in side_screws(v): b = b.cut(csk_hole(p, (-sx, 0, 0), 3))
    return b.cut(box(*LANE, -60, 5, v.lane, 20)).cut(box(*LANE, -60, 5, -20, -v.lane))


def shoes(v: Drive, y, y_back=None):
    """Little only: continuous R5.275 cylindrical tangent shoe (|Z|=8.425 for c0.3 ss045 R5.5 centre), anchored to -X tang."""
    out = None; sh = -v.d - EAR_REAR; yb = (sh - 1.6) if y_back is None else y_back
    for s in (1, -1):
        c = cyl('X', SHOE_R, LANE[0] - .5, LANE[1] - .05, (0, y, s * (SHOE - SHOE_R)))
        shoe = c.intersect(box(LANE[0] + .05, LANE[1] - .05, yb, y + .8, *sorted((s * 8.05, s * 8.50))))
        tang_web = c.intersect(box(-8.80, -8.15, yb, y + .8, *sorted((s * 7.2, s * 8.45))))
        tang_join = box(-8.80, -8.15, yb, y + .4, *sorted((s * 7.2, s * 8.05))).intersect(rrect(yb - .1, y + .5)).intersect(c)
        # Anchor shoulder stays strictly inside the R5.275 cylinder -> smooth tangent entry, zero rectangular step
        back = box(LANE[0] + .05, LANE[1] - .05, yb, min(sh, y + .8), *sorted((s * 7.4, s * 8.05))).intersect(c) if yb < sh else None
        out = add(out, add(shoe, tang_web, tang_join, back).cut(cyl('Y', BORE, -60, 5)))
    return out


def cap(v: Drive, pip_keeper=False, wire_leg_relief=False, mcp_lip_hole=None):
    """Bearing nose, both cheeks and four legs that fill the corners the ears passed through.

    Uncut dia 10 H6 bearing seat (no rear lip), dia 14 rotor pocket behind the seat for the dia 12.8 hub+shim.
    Dorsal-only wire retention on the wire-side cheek; no pin or lip at palmar wire exit.
    """
    d = v.d
    b = rrect(-d + .2, -d + 2.4)
    legs = rrect(-d - EAR_FRONT + .1, -d + .2).intersect(box(-8.1, 8.1, -60, 0, -20, 20)).cut(cyl('Y', BORE, -60, 0)).cut(box(-4, 4, -60, 0, -20, 20))
    if wire_leg_relief:
        legs = legs.cut(box(*LANE, -60, -d + .25, 8.0, 20)).cut(box(*LANE, -60, -d + .25, -20, -8.0))
    web = box(-8.8, 8.8, -d + 2.4, -d + 3.4, -5.6, 8.6).edges('|Y and >Z').fillet(2.2).cut(cyl('Y', 6.1, -20, 0))
    b = add(b, legs, web, cyl('Y', 6.2, -d + 2.3, -5.85))
    b = b.cut(cyl('X', v.r + .60, -8.3, -5.45))
    for a, e in (A1.CHEEK_P, A1.CHEEK_N):
        arm = safe_fillet(box(a, e, -d + .2, 0, -2.0, 5.6), '|X', .6)
        b = add(b, arm, cyl('X', 3.6, a, e))
    # Dorsal-only lip / keeper ear on the wire-side cheek (never palmar), aligned to cable c0.2
    ear_y0 = -4.0 if mcp_lip_hole is not None else -3.6
    ear_z = v.r + (2.15 if mcp_lip_hole is not None else (1.45 if pip_keeper else 1.1))
    ear = safe_fillet(box(-9.5, -8.3, ear_y0, 0, 3., ear_z), '|X', .5)
    b = add(b, ear)
    # Rotor pocket dia 14 behind bearing seat, bearing seat dia 10 H6 through to front (no rear lip)
    b = b.cut(cyl('Y', 7.0, -d - 1, -v.cavity))
    if v.cavity > 5.85 + v.brg + .05:
        b = b.cut(cyl('Y', 5.2, -v.cavity - .05, -5.85 - v.brg - .02))
    b = b.cut(cyl('Y', 5.0, -5.85 - v.brg - .03, 0))
    # Cheek bush bores (dia 4.5 H7 for dia 3 plain bush), wheel neutral index hole (dia 1.0)
    b = b.cut(cyl('X', BUSH, -12, 12)).cut(cyl('X', .5, -12, -8.2, (0, -4.05, 0)))
    if pip_keeper:
        b = b.cut(cyl('X', .51, -12, -8.2, (0, -1.0, v.r + .95)))
    if mcp_lip_hole is not None:
        # M1.6 clearance bore for cable c0.2 dorsal hold-down lip screw
        b = b.cut(cyl('X', .85, -12, -8.2, (0, mcp_lip_hole[0], mcp_lip_hole[1])))
    for sx, sz, p in side_screws(v): b = b.cut(rod(p, (-sx, 0, 0), .8, 5)).cut(csk_hole(p, (-sx, 0, 0), .9))
    return b.cut(box(*LANE, -60, -v.d + 2.41, v.lane, 20)).cut(box(*LANE, -60, -v.d + 2.41, -20, -v.lane))


def lip(v):
    """Space kept for the cable owner's dorsal lip on the wire cheek. Reference only."""
    ring = Point(0, 0).buffer(v.r + 1.1, quad_segs=64).difference(Point(0, 0).buffer(v.r + .6, quad_segs=64)).intersection(rect(-2.6, 0, -.2, 20))
    return prism_x(ring, -8.29, LANE[1])


# ---- parent outlines swept in the child frame --------------------------------------------------
def cheek_cut(v: Drive, grow=.4):
    arm = unary_union([rect(-v.d - 8, -2., 0, 5.6), Point(0, 0).buffer(3.6, quad_segs=24)]); lo, hi = v.lim
    wire = unary_union([arm, rect(-4.0, 0, 0, v.r + 2.15)])
    return add(prism_x(swept(arm, lo, hi, grow), 6.6 - grow, 9.4), prism_x(swept(wire, lo, hi, grow), -10, -8.3 + grow))


@lru_cache(None)
def pinion_cut(upto): return A1.pinion_sweep(upto)


@lru_cache(None)
def nose_cut(v: Drive, grow=.45):
    k = cyl('Y', 6.2 + grow, -20, -5.85 + grow); out = None
    for a in np.arange(max(0, v.lim[0]), v.lim[1] + 4.1, 4.): out = add(out, k.rotate((0, 0, 0), (1, 0, 0), float(min(a, v.lim[1] + 1))))
    return out


def dowel_hole(top, grub):
    """Dia 2 cross hole at X -1.6 with an M2.5 tap above it (dorsal entry, through-shaft push-out)."""
    return add(cyl('Z', 1.01, -9, top + 1, (-1.6, 0, 0)), cyl('Z', 1.25, top - grub, top + 1, (-1.6, 0, 0)))


# ---- links -------------------------------------------------------------------------------------
PIVOT = (-6.5, -24.)


def foot_y(D):
    return (-29.5 if D.short else -28.), min(-20.3, -D.mcp.d - EAR_REAR - .1)


def foot_screws(D):
    a, b = foot_y(D); m = 1.65
    return [(4.2, a + m), (4.2, b - m)]


def _spread_fan_cut(D: Digit, s: int, z_in: float, z_out: float, grow: float = 0.55):
    """Exact swept-wire fan relief behind the spread eyelet (y <= -25.9) across the full spread ROM.

    Transforms the actual palm-to-pivot wire from LAYOUT['wires_palm'] into the native carrier frame
    over [lo, hi] spread so neither carrier_body nor bridge_dorsal/palmar clashes during spread deflection.
    """
    strand = 'dorsal' if s > 0 else 'palmar'
    m = np.array(PROFILE['digits'][D.name]['mcp'], float)
    w_pts = LAYOUT['wires_palm'][D.name][strand]
    # Native carrier frame at neutral (origin at MCP, wire on -X via D.side)
    p_drum = np.array([D.side * (w_pts[0][0] - m[0]), w_pts[0][1] - m[1], w_pts[0][2] - m[2]])
    p_piv = np.array([D.side * (w_pts[1][0] - m[0]), w_pts[1][1] - m[1], w_pts[1][2] - m[2]])
    lo, hi = PROFILE['limits']['spread'][D.name]
    px, py = PIVOT
    polys = []
    # Sweep wire segment in native carrier XY as carrier rotates by spread about -Z (world) -> -D.side*spread (native)
    for ang in np.linspace(lo, hi, 13):
        a = radians(D.side * ang)          # inverse rotation of carrier into palm frame
        c, sn = cos(a), sin(a)
        pts2 = []
        for p in (p_drum, p_piv):
            dx, dy = p[0] - px, p[1] - py
            pts2.append((px + c * dx - sn * dy, py + sn * dx + c * dy))
        # Build thin segment polygon and buffer by grow (wire radius 0.225 + air)
        from shapely.geometry import LineString
        polys.append(LineString(pts2).buffer(grow, cap_style=2, quad_segs=6))
    fan = unary_union(polys).intersection(rect(-12.0, -40.0, 2.0, PIVOT[1] - 1.85))
    if fan.is_empty:
        return None
    za, zb = sorted((s * z_in, s * z_out))
    out = None
    for g in (fan.geoms if hasattr(fan, 'geoms') else [fan]):
        g = g.simplify(0.01)
        k = cq.Workplane('XY', origin=(0, 0, za)).polyline(list(g.exterior.coords)[:-1]).close().extrude(zb - za)
        out = k if out is None else out.union(k)
    return out


def carrier(D):
    v = D.mcp; b = sleeve(v, cut_ears=False).cut(lane_cut(D, 'carrier')); y0 = -v.d - 19.1 - v.rear
    if D.short: b = b.union(shoes(v, -21.0, y_back=PIVOT[1] + 2.0))
    b = _cut_ear_holes(b, v)
    for s in (1, -1):
        b = b.cut(box(-9, -5.35, PIVOT[1] - 2, PIVOT[1] + 2, *sorted((s * 7.4, s * 12))))
        b = b.cut(box(-5.02, -3.98, y0 - 1, foot_y(D)[1] + .05, *sorted((s * 7.70, s * 12))))
        # Local spread-deflection wire fan relief behind eyelet (y <= -25.85), preserves motor bore wall
        fan = _spread_fan_cut(D, s, 8.10, 12.0, grow=0.58)
        if fan is not None:
            b = b.cut(fan)
        for x, y in foot_screws(D): b = b.cut(cyl('Z', .8, *sorted((s * 6.5, s * 12)), (x, y, 0)))
    return b


def bridge(D, s):
    """Steel spread bridge, dia 6 journal, keyed and screwed to the carrier. s = +1 dorsal (carries the rod pin)."""
    y0, y1 = foot_y(D); z = lambda a, b: sorted((s * a, s * b))
    foot = safe_fillet(box(2.3, 6.2, y0, y1, *z(8.6, 10.25)), '|Z', .8)
    cap_blk = safe_fillet(box(-8.8, -5.3, -28, -20, *z(9.9, BRIDGE_TOP)), '|Z', .8)
    web = box(-5.31, 2.4, y0, y1, *z(8.6, BRIDGE_TOP)).union(box(-5.31, -1, -28, -20, *z(8.75, BRIDGE_TOP)))
    key = box(-5., -4., y0, y1, *z(7.75, 8.7))
    b = add(cap_blk, web, foot, key, cyl('Z', 3., *z(BRIDGE_TOP - .1, 13.2), (*PIVOT, 0)))
    # Local spread-deflection wire fan relief behind eyelet (stays strictly below cap_blk |Z|>=9.9)
    fan = _spread_fan_cut(D, s, 7.60, 9.65, grow=0.58)
    if fan is not None:
        b = b.cut(fan)
    for x, y in foot_screws(D): b = b.cut(csk_hole((x, y, s * 10.25), (0, 0, -s), 4))
    if s > 0:
        x, y, top = rod_pin(D)
        tab = box(x - 1.5, x + 1.5, *sorted((y, min(max(y, y0 + 1), y1 - 1))), 8.75, BRIDGE_TOP) if not y0 < y < y1 else None
        b = add(b, safe_fillet(tab, '|Z', .6) if tab is not None else None, cyl('Z', 1.5, 8.75, top, (x, y, 0)))
        b = b.cut(cyl('Z', .8, top - 3.5, top + 1, (x, y, 0)))
    return b


def rod_pin(D):
    c = PROFILE['digits'][D.name]; r = LAYOUT['rods'][D.name]; m = c['mcp']
    return D.side * (r['carrier_pin'][0] - m[0]), r['carrier_pin'][1] - m[1], r['z'] + .85 - m[2]


def proximal(D):
    L1, L2, _ = D.L; v = D.pip; mv = lambda s: s.translate((0, L1, 0)); y0 = L1 - v.d - 19.1 - v.rear
    b = mv(sleeve(v, cut_ears=False))
    if D.short:
        end = rrect(4.45, y0 + .5).cut(box(4.4, 9., 4.0, 7.0, -4.1, 4.1))
        y_in = y0 - .02
        neck_end = y0 + .5
    else:
        end = rrect(y0 - 1.9, y0 + 1.3).cut(box(-4.4, 4.4, y0 - 5, y0 + 5, -6.6, 6.6))
        y_in = y0 + 1.3
        neck_end = y_in
    neck = add(cyl('X', 4.2, -5.4, 2.4),
               safe_fillet(box(-5.4, 2.4, -2.6, neck_end, 2.0, 8.3), '|Y', .8),
               safe_fillet(box(2.3, 5.1, -.5, neck_end, 5.95, 8.3), '|Y', .6),
               box(2.3, 5.1, 6.0, neck_end, 3.0, 8.3) if neck_end > 6.5 else None)
    if not D.short: neck = neck.cut(box(-4.4, 4.4, y0 - .5, 60, -6.6, 6.6))
    b = add(b, end, neck)
    if D.short: b = b.cut(box(4.4, 9., 4.0, 7.0, -4.1, 4.1))
    b = b.cut(cyl('X', A1.SHAFT + .01, -9, 9)).cut(cyl('X', 5.75, 2.4, 12)).cut(cyl('Y', BORE, y_in, L1))
    b = b.cut(pinion_cut(D.mcp.lim[1])).cut(nose_cut(D.mcp)).cut(cheek_cut(D.mcp))
    b = b.cut(cyl('X', D.mcp.r + .35 + .3, LANE[0] - .5, -5.45)).cut(lane_cut(D, 'proximal')).cut(box(*LANE, -20, L1, 8.1, 20)).cut(box(*LANE, -20, L1, -20, -8.1))
    if D.short: b = b.union(mv(shoes(v, 17.52 - L1)))
    b = _cut_ear_holes(b.translate((0, -L1, 0)), v).translate((0, L1, 0))
    for x, z in corners():
        if not _ear_low_head(v, x):
            b = b.cut(cyl('Y', 1.6, -12, L1 - v.d - EAR_REAR - 2.5, (x, 0, z)))
        else:
            b = b.cut(cyl('Y', 1.32, -12, L1 - v.d - EAR_REAR - 1.5, (x, 0, z)))
    b = b.cut(dowel_hole(8.3, 3.25))
    for c in _pip_relief(L2): b = b.cut(mv(c))
    return b


def _pip_relief(L2):
    rel = Polygon(A1.MID(L2, .45)); wl = rect(0, -9.0, L2 + 4, -6.6); out = []
    for poly, x in ((rel, (-6., 6.)), (wl, (-8.25, -5.4))):
        out.append(prism_x(unary_union([affinity.rotate(poly, -a, origin=(0, 0)) for a in np.linspace(60, 110, 34)]), *x))
    return out


def mcp_cap(D):
    lip_h = (-1.648, 6.85) if D.short else (-2.493, 10.35)
    b = cap(D.mcp, pip_keeper=False, wire_leg_relief=D.short, mcp_lip_hole=lip_h).cut(lane_cut(D, 'carrier'))
    wl = rect(0, -9.65, 30, -8.2)
    return b.cut(prism_x(unary_union([affinity.rotate(wl, -a, origin=(0, 0)) for a in np.linspace(55, 95, 27)]), -8.25, -5.4))


def pip_cap(D):
    b = cap(D.pip, pip_keeper=True, wire_leg_relief=D.short).cut(lane_cut(D, 'proximal').translate((0, -D.L[0], 0)))
    for c in _pip_relief(D.L[1]): b = b.cut(c)
    return b


def middle(D):
    L2 = D.L[1]
    body = prism_x(Polygon([(0, -1.5), (6.2, -1.5), (9.6, -5.4), (L2 - 6.6, -5.6), (L2 - 3.2, -3.2), (L2, -3.6), (L2, 3.6),
                            (L2 - 3.2, 5.8), (6., 6.8), (0, 4.4)]), -5.4, 5.4)
    body = safe_fillet(body, '|Y', 1.0)
    core = add(cyl('X', 4.4, -5.4, 2.4), body, cyl('X', 3.6, -5.4, 5.4, (0, L2, 0)), cyl('Z', 2.3, 2., 6.8, (-1.6, 0, 0)))
    core = core.cut(pinion_cut(110)).cut(cyl('X', A1.SHAFT + .01, -9, 9)).cut(cyl('X', 6.9, 2.4, 9)).cut(cyl('X', BUSH, -9, 9, (0, L2, 0)))
    return core.cut(dowel_hole(6.8, 2.75))


# ---- V3 anatomical half-pointy hard fingertips (4 fingers + thumb) -----------------------------
def tip_station(L3: float, kind: str, y: float, lean: float = 0.0):
    """Anatomical half-pointy cross-section (z_d, z_p, z_mid, w, x_off, nd) at station y.

    kind: 'finger' (index/middle/ring), 'little', or 'thumb'.
    """
    short = kind == 'little'
    thumb = kind == 'thumb'
    y0 = 12.9 if thumb else 5.8
    y_tip = L3 - 0.65
    t = max(0.0, min(1.0, (y - y0) / max(1.0, y_tip - y0)))
    u = max(0.0, y_tip - y)
    z_apex = 2.60 if thumb else (2.30 if short else 2.80)

    # Dorsal profile: near-straight subtly arched flattened nail sweeping to tiny radiused distal lip
    zd0 = 5.40 if thumb else (5.80 if short else 5.95)
    zd_arch = zd0 + (0.25 if thumb else 0.18) * sin(pi * min(1.0, t / 0.72)) if t < 0.72 else zd0
    drop_len = 6.8 if thumb else (5.2 if short else 6.0)
    if u >= drop_len:
        z_d = zd_arch
    else:
        s = (drop_len - u) / drop_len
        z_d = z_apex + (zd_arch - z_apex) * (1.0 - s ** 2.35) ** 0.58

    # Palmar profile: full proximally, then graceful asymmetric convex upward peel to meet dorsal lip
    zp0 = -6.20 if thumb else (-5.55 if short else -5.80)
    peel_len = 11.8 if thumb else (9.2 if short else 11.2)
    if u >= peel_len:
        z_p = zp0
    else:
        s = (peel_len - u) / peel_len
        z_p = zp0 + (z_apex - zp0) * (1.0 - (1.0 - s ** 1.65) ** 0.78)

    z_mid = z_apex * (t ** 1.8)
    z_mid = max(z_p + 0.25 * (z_d - z_p), min(z_d - 0.25 * (z_d - z_p), z_mid))

    # Plan half-width: gently tapered softly rounded oval (broad nail, >=0.20mm inside glove-v3 limits)
    w0 = 9.40 if thumb else (6.75 if short else 7.20)
    taper_len = 11.5 if thumb else (7.6 if short else 9.2)
    if u >= taper_len:
        w = w0 - (0.50 if thumb else 0.35) * ((y - y0) / max(1.0, (y_tip - taper_len) - y0))
    else:
        w_base = w0 - (0.50 if thumb else 0.35)
        s = (taper_len - u) / taper_len
        w = w_base * (1.0 - s ** 2.25) ** 0.56

    x_off = lean * (max(0.0, (y - (14.0 if thumb else 10.0)) / max(1.0, y_tip - (14.0 if thumb else 10.0))) ** 1.5)
    nd = 2.0 + 0.35 * (1.0 - t ** 2.0)
    return z_d, z_p, z_mid, w, x_off, nd


def _section_wire(y: float, z_d: float, z_p: float, z_mid: float, w: float, x_off: float, nd: float, n_pts: int = 32):
    hd = max(0.18, z_d - z_mid)
    hp = max(0.18, z_mid - z_p)
    w = max(0.35, w)
    pts = []
    for k in range(n_pts):
        th = 2.0 * pi * k / n_pts
        ct, st = cos(th), sin(th)
        if st >= 0.0:
            p = 2.0 / nd
            x = x_off + w * (1.0 if ct >= 0 else -1.0) * (abs(ct) ** p)
            z = z_mid + hd * (st ** p)
        else:
            x = x_off + w * ct
            z = z_mid + hp * st
        pts.append(cq.Vector(x, y, z))
    return cq.Wire.assembleEdges([cq.Edge.makeSpline(pts, periodic=True)])


def _anatomical_loft(L3: float, kind: str, name: str, y0: float = 5.8) -> cq.Workplane:
    y_tip = L3 - 0.65
    lean = LATERAL_LEAN_LOCAL.get(name, 0.0)
    fracs = [0.0, 0.14, 0.28, 0.42, 0.54, 0.65, 0.74, 0.82, 0.88, 0.93, 0.965, 0.988, 0.997]
    wires = []
    for f in fracs:
        y = y0 + f * (y_tip - y0)
        wires.append(_section_wire(y, *tip_station(L3, kind, y, lean), n_pts=32))
    return cq.Workplane(obj=cq.Solid.makeLoft(wires, ruled=False))


def _to_bay(w, r_dip: float):
    """Transform c0.2 bay coordinates into DIP link frame (origin on wheel at TIP_D_EXIT)."""
    a = radians(BAY['tilt'])
    return w.rotate((0, 0, 0), (1, 0, 0), -BAY['tilt']).translate((0.0, r_dip * sin(a), r_dip * cos(a)))


def _c02_bay_cuts(r_dip: float):
    """Real c0.2 internal cable bay cuts (+X side retainer plate seat, R4.0 guide post, transverse slider)."""
    B = BAY; p0, p1 = B['plate_x']; SN = B['slider'][2]
    xc, vc = LX['middle'][0] + B['bend_r'], B['v_turn']
    lead = cyl('Y', .80, -.5, vc + 1.2, (LX['middle'][0], 0, 0))
    post_clear = cyl('Z', B['bend_r'] + .95, -SN / 2 - .05, SN / 2 + .05, (xc, vc, 0)).cut(
        cyl('Z', B['bend_r'] - .45, -SN / 2 - 1, SN / 2 + 1, (xc, vc, 0)))
    post_quad = post_clear.intersect(box(-7.5, xc + .1, vc - .1, vc + B['bend_r'] + 1.1, -3, 3))
    post_groove = cq.Workplane(obj=cq.Solid.makeTorus(B['bend_r'], TIP_GROOVE_R + .05, cq.Vector(xc, vc, 0), cq.Vector(0, 0, 1)))
    slider_cav = box(B['x_start'] - .1, p0 + .05, V_SL[0] - .1, V_SL[1] + .1, -SN / 2 - .08, SN / 2 + .08)
    plate_seat = box(p0, 9.5, V_SL[0] - 1.6, V_SL[1] + 1.6, -SN / 2 - .6, SN / 2 + .6)
    taps = cyl('X', .50, p0 - 2.6, 9.5, (0, V_SL[0] - .9, 0)).union(cyl('X', .50, p0 - 2.6, 9.5, (0, V_SL[1] + .9, 0)))
    return _to_bay(add(lead, post_quad, post_groove, slider_cav, plate_seat, taps), r_dip)


def _c02_hardware(r_dip: float):
    """Reference c0.2 +X side retainer plate, slider, and M1.6 tension screw in DIP link frame."""
    B = BAY; p0, p1 = B['plate_x']; SX, SV, SN = B['slider']; x0 = B['x_start']; vw, vs = B['v_wire'], B['v_screw']
    pl = box(p0, p1, V_SL[0] - 1.5, V_SL[1] + 1.5, -SN / 2 - .5, SN / 2 + .5).edges('|X').fillet(.35)
    pl = pl.cut(cyl('X', .88, p0 - 1, p1 + 1, (0, vs, 0)))
    for v in (V_SL[0] - .9, V_SL[1] + .9):
        pl = pl.cut(cyl('X', .65, p0 - 1, p1 + 1, (0, v, 0))).cut(cyl('X', 1.15, p1 - .55, p1 + 1, (0, v, 0)))
    sl = box(x0, x0 + SX, V_SL[0], V_SL[1], -SN / 2, SN / 2).edges('|X').fillet(.25)
    sl = sl.cut(cyl('X', .25, x0 - .5, x0 + 1.1, (0, vw, 0))).cut(cyl('X', .7, x0 + .8, x0 + SX + .5, (0, vw, 0)))
    sl = sl.cut(cyl('X', .625, x0 - .5, x0 + SX + .5, (0, vs, 0)))
    sc = cyl('X', .79, p1 - 7.8, p1, (0, vs, 0)).union(cyl('X', 1.45, p1, p1 + 1.25, (0, vs, 0)))
    return _to_bay(pl, r_dip), _to_bay(sl, r_dip), _to_bay(sc, r_dip)


def distal(D):
    """7075-T6 DIP fork + anatomical V3 proximal body (y=0..16.2) with full c0.2 +X side-access tensioner bay."""
    kind = 'little' if D.short else 'finger'
    r = D.r_dip; x0, x1 = TIP_X
    loft = _anatomical_loft(D.L[2], kind, D.name, y0=5.8).intersect(box(-20, 20, 5.8, Y_SPLIT, -20, 20))
    arm_n = safe_fillet(box(x0, x1, 0, 9, -3.4, 4.2), '|X', .6)
    arm_p = safe_fillet(box(5.7, 7.4, 0, 9, -3.4, 4.2), '|X', .6)
    b = add(cyl('X', r + .35, x0, x1), cyl('X', 4.6, 5.7, 7.7), arm_n, arm_p, loft)
    # Dorsal-biased keyed tenon for PA12 distal_tip (clears upward palmar peel even on little)
    tenon = safe_fillet(box(-1.8, 1.8, Y_SPLIT - .4, Y_SPLIT + 2.4, -0.4, 2.8), '|Y', .4)
    b = b.union(tenon)
    # Wire grooves on -X anchor wheel (palmar + dorsal)
    for x in LX['middle']:
        b = b.cut(cq.Workplane(obj=cq.Solid.makeTorus(r, TIP_GROOVE_R + .03, cq.Vector(x, 0, 0), cq.Vector(1, 0, 0))))
        b = b.cut(cyl('X', r + .5, x - TIP_GROOVE_R - .03, x + TIP_GROOVE_R + .03).cut(cyl('X', r, x - 1, x + 1)))
    # Real c0.2 side-access tensioner bay & retainer plate pocket
    b = b.cut(_c02_bay_cuts(r))
    # DIP axle bores + M1.6 cross-tap in tenon for distal_tip retention (y=Y_SPLIT+1.55 clears split face)
    b = b.cut(cyl('X', 1.0, -7.7, -5.0)).cut(cyl('X', 1.51, 5.0, 7.0)).cut(cyl('X', 2.35, 6.9, 9.0))
    return b.cut(cyl('X', .80, -0.5, 3.0, (0, Y_SPLIT + 1.55, 1.2)))


def tip(D):
    """PA12-MJF anatomical half-pointy distal cap (y=16.2..L3-0.65), retained by recessed +X M1.6 side screw."""
    kind = 'little' if D.short else 'finger'
    b = _anatomical_loft(D.L[2], kind, D.name, y0=5.8).intersect(box(-20, 20, Y_SPLIT, 40, -20, 20))
    # Socket over dorsal-biased tenon (+0.08 mm slip clearance)
    b = b.cut(box(-1.88, 1.88, Y_SPLIT - .5, Y_SPLIT + 2.48, -0.48, 2.88))
    # +X side M1.6 countersunk screw bore (zero dorsal nail, palmar pulp, or split-face intrusion)
    z_d, z_p, _, w, xo, _ = tip_station(D.L[2], kind, Y_SPLIT + 1.55, LATERAL_LEAN_LOCAL[D.name])
    x_surf = xo + w - 0.55
    b = b.cut(csk_hole((x_surf, Y_SPLIT + 1.55, 1.2), (-1, 0, 0), 5.0))
    return b


def build_thumb_tip() -> list[Part]:
    """V3 anatomical half-pointy thumb distal tip (PA12-MJF), drop-in on unchanged s0.2 thumb_ip_blade."""
    L3 = PROFILE['digits']['thumb']['lengths'][2]
    b = _anatomical_loft(L3, 'thumb', 'thumb', y0=12.9)
    # Exact s0.2 thumb_ip_blade slot (_BLADE_X=(-4.3,5.1), _BLADE_Z=(-2.4,0.8), _BLADE_END=19.8, +0.2 clearance)
    b = b.cut(box(-4.5, 5.3, 12.0, 20.0, -2.55, 0.85))
    # Exact s0.2 M2x5 low-head top screw holes at ((-2.4, 17.0), (3.2, 17.0)), head seat Z=2.60
    for x, y in ((-2.4, 17.0), (3.2, 17.0)):
        b = b.cut(cyl('Z', 1.15, 0.0, 8.0, (x, y, 0))).cut(cyl('Z', 2.05, 2.60, 8.0, (x, y, 0)))
    return [Part('thumb_ip_tip_v3', 'thumb_ip', b.val(), 'PA12-MJF', 'print', 'metal',
                 'V3 anatomical half-pointy thumb tip; drop-in on unchanged s0.2 thumb_ip_blade & 2x M2x5')]


# ---- parts from the other owners, envelopes only ------------------------------------------------
def gear_shaft(upto):
    """Joint gear + shaft envelope: gear end dia 3 H7 6.4..5 M2 to 1.6; wire end dia 3 H7 -8.2..-7 M2 to -4."""
    g = A1.sector(A1.bevel('X', 1.4), upto).union(cyl('X', A1.SHAFT, -8.2, 6.4))
    g = g.cut(cyl('X', 1.51, -9, -7.0)).cut(cyl('X', 1.0, -9, -4.0)).cut(cyl('X', 1.51, 5.0, 9)).cut(cyl('X', 1.0, 1.6, 9))
    return g.cut(cyl('Z', 1.01, -9, 9, (-1.6, 0, 0)))


def journal_pin(sx):
    """dia 3 h6 pin, M2 tail, hex 1.3. Gear side 5..8.8 tail to 2; wire side -9.5..-7 tail to -4.6."""
    out, inn, end = (-9.5, -7.02, -4.6) if sx < 0 else (8.8, 5.02, 2.0)
    p = add(cyl('X', JOURNAL, *sorted((out, inn))), cyl('X', .99, *sorted((inn, end))))
    return p.cut(cyl('X', .75, *sorted((out + sx, out - sx * 1.2))))


def pinion_env(v):
    """Reference pinion, hub (dia 12.8 flange + dia 7.0 stem), and MR106 bearing matching precision25/gears."""
    face = 8.75 if v.brg < 2.9 else 9.25
    p = A1.bevel('Y', .6).union(cyl('Y', 3., -face, -5.5))
    hub = add(cyl('Y', 6.4, -v.d + .2, -v.d + 1.4), cyl('Y', 3.5, -v.d + 1.4, -face - .05))
    ring = cyl('Y', 4.98, -5.85 - v.brg, -5.85).cut(cyl('Y', 3.01, -20, 0))
    return p, hub, ring


def wheel(r): return cyl('X', r + .35, *WHEEL).cut(cyl('X', A1.SHAFT + .03, -10, 0))


def motor_solid(v):
    """J1506 motor envelope with M1.6 ear thread holes cut (matching miter.py motor())."""
    m = add(*A1.motor(-v.d, v.side_lead)); sh = -v.d - EAR_REAR
    for x, z in corners(): m = m.cut(cyl('Y', .8, sh - .1, sh + 1.6, (x, 0, z)))
    return m


# ---- one digit ---------------------------------------------------------------------------------
def drive_parts(D, v, tag, link, child, dy):
    P = []; mv = lambda s: s.translate((0, dy, 0))
    def put(n, l, s, m, pr, o='metal', note=''): P.append(Part(f'{tag}_{n}', l, (mv(s) if l == link else s).val(), m, pr, o, note))
    put('motor', link, motor_solid(v), 'purchased', 'buy', 'purchased')
    pn, hub, ring = pinion_env(v)
    put('pinion', link, pn, 'steel', 'reference', 'gears'); put('hub', link, hub, 'steel', 'reference', 'gears'); put('bearing', link, ring, 'steel', 'buy', 'gears')
    sh = -v.d - EAR_REAR
    for i, (x, z) in enumerate(corners()):
        if _ear_low_head(v, x):
            put(f'ear_screw_{i}', link, low_head_screw((x, sh - 1.5, z), (0, 1, 0), 2.95), 'A2-70 M1.6x3 low-head', 'buy', note='NBK SNZCXS-M1.6-3')
        else:
            put(f'ear_screw_{i}', link, cap_screw((x, sh - 2.5, z), (0, 1, 0), 3.95), 'A2-70 M1.6x4', 'buy', note='ISO 4762')
    for i, (sx, sz, p) in enumerate(side_screws(v)): put(f'cap_screw_{i}', link, csk(p, (-sx, 0, 0), 2.5), 'A2-70 M1.6x2.5', 'buy', note='countersunk')
    for n, sx, a, e in (('n', -1, *A1.CHEEK_N), ('p', 1, *A1.CHEEK_P)):
        put(f'bush_{n}', link, cyl('X', BUSH - .01, a, e).cut(cyl('X', JOURNAL + .01, -20, 20)), 'bronze-PTFE', 'custom-length', note='custom cut from 3 mm ISO 3547')
        put(f'pin_{n}', child, journal_pin(sx), 'hardened steel', 'machine', 'gears')
    put('gear_shaft', child, gear_shaft(v.lim[1]), 'steel', 'reference', 'gears')
    put('wheel', link, wheel(v.r), 'steel', 'reference', 'cable'); put('lip_space', link, lip(v), 'space', 'reference', 'cable')
    top, L = (8.3, 6.) if tag == 'mcp' else (6.8, 5.); lo = -1.
    put('dowel', child, cyl('Z', .995, lo, lo + L, (-1.6, 0, 0)), 'steel dia 2 m6 x %g' % L, 'buy')
    put('dowel_grub', child, cyl('Z', 1.24, lo + L + .05, top - .15, (-1.6, 0, 0)).cut(cyl('Z', .65, top - 1.3, top, (-1.6, 0, 0))), 'A2-70 M2.5x%g grub' % (3 if tag == 'mcp' else 2.5), 'buy')
    return P


def build(name) -> list[Part]:
    D = digit(name); L1, L2, L3 = D.L; P = []
    def put(n, l, s, m, pr, o='metal', note=''): P.append(Part(n, l, s.val() if isinstance(s, cq.Workplane) else s, m, pr, o, note))
    put('carrier_body', 'carrier', carrier(D), '7075-T6', 'machine'); put('mcp_cap', 'carrier', mcp_cap(D), '17-4PH H900', 'machine')
    for s, n in ((1, 'dorsal'), (-1, 'palmar')):
        put(f'bridge_{n}', 'carrier', bridge(D, s), '17-4PH H900', 'machine')
        for i, (x, y) in enumerate(foot_screws(D)): put(f'bridge_{n}_screw_{i}', 'carrier', csk((x, y, s * 10.25), (0, 0, -s), 3), 'A2-70 M1.6x3', 'buy', note='countersunk')
    P += drive_parts(D, D.mcp, 'mcp', 'carrier', 'proximal', 0)
    put('proximal_body', 'proximal', proximal(D), '7075-T6', 'machine'); put('pip_cap', 'proximal', pip_cap(D).translate((0, L1, 0)), '17-4PH H900', 'machine')
    P += drive_parts(D, D.pip, 'pip', 'proximal', 'middle', L1)
    put('middle_body', 'middle', middle(D), '7075-T6', 'machine')
    put('dip_bush', 'middle', cyl('X', BUSH - .01, -5.4, 5.4, (0, L2, 0)).cut(cyl('X', JOURNAL + .01, -9, 9, (0, L2, 0))), 'bronze-PTFE', 'buy', note='two 5 mm ISO 3547')
    put('distal_fork', 'distal', distal(D), '7075-T6', 'machine', note='V3 anatomical fork + c0.2 +X side tensioner bay')
    put('distal_tip', 'distal', tip(D), 'PA12-MJF', 'print', note='V3 anatomical half-pointy cap (y=16.2..L3-0.65)')
    pl, sl, sc = _c02_hardware(D.r_dip)
    put('c02_side_plate', 'distal', pl, '17-4PH H900', 'reference', 'cable', note='c0.2 +X side retainer plate')
    put('c02_slider', 'distal', sl, '17-4PH H900', 'reference', 'cable', note='c0.2 transverse tension slider')
    put('c02_tension_screw', 'distal', sc, 'A2-70 M1.6', 'reference', 'cable', note='c0.2 draw screw X_max=6.95')
    ax = add(cyl('X', JOURNAL, -5.69, 6.9), cyl('X', .99, -7.15, -5.6), cyl('X', 2.3, 6.9, 7.65)).cut(cyl('X', .75, 6.6, 8))
    put('dip_axle', 'distal', ax, '17-4PH H900', 'machine', note='dia 3 g6, M2 thread, head 4.6 x 0.75, hex 1.3')
    kind = 'little' if D.short else 'finger'
    _, _, _, w, xo, _ = tip_station(L3, kind, Y_SPLIT + 1.55, LATERAL_LEAN_LOCAL[D.name])
    x_surf = xo + w - 0.55
    put('tip_screw', 'distal', csk((x_surf, Y_SPLIT + 1.55, 1.2), (-1, 0, 0), max(2.2, x_surf - 0.1)), 'A2-70 M1.6', 'buy', note='+X side tip retention screw')
    for l in ('carrier', 'proximal', 'middle'): put(f'wire_{l}', l, wires(D, l), 'wire', 'reference', 'cable')
    return P
