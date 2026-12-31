"""Parametric 1:1 90 degree straight miter drive for a lengthwise J1506 (HAND20 Contour).

Joint frame, mm: origin = common gear apex, +X = joint axis toward the gear-side cheek, motor on -Y.
`s` is distance from the apex along a gear's own axis (s = -y for the pinion, s = x for the joint gear).
Teeth are exact spherical involutes in standard full-depth taper: every flank is a cone through the apex,
so any plane s = const holds the same outline scaled by s. No crown and no tip relief are modelled.
Threads are plain cylinders at nominal diameter.
"""
from __future__ import annotations
from dataclasses import dataclass
from math import acos, asin, atan, atan2, ceil, cos, degrees, floor, hypot, pi, radians, sin, sqrt, tan
import cadquery as cq
import numpy as np

# --- gear data
M, Z, ALPHA = .5, 20, radians(20)
HA, HF = 1., 1.25                     # addendum, dedendum in modules at the heel
JN = .030                             # normal backlash at the heel, both gears at nominal mounting distance
RHO = .10                             # root fillet at the heel
TOE = 3.28                            # flat toe face, distance from the apex
RP = M*Z/2; RE = RP*sqrt(2); DP = pi/4
DA, DF = DP + atan(HA*M/RE), DP - atan(HF*M/RE)
DB = asin(cos(ALPHA)*sin(DP))         # base cone
PITCH = 2*pi/Z

# --- stack, s values
BRG = (6., 10.)                       # MR106 bore, OD
BRG_S0 = 5.85
SHIM_P, SHIM_G = .20, .20             # nominal shims: rotor to hub, joint gear to cheek
HUB_GRIP = 1.2                        # hub under each rotor screw head
HIRTH = dict(n=12, ro=2.95, ri=1.5, crest=.28, root=.38)
SHAFT, NECK, PIN, DOWEL = 2.8, 2.3, 1.5, 1.0   # radii: joint shaft, its neck, journal pin, torque dowel
ENDS = ((PIN, 5., 8.), (1., 1.6, 6.), (PIN, -9., -7.), (1., -8., -4.))   # shaft end bores: Ø3 register, M2 (r, x0, x1)
GEAR_BACK, CHEEK = 6.40, 6.60
FLANGE, ROTOR_PCR = 6.4, 5.1          # 6.4: A1's cheek root stands at 6.6 inside the rotor pocket
ROTOR_DEG = (30, 150, 210, 270, 330)

# --- the eight joints: d = apex to motor output face (A1), flexion limits, side (-1 = X mirror of native little), bearing width
JOINTS = {
    'index_mcp': dict(d=11.4, lim=(-5, 95), side=-1), 'index_pip': dict(d=11.0, lim=(0, 110), side=-1),
    'middle_mcp': dict(d=11.4, lim=(-5, 95), side=-1), 'middle_pip': dict(d=11.0, lim=(0, 110), side=-1),
    'ring_mcp': dict(d=11.4, lim=(-5, 95), side=-1), 'ring_pip': dict(d=11.0, lim=(0, 110), side=-1),
    'little_mcp': dict(d=14.0, lim=(-5, 87), side=1), 'little_pip': dict(d=10.4, lim=(0, 110), side=1, brg=2.5, face=8.75)}
for _j in JOINTS.values(): _j.setdefault('brg', 3.0); _j.setdefault('face', 9.25)


# ------------------------------------------------------------------ tooth outline
def roll(delta):
    """Azimuth swept by a spherical involute from its base cone to cone angle delta."""
    return acos(min(1., cos(delta)/cos(DB)))/sin(DB) - acos(min(1., tan(DB)/tan(delta)))


def half_angle(delta, jn=JN):
    """Half tooth azimuth at cone angle delta. Each of the four flanks in mesh gives up jn/4."""
    return PITCH/4 + roll(DP) - roll(max(delta, DB)) - jn/4/(RE*sin(DB))


def outline(jn=JN, rho=RHO):
    """Half tooth at s = 1, tooth centre on azimuth 0: flank points (r, azimuth) and fillet construction."""
    rf, rb, rh = tan(DF), tan(DB), rho/RP
    rc = sqrt((rf + rh)**2 - rh**2)              # fillet meets the radial line here
    assert rc <= rb, 'fillet would cut into the involute'
    u = np.linspace(0, 1, 15)**1.6
    flank = [(tan(d), half_angle(d, jn)) for d in DB + (DA - DB)*u]
    hb = half_angle(DB, jn); hr = hb + asin(rh/(rf + rh))
    assert hr < PITCH/2, 'no root land left'
    return dict(rf=rf, rb=rb, ra=tan(DA), rc=rc, rh=rh, hb=hb, hr=hr, flank=flank)


def toothed(s0, s1, jn=JN, rho=RHO):
    """Solid between planes s0 and s1 holding all teeth, gear axis +Z, a tooth centred on +X."""
    o = outline(jn, rho)

    def wire(s):
        P = lambda r, a: cq.Vector(s*r*cos(a), s*r*sin(a), s)
        E = []
        for k in range(Z):
            c = k*PITCH
            for sg in (-1, 1):
                a = lambda x: c + sg*x
                fl = [P(r, a(h)) for r, h in o['flank']]
                line = (P(o['rc'], a(o['hb'])), fl[0])
                cen = P(o['rf'] + o['rh'], a(o['hr'])); foot = P(o['rf'], a(o['hr']))
                mid = (line[0] - cen).normalized() + (foot - cen).normalized()
                mid = cen + mid.normalized()*(o['rh']*s)
                part = [cq.Edge.makeThreePointArc(foot, mid, line[0]), cq.Edge.makeLine(*line), cq.Edge.makeSpline(fl)]
                if sg < 0:
                    E += part
                    ht = o['flank'][-1][1]
                    E.append(cq.Edge.makeThreePointArc(P(o['ra'], c - ht), P(o['ra'], c), P(o['ra'], c + ht)))
                else:
                    E += [cq.Edge.makeSpline(fl[::-1]), cq.Edge.makeLine(line[1], line[0]), cq.Edge.makeThreePointArc(line[0], mid, foot)]
                    E.append(cq.Edge.makeThreePointArc(foot, P(o['rf'], c + PITCH/2), P(o['rf'], c + PITCH - o['hr'])))
        return cq.Wire.assembleEdges(E)
    return cq.Solid.makeLoft([wire(s0), wire(s1)], True)


def revolve(pts):
    """(s, r) outline turned about +Z."""
    return cq.Workplane('XZ').polyline([(r, s) for s, r in pts]).close().revolve(360, (0, 0, 0), (0, 1, 0)).val()


def zcyl(r, a, b, x=0., y=0.):
    return cq.Solid.makeCylinder(r, b - a, cq.Vector(x, y, a))


HEEL = [(RP - HA*M/sqrt(2), RP + HA*M/sqrt(2)), (5.55, 2*RP - 5.55)]


def teeth(jn=JN):
    """Toothed ring between the flat toe and the back cone, clipped to the tip cone."""
    blank = revolve([(TOE, 0), (TOE, TOE*tan(DA)), *HEEL, (5.55, 0)])
    return toothed(TOE - .2, 5.75, jn).intersect(blank)


# gear-local (+Z axis, tooth on +X) to joint frame
def to_pinion(shape):
    """Axis +Z -> -Y, tooth azimuth 0 -> +X (a pinion tooth points at the joint gear when q = 0)."""
    return shape.rotate(cq.Vector(), cq.Vector(1, 0, 0), 90)


def to_gear(shape):
    """Axis +Z -> +X, azimuth 0 -> -Y, azimuth +90 -> -Z (the way contact walks as the joint flexes)."""
    return shape.moved(cq.Location(cq.Plane(origin=(0, 0, 0), xDir=(0, -1, 0), normal=(1, 0, 0))))


# ------------------------------------------------------------------ face coupling
def coupling_cut(sh, side):
    """Twelve V grooves. side=+1 opens toward +s (pinion), -1 opens toward -s (hub). Flanks contain the centre."""
    n, t = HIRTH['n'], tan(radians(30)); h = pi/n/2; c, sn = cos(h), sin(h); L = 4.
    y = lambda a: (L + a*sn*t)/c*sn + a*c*t
    root = -L*sn/c/(sn*sn*t/c + c*t); top = 1.4
    sec = [(L, 0., side*root), (L, y(top), side*top), (L, -y(top), side*top)]
    V = [cq.Vector(*p) for p in sec]; O = cq.Vector()
    tri = lambda *p: cq.Face.makeFromWires(cq.Wire.makePolygon([*p], close=True))
    wedge = cq.Solid.makeSolid(cq.Shell.makeShell([tri(*V), tri(O, V[0], V[1]), tri(O, V[1], V[2]), tri(O, V[2], V[0])]))
    slab = zcyl(5, -HIRTH['root'], 2) if side > 0 else zcyl(5, -2, HIRTH['root'])
    wedge = wedge.intersect(slab)
    out = [wedge.rotate(cq.Vector(), cq.Vector(0, 0, 1), degrees(2*pi/n*(k + (0 if side > 0 else .5)))) for k in range(n)]
    return [w.translate(cq.Vector(0, 0, sh)) for w in out]


# ------------------------------------------------------------------ parts, gear-local axis +Z = s
def pinion_local(j, jn=JN):
    sh = j['face']; seat = sh - 4.55
    body = teeth(jn).fuse(revolve([(5.4, 0), (5.4, 3.5), (BRG_S0, 3.5), (BRG_S0, 3.), (BRG_S0 + j['brg'], 3.),
                                   (BRG_S0 + j['brg'], HIRTH['ro']), (sh + HIRTH['crest'], HIRTH['ro']), (sh + HIRTH['crest'], 0)]))
    body = body.cut(zcyl(1.6, 0, seat), zcyl(1.1, 0, 20), zcyl(HIRTH['ri'], sh - HIRTH['root'], 20), *coupling_cut(sh, 1))
    return body.clean()


def hub_local(j):
    sh, rear = j['face'], j['d'] - SHIM_P; f = rear - HUB_GRIP; b = sh + HIRTH['root']
    pts = [(sh - HIRTH['crest'], 0), (sh - HIRTH['crest'], HIRTH['ro'])]
    pts += [(b, HIRTH['ro']), (b, 3.5), (f, 3.5)] if f > b + .05 else [(f, HIRTH['ro'])]
    h = revolve(pts + [(f, FLANGE), (rear, FLANGE), (rear, 0)])
    h = h.cut(zcyl(HIRTH['ri'], 0, b), zcyl(1.0, 0, 30), *coupling_cut(sh, -1))
    for a in ROTOR_DEG: h = h.cut(zcyl(.95, 0, 30, ROTOR_PCR*cos(radians(a)), ROTOR_PCR*sin(radians(a))))
    return h.clean()


def shim_local(j, t=SHIM_P):
    s = zcyl(FLANGE, j['d'] - t, j['d']).cut(zcyl(2.3, 0, 30))
    for a in ROTOR_DEG: s = s.cut(zcyl(.95, 0, 30, ROTOR_PCR*cos(radians(a)), ROTOR_PCR*sin(radians(a))))
    return s


def screws_local(j):
    """NBK SNZCXS extra low head: five M1.6x3 (head 2.4 x 0.5) and one M2x6 (head 3.0 x 0.6)."""
    f = j['d'] - SHIM_P - HUB_GRIP; seat = j['face'] - 4.55; out = []
    for a in ROTOR_DEG:
        x, y = ROTOR_PCR*cos(radians(a)), ROTOR_PCR*sin(radians(a))
        out.append(zcyl(1.2, f - .5, f, x, y).fuse(zcyl(.8, f, f + 3., x, y)))
    return cq.Compound.makeCompound(out), zcyl(1.5, seat - .6, seat).fuse(zcyl(1., seat, seat + 6.))


def bearing_local(j):
    """Envelope only: two rings with an open gap, NSK MR106 size."""
    a, b = BRG_S0, BRG_S0 + j['brg']
    return cq.Compound.makeCompound([zcyl(3.5, a, b).cut(zcyl(3., a, b)), zcyl(5., a, b).cut(zcyl(4.65, a, b))])


def action_half():
    """Largest tooth-centre azimuth from the pitch line at which that tooth can still carry load (either flank)."""
    # On the unit sphere contact runs along the base-tangent great circle from one tip cone to the other.
    e = lambda d: acos(cos(d)/cos(DB))
    return (e(DA) - e(DP))/sin(DB) + PITCH/4


def tooth_numbers(lim, spare=0.):
    """Joint gear teeth sit at (k + 1/2) pitch, contact azimuth equals the flexion angle."""
    a = degrees(action_half()) + spare; p = 360/Z
    return range(ceil((lim[0] - a)/p - .5), floor((lim[1] + a)/p - .5) + 1)


def joint_gear_local(j, jn=JN, spare=0.):
    ks = tooth_numbers(j['lim'], spare)
    ring = teeth(jn).rotate(cq.Vector(), cq.Vector(0, 0, 1), 180/Z)
    ring = ring.fuse(revolve([(5.4, 0), (5.4, 2*RP - 5.55), (6.3, 2*RP - 5.55), (6.3, 3.), (GEAR_BACK, 3.), (GEAR_BACK, 0)]))
    lo, hi = radians(ks[0]*360/Z), radians((ks[-1] + 1)*360/Z)     # cut through tooth spaces, never through a tooth
    arc = [(12*cos(a), 12*sin(a)) for a in np.linspace(lo, hi, 20)]
    keep = cq.Workplane('XY').polyline([(0, 0)] + arc).close().extrude(8).val().fuse(zcyl(SHAFT, TOE, 8))
    g = ring.intersect(keep).fuse(zcyl(NECK, 2.45, 4.), zcyl(SHAFT, -8.2, 2.45))
    g = g.cut(*[zcyl(r, a, b) for r, a, b in ENDS])                 # register and M2 at both ends
    # torque dowel, local axes: azimuth 0 = -Y, +90 = -Z, so child +Z is local -Y
    g = g.cut(cq.Solid.makeCylinder(DOWEL, 8., cq.Vector(0, 4., -1.6), cq.Vector(0, -1, 0)))       # through, to push the dowel out
    return g.clean()


def xcyl(r, a, b, y=0., z=0.):
    return cq.Solid.makeCylinder(r, b - a, cq.Vector(a, y, z), cq.Vector(1, 0, 0))


def box(x0, x1, y0, y1, z0, z1):
    return cq.Solid.makeBox(x1 - x0, y1 - y0, z1 - z0, cq.Vector(x0, y0, z0))


@dataclass
class Part:
    name: str; link: str; shape: cq.Shape; color: str; kind: str      # link: parent, rotor or child


STEEL, GOLD, DARK, WHITE, RED = '#C9CBCA', '#C79A4B', '#3A3F43', '#F2F1EC', '#B5483A'


def gear_spec() -> dict:
    """Machine-readable gear and interface datums (mm, degrees) in the native link-local digit frame."""
    return {
        'type': 'straight_bevel_spherical_involute',
        'module_heel_mm': M,
        'teeth': [Z, Z],
        'shaft_angle_deg': 90.0,
        'pressure_angle_deg': round(degrees(ALPHA), 3),
        'addendum_heel_mm': HA * M,
        'dedendum_heel_mm': HF * M,
        'pitch_radius_heel_mm': RP,
        'outer_cone_distance_mm': round(RE, 4),
        'toe_plane_s_mm': TOE,
        'face_width_mm': round(RE - TOE * sqrt(2), 4),
        'normal_backlash_heel_mm': JN,
        'backlash_band_mm': [0.020, 0.040],
        'bearing_bore_od_mm': list(BRG),
        'bearing_front_s_mm': BRG_S0,
        'hub_flange_od_mm': 2 * FLANGE,
        'cheek_inner_x_mm': {'wire': -8.30, 'gear': CHEEK},
        'cheek_outer_x_mm': {'wire': -9.50, 'gear': 8.80},
        'cheek_bush_bore_mm': 4.5,
        'shaft_od_mm': 2 * SHAFT,
        'shaft_neck_od_mm': 2 * NECK,
        'journal_pin_od_mm': 2 * PIN,
        'journal_pin_tail_thread': 'M2',
        'torque_dowel_od_mm': 2 * DOWEL,
        'torque_dowel_x_mm': -1.60,
        'gear_back_x_mm': GEAR_BACK,
        'nominal_shims_mm': {'pinion': SHIM_P, 'gear': SHIM_G},
        'joints': {k: dict(v) for k, v in JOINTS.items()},
    }


def pinion_angle(name: str, q_deg: float, mirror: bool = False) -> float:
    """Signed pinion rotation angle (deg) about joint-frame +Y that meshes with child flexion q_deg about -X.

    In the native digit frame (side=+1, mirror=False), child flexion +q rotates the joint gear by -q about +X
    and rolls the pinion by -q about +Y. Mirroring across YZ (X -> -X, side=-1 when mirror=True) keeps child
    flexion as -q about +X but flips the pinion rolling sign to +q about +Y.
    """
    is_mirrored = bool(mirror) and JOINTS[name]['side'] < 0
    return float(q_deg) if is_mirrored else -float(q_deg)


def _mirror_x(shape: cq.Shape) -> cq.Shape:
    """Mirror a shape across the YZ plane (X -> -X) for side = -1 digits."""
    return shape.mirror("YZ")


def drive(name, jn=JN, mirror=False, exclude=()) -> list[Part]:
    """All drive parts of one joint in the joint frame at q = 0.

    By default (mirror=False) parts are returned in the native digit-drawing frame (+X gear, -X wire),
    matching contour-v01/digit/src/digit.py so callers applying frames.embed(digit) mirror once.
    Pass mirror=True to mirror X directly when JOINTS[name]['side'] == -1 (index, middle, ring).
    Pass exclude=('dowel',) when an external assembler (e.g. metal v4.2) already supplies the torque dowel.
    """
    j = JOINTS[name]; rs, cs = screws_local(j); P = to_pinion
    dowel = cq.Solid.makeCylinder(DOWEL, 6. if name.endswith('mcp') else 5., cq.Vector(-1.6, 0, -1.), cq.Vector(0, 0, 1))
    ring = xcyl(3., GEAR_BACK, CHEEK).cut(xcyl(1.55, 0, 9))
    parts = [Part('pinion', 'rotor', P(pinion_local(j, jn)), GOLD, 'make'), Part('hub', 'rotor', P(hub_local(j)), STEEL, 'make'),
             Part('pinion_shim', 'rotor', P(shim_local(j)), RED, 'make'), Part('rotor_screws', 'rotor', P(rs), DARK, 'buy'),
             Part('centre_screw', 'rotor', P(cs), DARK, 'buy'), Part('bearing', 'rotor', P(bearing_local(j)), STEEL, 'buy'),
             Part('joint_gear', 'child', to_gear(joint_gear_local(j, jn)), GOLD, 'make'), Part('dowel', 'child', dowel, DARK, 'buy'),
             Part('gear_shim', 'child', ring, RED, 'buy'),
             Part('pin_gear', 'child', xcyl(PIN, 5., 8.8).fuse(xcyl(1., 2., 5.)), STEEL, 'make'), Part('pin_wire', 'child', xcyl(PIN, -9.5, -7.).fuse(xcyl(1., -7., -4.6)), STEEL, 'make')]
    if exclude:
        ex = set(exclude)
        parts = [p for p in parts if p.name not in ex]
    if mirror and j['side'] < 0:
        parts = [Part(p.name, p.link, _mirror_x(p.shape), p.color, p.kind) for p in parts]
    return parts


def motor(d):
    """J1506 envelope from the Mosrac drawing as transcribed in actuator.json. Output face at s = d."""
    c = -d - 9.55
    y = lambda r, a, b, x=0., z=0.: cq.Solid.makeCylinder(r, b - a, cq.Vector(x, c + a, z), cq.Vector(0, 1, 0))
    st = y(8., -9.55, 9.45).fuse(box(-8, 8, c + .75, c + 2.25, -8, 8).intersect(y(10.745, .7, 2.3)))
    e = 6.788225
    st = st.cut(*[y(.8, .7, 2.3, a, b) for a in (-e, e) for b in (-e, e)], y(6.75, 7.05, 9.5))
    rot = y(6.7, 7.1, 9.55).cut(*[y(.8, 7.35, 9.6, ROTOR_PCR*cos(radians(a)), ROTOR_PCR*sin(radians(a))) for a in ROTOR_DEG])
    return st, rot


# ------------------------------------------------------------------ bench cassette
def pinion_sweep(lim, gap=.35):
    """Space the pinion takes in the child frame over the joint range, grown by gap."""
    e = revolve([(TOE - gap, 0), (TOE - gap, 3.8), (4.45, 5.75), (5.9, 5.75), (5.9, 0)]).rotate(cq.Vector(), cq.Vector(1, 0, 0), 90)
    out = [e.rotate(cq.Vector(), cq.Vector(1, 0, 0), float(a)) for a in np.linspace(lim[0] - 2, lim[1] + 2, 14)]
    return out[0].fuse(*out[1:])


def cassette(name='index_mcp') -> list[Part]:
    """Bench fixture on the true A1 datums, oversize outside. It does not prove the slim finger housing."""
    j = JOINTS[name]; d = j['d']; W = 13.
    ycyl = lambda r, a, b, x=0., z=0.: cq.Solid.makeCylinder(r, b - a, cq.Vector(x, a, z), cq.Vector(0, 1, 0))
    cap = box(-W, W, -d + .2, -d + 3.4, -W, W).fuse(ycyl(6.2, -d + 2., -BRG_S0),
        box(CHEEK, W, -d + .2, 0, -5, 5), xcyl(5, CHEEK, W), box(-W, -8.3, -d + .2, 0, -5, 5), xcyl(5, -W, -8.3))
    cap = cap.cut(ycyl(5., -30, 0), ycyl(7., -d - 1, -d + 2.2), xcyl(2.25, -20, 20))            # plain bush Ø4.5/Ø3 in each cheek
    blk = box(-W, W, -d - 25, -d + .2, -W, W).cut(ycyl(8.05, -d - 30, 5))
    blk = blk.cut(box(-8.15, 8.15, -d - 8.8, 5, -8.15, 8.15).intersect(ycyl(10.95, -60, 5)))
    for x in (-6.788225, 6.788225):
        for z in (-6.788225, 6.788225):
            blk = blk.cut(ycyl(.95, -d - 12, -d - 8, x, z), ycyl(1.7, -d - 26, -d - 10.4, x, z))
    for x in (-11, 11):
        for z in (-11, 11): cap = cap.cut(ycyl(1.1, -30, 5, x, z)); blk = blk.cut(ycyl(1., -d - 8, 5, x, z))
        cap = cap.cut(ycyl(1., -d - 1, -d + 5, x, -8.)); blk = blk.cut(ycyl(1., -d - 5, 5, x, -8.))
    blk = blk.cut(box(-4, 4, -d - 26, -d - 18, -W - 1, W + 1))            # lead exit
    arm = xcyl(4.4, -8., 2.4).fuse(box(-8., 2.4, 0, 45, 1.2, 6.2))
    arm = arm.cut(pinion_sweep(j['lim']), xcyl(SHAFT, -9, 9), cq.Solid.makeCylinder(DOWEL, 9, cq.Vector(-1.6, 0, -1), cq.Vector(0, 0, 1)),
                  cq.Solid.makeCylinder(1.5, 20, cq.Vector(-2.8, 40, -5), cq.Vector(0, 0, 1)))
    st, ro = motor(d)
    return drive(name) + [Part('cassette_cap', 'parent', cap.clean(), DARK, 'make'), Part('cassette_block', 'parent', blk.clean(), DARK, 'make'),
                          Part('test_arm', 'child', arm.clean(), WHITE, 'make'), Part('motor_stator', 'parent', st, STEEL, 'reference'),
                          Part('motor_rotor', 'rotor', ro, STEEL, 'reference')]


if __name__ == '__main__':
    o = outline(); e = lambda d: acos(cos(d)/cos(DB))
    print('cone deg: tip %.3f pitch %.3f base %.3f root %.3f' % tuple(map(degrees, (DA, DP, DB, DF))))
    print('contact ratio %.3f' % (2*(e(DA) - e(DP))/sin(DB)/PITCH), 'action half-angle %.2f deg' % degrees(action_half()))
    print('at heel s=5: tip land %.3f root land %.3f' % (2*RP*o['ra']*o['flank'][-1][1], 2*RP*o['rf']*(PITCH/2 - o['hr'])))
    for n, j in JOINTS.items(): print(n, j, 'gear teeth', list(tooth_numbers(j['lim'])))
