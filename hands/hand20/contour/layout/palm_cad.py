"""Palm, wrist, yokes, brackets, retained spread linkage, and internal DIP motor wire harnesses (v0.3).
World frame, palm link. Prints: frame, lid. Metal: yokes, brackets, thumb seat, lane guard, tray, spread linkage.
"""
import json, math, sys
import numpy as np, cadquery as cq
from . import frames as F, layout

WALL = 1.5
YBAND = dict(index=58.2, middle=59.2, ring=56.6, little=41.6)  # distal face of each yoke web
PART_Z = 9.4  # v0.3: raised from 8.7 to 9.4 to eliminate wrist corner knife-edges on palm_lid


def cyl(p, d, r, L):
    return cq.Workplane(obj=cq.Solid.makeCylinder(r, L, cq.Vector(*map(float, p)), cq.Vector(*map(float, d))))


def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane('XY').box(x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))


def prism(pts, z0, z1):
    return cq.Workplane('XY', origin=(0, 0, z0)).polyline(pts).close().extrude(z1 - z0)


def wrist(o, y0, y1):
    return cq.Workplane('XZ', origin=(0, y0, 0)).rect(60 - 2 * o, 31 - 2 * o).extrude(-(y1 - y0)).edges('|Y').fillet(7 - o)


def yoke(d):
    """17-4 C-yoke: 1.0 arms on both spread journals, 2.0 web with wire windows, four M2 along Y."""
    pv = F.frames()[f'{d}_spread'][:3, 3]; x, y, z = pv; yw = YBAND[d]; b = None
    for s in (1, -1):
        a, c = sorted((z + s * 10.75, z + s * 11.75))
        arm = box(x - 4, x + 4, yw - 2, y, a, c).union(cyl((x, y, a), (0, 0, 1), 4., 1.)).cut(cyl((x, y, a - 1), (0, 0, 1), 3.03, 3))
        b = arm if b is None else b.union(arm)
    b = b.union(box(x - 4, x + 4, yw - 2, yw, z - 11.75, z + 11.75))
    for s in (1, -1):
        b = b.cut(box(x - 1.6, x + 1.6, yw - 3, yw + 1, *sorted((z + s * 7.6, z + s * 10.75))))
    for sx in (-2.2, 2.2):
        for sz in (-4., 4.):
            b = b.cut(cyl((x + sx, yw - 4, z + sz), (0, 1, 0), 1.1, 6))
    return b


def dip_bracket(d, J):
    """7075 plate behind the ears, four M1.6 from the motor side, tapped foot for two M2 from the palm."""
    M = np.array(J['motors'][f'{d}_dip']['T_palm_motor']); c = M[:3, 3]; s = M[0, 0]; y, z = c[1:]; lo = -12.65
    p = box(*sorted((c[0] + s * .7, c[0] - s * 1.3)), y - 8.2, y + 8.2, lo, z + 8.2).union(
        box(*sorted((c[0] + s * .7, c[0] - s * 7.5)), y - 5., y + 5., lo, z - 8.15))
    p = p.cut(cyl((c[0] - 20, y, z), (1, 0, 0), 8.15, 40))
    for a in (-6.788, 6.788):
        for e in (-6.788, 6.788):
            p = p.cut(cyl((c[0] - 20, y + a, z + e), (1, 0, 0), .9, 40)).cut(cyl((c[0] - s * 1.3, y + a, z + e), (-s, 0, 0), 1.35, 30))
    for e in (-3.2, 3.2):
        p = p.cut(cyl((c[0] - s * 4.6, y + e, lo - 1), (0, 0, 1), .8, 6))
    return p


T_TH = F._BY['thumb_opposition'].origin @ F.T(axis=(0, 1, 0), angle=90.)
LOC = cq.Location(cq.Plane(origin=tuple(T_TH[:3, 3]), xDir=tuple(T_TH[:3, 0]), normal=tuple(T_TH[:3, 2])))
ARM = np.degrees(np.arctan2(-8.66, -20.6))
def beam(x0, x1, r0, r1, w): return box(x0, x1, r0, r1, -w / 2, w / 2).rotate((0, 0, 0), (1, 0, 0), ARM)
def polar(r, off): a = np.radians(ARM); return r * np.cos(a) - off * np.sin(a), r * np.sin(a) + off * np.cos(a)
SEAT_HOLES = [(17.2, -3.), (21.6, 3.)]


def thumb_seat():
    """7075 seat on the back of the thumb ears, beam to the wrist corner, two M2 from the palm side."""
    s = cyl((-3.6, 0, 0), (1, 0, 0), 11.2, 4.3).union(beam(-3.6, -1.7, 0, 25., 11.)).cut(cyl((-20, 0, 0), (1, 0, 0), 8.15, 40))
    for a in (-6.788, 6.788):
        for e in (-6.788, 6.788):
            s = s.cut(cyl((-20, a, e), (1, 0, 0), .9, 40)).cut(cyl((-20, a, e), (1, 0, 0), 1.35, 18.4))
    for r, o in SEAT_HOLES:
        s = s.cut(cyl((-9, *polar(r, o)), (1, 0, 0), 1.1, 20))
    return cq.Workplane(obj=s.val().moved(LOC)).cut(cyl((-23., 9.6, -1.6), (1, 0, 0), 10.3, 10))


def seat_pad():
    p = beam(-11., -3.65, 13.2, 25., 11.)
    for r, o in SEAT_HOLES:
        p = p.cut(cyl((-9.6, *polar(r, o)), (1, 0, 0), 1.6, 20))
    return cq.Workplane(obj=p.val().moved(LOC)).intersect(box(-60, -24.6, -20, 30, -20, 13.8))


OUT = [(-30, -29), (30, -29), (30, -10), (34.3, 0), (34.3, 39.6), (26.6, 39.6), (26.6, 54.6), (17.6, 54.6), (6., 57.2),
       (-4.2, 57.2), (-4.2, 56.8), (-16.3, 56.8), (-16.3, 56.2), (-25.4, 56.2), (-25.4, 46), (-23.4, 40), (-23.4, 21.),
       (-24.3, 20), (-24.3, 1), (-30, -5)]
# v0.3: slightly inset non-tray inner walls to reduce <1.1 mm thin spots without enlarging apertures or clipping board_tray
INN = [(-28.5, -27.5), (28.5, -27.5), (28.5, -9.5), (32.8, -.4), (32.8, 38.), (25.1, 38.), (25.1, 52.8), (17.2, 52.8),
       (5.6, 55.2), (-3., 55.2), (-3., 54.4), (-24.0, 54.4), (-24.0, 46.3), (-21.9, 40.3), (-21.9, 20.4), (-23.1, 19.4),
       (-23.1, -1.2), (-28.5, -7.4)]
POSTS = [(-24., -24.5), (24., -24.5), (5.3, 15.8), (27.1, 24.5)]
TOP_OUT = [(-29, 15.5), (5.5, 15.5), (18, 17.), (60, 17.)]
TOP_IN = [(-29, 13.95), (9.7, 13.95), (16.5, 15.75), (60, 15.75)]


def under(prof):
    return cq.Workplane('YZ', origin=(-60, 0, 0)).polyline([(-29, -20), *prof, (60, -20)]).close().extrude(120)


def envelopes(J, g=.3):
    """Motors, drums and wires grown by g, with their dorsal drop-in shafts."""
    out = []
    for j, e in J['motors'].items():
        M = np.array(e['T_palm_motor']); x, y, z = M[:3, 3]
        if e['output'] == '+Z':
            out += [cyl((x, y, z - 11.55 - g), (0, 0, 1), 8 + g, 60), box(x - 8 - g, x + 8 + g, y - 8 - g, y + 8 + g, z + .75, 60)]
        else:
            s = M[0, 0]; X = sorted((x - s * (11.55 + g), x + s * 9.6))
            out += [cyl((X[0], y, z), (1, 0, 0), 8 + g, X[1] - X[0]), box(*X, y - 8 - g, y + 8 + g, z, 60),
                    box(*sorted((x + s * (.75 - 2.05 - g), x + s * (2.25 + g))), y - 8.2 - g, y + 8.2 + g, -12.65, 60),
                    box(*sorted((x + s * .7, x - s * (7.5 + g))), y - 5 - g, y + 5 + g, -12.65, z)]
    for d, e in J['drums'].items():
        x, y, z = e['centre']
        out += [cyl((x - 1.8 - g, y, z), (1, 0, 0), 9.9 + g, 3.6 + 2 * g), box(x - 1.8 - g, x + 1.8 + g, y - 9.9 - g, y + 9.9 + g, z, 60)]
    for d, w in J['wires_palm'].items():
        for a, b in w.values():
            a, b = np.array(a), np.array(b); u = (b - a) / np.linalg.norm(b - a)
            out.append(cyl(a, u, .225 + g, float(np.linalg.norm(b - a))))
    return out


def outer():
    p = prism(OUT, -14.2, 20).edges('<Z').fillet(1.3).intersect(box(-40, 40, -10, 60, -20, 30))
    t = cq.Workplane('YZ', origin=(-60, 0, 0)).polyline(
        [(-30, -30), (-30, -15.5), (-17, -15.5), (-3, -14.2), (70, -14.2), (70, 40), (-30, 40)]).close().extrude(120)
    return p.union(wrist(0, -29, -3)).intersect(t).intersect(under(TOP_OUT))


def cavity():
    return prism(INN, -12.7, 30).intersect(wrist(WALL, -27.5, -2).union(box(-40, 40, -3, 60, -13, 30))).intersect(under(TOP_IN))


def lid_zone(g=0.):
    """g = fit gap on the lid side."""
    z = box(-60, 60, -30, -4 - g, PART_Z, 40).union(
        cq.Workplane('YZ', origin=(-60, 0, 0)).polyline([*TOP_IN, (60, 40), (-29, 40)]).close().extrude(120))
    for (x, y) in [b for b in F.CONFIG['wrist']['bolt_xz'] if b[1] > 0]:
        z = z.cut(cyl((x, -30, y), (0, 1, 0), 3.6, 10.))
    return z


def swing():
    """Carrier boxes over full spread, 0.5 air."""
    out = []
    for d in F.FINGERS:
        c = F.CONFIG['digits'][d]; px, py = c['side'] * F.CONFIG['spread_pivot_local']['x'], F.CONFIG['spread_pivot_local']['y']
        lo, hi = F.CONFIG['limits']['spread'][d]
        k = box(-10., 10., -c['d_mcp'] - 21.2, 5, -9.1, 9.1).translate((-px, -py, 0))
        for q in np.linspace(lo, hi, 5):
            A = F.frames({f'{d}_spread': q})[f'{d}_spread']
            out.append(cq.Workplane(obj=k.val().moved(cq.Location(cq.Plane(origin=tuple(A[:3, 3]), xDir=tuple(A[:3, 0]), normal=(0, 0, 1))))))
    return out


TRAY_Z = (8.1, 9.1)
TRAY_POSTS = POSTS[:3]
BOARD_HOLES = [(3 + x, -2 + y) for x, y in F.CONFIG['pcb']['holes_xy']]


def tray(J):
    """7075 board tray, 1.0 thick, clamped between frame posts and lid. Board sits on four 0.3 insulating washers."""
    t = box(-19.5, 25.7, -10., 6.3, *TRAY_Z).cut(box(-13., 19., -5.5, 1.5, 0, 20))
    for x, y in TRAY_POSTS[:2]:
        t = t.union(box(*sorted((np.sign(x) * 22.2, np.sign(x) * 26.4)), y, -5., *TRAY_Z)).union(
            box(*sorted((np.sign(x) * 19., np.sign(x) * 26.4)), -10., -5., *TRAY_Z)).union(cyl((x, y, TRAY_Z[0]), (0, 0, 1), 2.3, 1.))
    x, y = TRAY_POSTS[2]
    t = t.union(box(x - 2.6, x + 2.6, 0, y, *TRAY_Z)).union(cyl((x, y, TRAY_Z[0]), (0, 0, 1), 2.6, 1.))
    for x, y in TRAY_POSTS:
        t = t.cut(cyl((x, y, 0), (0, 0, 1), 1.1, 20))
    for x, y in BOARD_HOLES:
        t = t.cut(cyl((x, y, 0), (0, 0, 1), .8, 20))
    return t.cut(cyl((-22.8 - .4, 9.6, -1.6), (1, 0, 0), 10.3, 5.))


def frame(J):
    o = outer(); full = o; o = o.cut(cavity()).cut(lid_zone())
    o = o.cut(prism([(-50, 20), (25.2, 20), (25.2, 60), (-50, 60)], -30, -12.2))
    fl = prism([(-18.8, 19.5), (25.2, 19.5), (25.2, 38), (26.6, 39.6), (26.6, 54.6), (17.6, 54.6),
                (6, 57.2), (-4.2, 57.2), (-4.2, 56.8), (-13.5, 56.8), (-18.8, 40)], -12.2, -11.)
    o = o.union(fl).union(box(26.6, 33.4, 19, 39.6, -14.2, -12.9))
    for d in F.FINGERS:  # shelf under each spread-motor ear plate
        x, y = J['rods'][d]['crank_centre']; y0, y1 = (y - 10.2, y + 8.6) if y < 40 else (y - 8.6, dict(middle=57.2, ring=54.6)[d])
        o = o.union(box(x - 9.4, x + 9.4, y0, y1, .6, 2.7).intersect(prism(OUT, 0, 9)))
    # v0.3: trimmed rib ends away from outer shell to remove tangential knife-edge slivers
    o = o.union(box(-21.5, 3.6, 36.4, 38.6, -11.5, 2.7)).union(box(2.3, 32.3, 34.4, 36.6, -11.5, 2.7)).union(
        box(2.3, 3.6, 34.4, 38.6, -11.5, 2.7))
    for x, y in POSTS:
        o = o.union(cyl((x, y, -13), (0, 0, 1), 2.3, 40).intersect(full).cut(
            box(-60, 60, -60, 60, TRAY_Z[0] if (x, y) in TRAY_POSTS else 15.75, 60)))
    o = o.union(seat_pad())
    for (x, z) in F.CONFIG['wrist']['bolt_xz']:
        o = o.union(cyl((x, -29, z), (0, 1, 0), 3.6, 9.).intersect(wrist(0, -29, 0)))
    for e in [*envelopes(J), *swing()]:
        o = o.cut(e)
    o = o.cut(cq.Workplane(obj=cyl((-13., 0, 0), (1, 0, 0), 8.4, 16.).union(box(-3.6, 3., -8.9, 8.9, -8.9, 8.9)).val().moved(LOC)))
    o = o.cut(cq.Workplane(obj=cyl((-3.64, 0, 0), (1, 0, 0), 11.5, 5.).union(beam(-3.64, 16., 0, 25.5, 11.6)).val().moved(LOC)))
    o = o.cut(box(-26, -21.5, 3., 21.8, -20, 20))  # drum window beside thumb motor
    o = o.cut(box(24.7, 40, 39.6, 52.5, -30, 30))  # little finger swing
    o = o.cut(box(-40, 25.3, 21.5, 60, 13.2, 40)).cut(box(-40, 40, 36.5, 60, 13.2, 40))  # spread rod exit
    o = o.cut(box(-40, -14.8, 18, 60, -30, -10.3)).cut(box(-40, -21.7, 18, 52, -30, -8.))  # thumb sweep
    o = o.cut(box(-6., 12., -30, -26, 9.2, 13.7))  # loom mouth
    for (x, z) in F.CONFIG['wrist']['bolt_xz']:
        o = o.cut(cyl((x, -30, z), (0, 1, 0), 2.1, 9.))
    for x, y in POSTS:
        o = o.cut(cyl((x, y, 1.5 if (x, y) in TRAY_POSTS else 8), (0, 0, 1), .85, 20))
    for d in F.FINGERS:
        x, y, z = F.frames()[f'{d}_spread'][:3, 3]
        for s in (1, -1):
            o = o.cut(box(x - 1.6, x + 1.6, YBAND[d] - 7, YBAND[d] + 1,
                          *((z - 20, z - 7.6) if d == 'little' and s < 0 else sorted((z + s * 7.6, z + s * 10.4)))))
        for sx in (-2.2, 2.2):
            for sz in (-4., 4.):
                o = o.cut(cyl((x + sx, YBAND[d] - 6, z + sz), (0, 1, 0), 1.1, 9))
        M = np.array(J['motors'][f'{d}_dip']['T_palm_motor']); s = M[0, 0]
        for e in (-3.2, 3.2):
            o = o.cut(cyl((M[0, 3] - s * 4.6, M[1, 3] + e, -20), (0, 0, 1), 1.15, 10)).cut(
                cyl((M[0, 3] - s * 4.6, M[1, 3] + e, -20), (0, 0, 1), 2.1, 6.4))
        x, y = J['rods'][d]['crank_centre']
        for a in (-6.788, 6.788):
            for e in (-6.788, 6.788):
                o = o.cut(cyl((x + a, y + e, -20), (0, 0, 1), 1.5, 20.6)).cut(cyl((x + a, y + e, -20), (0, 0, 1), .95, 30))
    o = o.cut(box(-21.8, -18.8, 20, 53.2, -30, -10.0))
    v = sorted(o.solids().vals(), key=lambda q: -q.Volume()); print('frame pieces mm3', [round(q.Volume(), 1) for q in v])
    return cq.Workplane(obj=v[0])


def lid():
    o = outer().intersect(lid_zone(.15)).cut(cavity())
    for x, y in POSTS:
        o = o.union(cyl((x, y, TRAY_Z[1] if (x, y) in TRAY_POSTS else 15.75), (0, 0, 1), 2.3, 9.).intersect(outer()))
    for x in (-18, 18):
        o = o.cut(cyl((x, -30, 8), (0, 1, 0), 3.75, 10.2)).cut(box(x - 3.75, x + 3.75, -30, -19.8, 0, 8))
    o = o.cut(box(-6., 12., -30, -26, 8, 13.7))
    for x, y in POSTS:
        o = o.cut(cyl((x, y, 8), (0, 0, 1), 1.15, 20))
    o = o.cut(cq.Workplane(obj=beam(-11.2, 0, 12.9, 25.2, 11.4).val().moved(LOC)))
    v = sorted(o.solids().vals(), key=lambda q: -q.Volume()); print('lid pieces mm3', [round(q.Volume(), 1) for q in v])
    return cq.Workplane(obj=v[0])


def guard():
    """0.4 spring steel under the index wire, y 20 to 53."""
    y0, y1 = 20.2, 53.
    z = lambda y: -11.089 + (y - 10.057) * (-8.27 + 11.089) / (68.55 - 10.057) - .27 - .2
    return cq.Workplane('YZ', origin=(-21.6, 0, 0)).polyline([(y0, z(y0)), (y1, z(y1)), (y1, z(y1) - .4), (y0, z(y0) - .4)]).close().extrude(2.6)


def _sweep_wire(pts, radius=0.65):
    """Build a smooth rounded-corner tube along 3D polyline pts (avoids sharp kinks and wall pierce)."""
    vecs = [cq.Vector(*map(float, p)) for p in pts]
    # Build segments + spheres at joints for robust single-solid OCCT union
    sol = None
    for a, b in zip(vecs[:-1], vecs[1:]):
        d = b - a
        if d.Length < 1e-4:
            continue
        seg = cq.Workplane(obj=cq.Solid.makeCylinder(radius, d.Length, a, d))
        sol = seg if sol is None else sol.union(seg)
    for p in vecs[1:-1]:
        sph = cq.Workplane(obj=cq.Solid.makeSphere(radius, p))
        sol = sol.union(sph)
    return sol


# v0.3: True internal DIP motor wire paths (4-wire Ø1.3 mm sheath) routed strictly inside palm cavity,
# clearing motor_index_dip (Z<=6.4) and board_tray (Z=8.1..9.1, post arm X=2.7..7.9), rising at Y=13.8..14.0
# forward of PCB (Y<=13.0) and landing above PCB (Z=12.1) into front plugs J6..J9. Zero through-wall cables.
DIP_WIRE_ROUTES = {
    'middle_dip': {
        'plug': 'J6',
        'pts': [(-21.2, -10.4, -2.5), (-21.2, -10.4, 7.25), (-13.0, -10.4, 7.25), (-13.0, 14.0, 7.25), (-13.0, 14.0, 12.1), (-13.0, 12.5, 12.1)],
    },
    'index_dip': {
        'plug': 'J7',
        'pts': [(1.15, 9.6, -1.6), (1.15, 9.6, 5.2), (1.15, 15.4, 5.2), (-5.0, 15.4, 5.2), (-5.0, 15.4, 12.1), (-5.0, 12.5, 12.1)],
    },
    'ring_dip': {
        'plug': 'J8',
        'pts': [(2.35, -10.4, -2.5), (2.35, -10.4, 7.25), (1.4, 14.0, 7.25), (1.4, 14.0, 12.1), (3.0, 12.5, 12.1)],
    },
    'little_dip': {
        'plug': 'J9',
        'pts': [(8.95, 9.6, -1.6), (8.95, 9.6, 7.25), (11.0, 14.0, 7.25), (11.0, 14.0, 12.1), (11.0, 12.5, 12.1)],
    },
}


def dip_wire_harnesses():
    """Return dict of real 3D DIP motor wire harness solids (Ø1.3 mm sheath, 0 wall penetration)."""
    return {f'wire_harness_{k}': (_sweep_wire(v['pts'], radius=0.65), 'harness') for k, v in DIP_WIRE_ROUTES.items()}


def spread_linkage(pose=None, J=None):
    """v0.3 retained spread cranks, shoulder pins with E-clip/captive flanges, and bored spread rods.
    Especially addresses index spread rod retention (applied uniformly to all 4 digits).
    """
    if J is None:
        J = json.loads((F.ROOT / 'config' / 'layout.json').read_text())
    q = F.pose(pose)
    out = {}
    for d, r in J['rods'].items():
        ang = np.radians(-q[f'{d}_spread'])
        R = np.array([[np.cos(ang), -np.sin(ang)], [np.sin(ang), np.cos(ang)]])
        cc = np.array(r['crank_centre'])
        cp = cc + R @ (np.array(r['crank_pin']) - cc)
        u = np.array(r['carrier_pin']) - np.array(r['crank_pin'])
        kp = cp + u  # exact parallelogram carrier pin position
        L = float(np.hypot(*u))
        th = float(np.degrees(np.arctan2(u[1], u[0])))

        # Crank disc with arm lobe to crank_pin + 5x M1.6 rotor screw bores
        crank_base = cyl((cc[0], cc[1], 11.5), (0, 0, 1), 6.6, 1.6)
        arm_dir = cp - cc
        arm_ang = float(np.degrees(np.arctan2(arm_dir[1], arm_dir[0])))
        arm_len = float(np.hypot(*arm_dir))
        lobe = cq.Workplane('XY').box(arm_len, 4.4, 1.6).translate((arm_len / 2, 0, 11.5 + 0.8)).union(
            cyl((arm_len, 0, 11.5), (0, 0, 1), 2.2, 1.6)).rotate((0, 0, 0), (0, 0, 1), arm_ang).translate((float(cc[0]), float(cc[1]), 0))
        crank = crank_base.union(lobe)
        for deg in (30, 150, 210, 270, 330):
            rx = float(cc[0]) + 5.1 * math.cos(math.radians(deg + math.degrees(ang)))
            ry = float(cc[1]) + 5.1 * math.sin(math.radians(deg + math.degrees(ang)))
            crank = crank.cut(cyl((rx, ry, 11.0), (0, 0, 1), 0.85, 3.0))
        # Integral stepped shoulder pin on crank + captive retaining flange (Z=15.20..15.55, 0.20 mm below lid 15.75)
        pin_crank = (cyl((cp[0], cp[1], 13.1), (0, 0, 1), 1.55, 0.55)
                     .union(cyl((cp[0], cp[1], 13.65), (0, 0, 1), 0.98, 1.55))
                     .union(cyl((cp[0], cp[1], 15.20), (0, 0, 1), 1.45, 0.35)))
        crank = crank.union(pin_crank)

        # Retained spread rod (Z=13.70..15.20) with Ø2.05 H7 eye bores riding on Ø1.96 journals
        rod = (cq.Workplane('XY').box(L, 3.2, 1.5).translate((L / 2, 0, 0))
               .union(cq.Workplane('XY', origin=(0, 0, -.75)).pushPoints([(0, 0), (L, 0)]).circle(2.2).extrude(1.5))
               .cut(cq.Workplane('XY', origin=(0, 0, -2.0)).pushPoints([(0, 0), (L, 0)]).circle(1.025).extrude(4.0)))
        rod = rod.rotate((0, 0, 0), (0, 0, 1), th).translate((float(cp[0]), float(cp[1]), float(r['z'])))

        # Carrier-side dorsal retention pin (steeped shoulder + captive E-clip flange at Z=15.20..15.55)
        pin_carrier = (cyl((kp[0], kp[1], 12.2), (0, 0, 1), 1.55, 1.45)
                       .union(cyl((kp[0], kp[1], 13.65), (0, 0, 1), 0.98, 1.55))
                       .union(cyl((kp[0], kp[1], 15.20), (0, 0, 1), 1.45, 0.35)))

        out[f'crank_retained_{d}'] = (crank, 'linkage')
        out[f'rod_retained_{d}'] = (rod, 'linkage')
        out[f'pin_carrier_{d}'] = (pin_carrier, 'linkage')
    return out


def build(include_harnesses=True):
    J = layout.build()
    P = {'palm_frame': (frame(J), 'print'), 'palm_lid': (lid(), 'print'), 'lane_guard': (guard(), 'metal'),
         'board_tray': (tray(J), 'metal'), 'thumb_seat': (thumb_seat(), 'metal')}
    for d in F.FINGERS:
        P[f'yoke_{d}'] = (yoke(d), 'metal')
        P[f'bracket_{d}_dip'] = (dip_bracket(d, J), 'metal')
    if include_harnesses:
        P.update(dip_wire_harnesses())
    return P


if __name__ == '__main__':
    from . import scene as S
    P = build(include_harnesses=True)
    a = cq.Assembly(); out = {}
    colors = {'print': ('#F2F1EC', (.95, .95, .92)), 'metal': ('#9A9DA0', (.6, .62, .64)),
              'harness': ('#2D6A9F', (.18, .42, .62)), 'linkage': ('#C79A4B', (.78, .60, .29))}
    for n, (s, k) in P.items():
        print(n, 'solids', len(s.solids().vals()), 'valid', s.val().isValid(), 'mm3', round(sum(v.Volume() for v in s.solids().vals()), 1))
        hx, rgb = colors[k]
        a.add(s, name=n, color=cq.Color(*rgb))
        v, f = S.tess(cq.Compound.makeCompound(s.solids().vals()))
        out[f'{n}|palm|{hx}|v'] = v.astype(np.float32)
        out[f'{n}|palm|{hx}|f'] = f.astype(np.int32)
    a.export(str(F.ROOT / 'cad' / 'palm_v03.step'))
    np.savez_compressed(F.ROOT / 'cache' / 'palm.npz', **out)
