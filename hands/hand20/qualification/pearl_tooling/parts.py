"""Pieces of the sectional former, its foot, the short wrist trial and the stretch gauge.

Every piece is the inside of the exported skin cut by planes, so together they are that inside. The centre core leaves through the
wrist first. The two sides then move inward, away from the lip, and leave. The finger and thumb blocks follow one at a time.
"""
from __future__ import annotations
import cadquery as cq
import numpy as np
from qualification.cuff_release import collar as K
from . import cavity as V

V3 = cq.Vector
CORE = 18.                      # half width of the centre core
JOINT = 84.                     # finger blocks start here, below the webs
WEBS = ((-19.7, .011), (4.9, .030), (28.8, .058))     # borders between the finger blocks: X at the webs (Y 102), slope along Y
AXIS = np.array([-.6428, .7660, 0.]); THUMB_D, WEB = 67.8, (22.7, .5, .45)   # the thumb block: beyond a plane square to the thumb, and outside X = -22.7 - 0.5 Y - 0.45 Z, which follows the web
KERF = .10                      # taken off each sliding face
LIP = (-2.5, -.5)               # lip heights, from qualification.cuff_release
TRIM = dict(top=-3.05, wide=.5, deep=.25)     # witness line, its upper edge is the finished hem
FOOT_TOP, FLOOR, FIT = -12., 5., .15          # the foot holds the wrist below here
BORE, SHANK, INSERT = 3.0, 1.7, (2.0, 8.)     # driver lane and M3 clearance radius, pocket for an M3 heat-set insert
SEAT = 12.                      # screw head to joint face, for M3x20
CONE = (1.0, 1.8, 52.)          # tip radius, height, half angle. Over 45, so a side may leave diagonally
KEY_Z, KEY_W, KEY_D = 6., 4.4, 2.2            # grooves for the two keys
TRIAL_TOP, TRIAL_CUT = 16., 10.

# Joint point, start of the driver lane, two cones beside the screw (offsets in the joint plane), owner
JOINTS = {
    'index': ((-32.5, JOINT, 1.), (-23.2, V.END, 0.), ((-7.3, 0), (7.3, 0)), 'side_thumb'),
    'middle': ((-6.5, JOINT, 1.5), (-6.5, V.END, 1.5), ((-7.1, 0), (7.1, 0)), 'core'),
    'ring': ((12.2, JOINT, .5), (12.2, V.END, .5), ((-2., -6.2), (2., 6.2)), 'core'),
    'little': ((39., JOINT, -4.), (21.8, V.END, -1.), ((7.5, 0), (-5.8, 5.)), 'side_little'),
    'thumb': ((-55.5, (THUMB_D + AXIS[0] * 55.5) / AXIS[1], -11.5), (-CORE, -3.5, -7.5), ((0, -7.3), (0, 7.3)), 'side_thumb')}
FOOT_SCREWS = {'core': (3., 0.), 'side_thumb': (-23., -9.), 'side_little': (23., -9.)}
STRIPS = ('core', 'side_thumb', 'side_little')
GIRTHS = (161.69, 175., 190., 217.5, 240., 263.38)      # lip at rest, two steps, bare palm, one step, pass-over with 3 % allowance


def _box(x0=-200., x1=200., y0=-200., y1=300., z0=-100., z1=100.): return cq.Solid.makeBox(x1 - x0, y1 - y0, z1 - z0, V3(x0, y0, z0))
def _rod(r, a, b): a, b = V3(*a), V3(*b); return cq.Solid.makeCylinder(r, (b - a).Length, a, b - a)


def _one(s, name):
    if not s.isValid() or len(s.Solids()) != 1: raise ValueError(f'{name}: {len(s.Solids())} solids, valid {s.isValid()}')
    return s.Solids()[0]


def _beyond(n, d):
    """Half space n.p > d."""
    n = V3(*n); return cq.Solid.makeBox(400, 400, 300, V3(-200, -200, 0)).locate(cq.Location(cq.Plane(origin=n * d, normal=n)))


def lined(body, wire, trims=(TRIM['top'],), scale=V.SHRINK):
    """The inside of the skin with shallow lines for the trim cuts. The lip groove is there already."""
    cuts = []
    for t in trims:
        top = t * scale
        if t > LIP[1]: wire = max((f for f in body.intersect(_box(y0=top - TRIM['wide'], y1=top)).Faces() if abs(f.normalAt().y) > .99), key=lambda f: f.Center().y).outerWire()
        core = cq.Solid.extrudeLinear(V._smooth(wire, top - 2., -TRIM['deep']), [], V3(0, 4., 0)); cuts.append(_box(y0=top - TRIM['wide'], y1=top).cut(core))
    return _one(body.cut(*cuts), 'lined former')


def frame(name):
    """Joint point, outward normal and the two directions in the joint plane."""
    n = AXIS if name == 'thumb' else np.array([0, 1., 0]); e = np.array([n[1], -n[0], 0])
    return np.array(JOINTS[name][0]), n, e, np.array([0, 0, 1.])


def lane(name):
    """Joint point, unit vector from the driver to the joint, start of the lane."""
    p, s = np.array(JOINTS[name][0], float), np.array(JOINTS[name][1], float)
    d = (p - s) / np.linalg.norm(p - s); return p, d, s


def _cones(name, extra=0.):
    p, n, e, f = frame(name); r, h, a = CONE; out = []; h2 = h + (.4 if extra else 0.); g = extra / np.cos(np.radians(a))
    for u, v in JOINTS[name][2]:
        q = p + u * e + v * f; R = r + h * np.tan(np.radians(a)) + g; tip = max(R - h2 * np.tan(np.radians(a)), .3)
        out.append(cq.Solid.makeCone(R, tip, h2, V3(*q), V3(*n)).fuse(cq.Solid.makeCylinder(R, .5, V3(*(q - .5 * n)), V3(*n))))
    return out


def _regions():
    k = KERF; near = _box(y1=JOINT); w = np.linalg.norm((1, *WEB[1:])); thumb = _beyond(AXIS, THUMB_D).intersect(_beyond((-1 / w, -WEB[1] / w, -WEB[2] / w), WEB[0] / w))
    side = lambda i, y, d: WEBS[i][0] + WEBS[i][1] * (y - 102.) + d if 0 <= i < 3 else (-200. if i < 0 else 200.)
    r = {}
    for i, n in enumerate(('index', 'middle', 'ring', 'little')):
        q = [(side(i - 1, JOINT, k), JOINT), (side(i, JOINT, -k), JOINT), (side(i, 230., -k), 230.), (side(i - 1, 230., k), 230.)]
        r[n] = cq.Solid.extrudeLinear(cq.Wire.makePolygon([(x, y, -100.) for x, y in q], close=True), [], V3(0, 0, 200))
    r['index'] = r['index'].cut(thumb); r['thumb'] = thumb
    r['core'] = near.intersect(_box(x0=-CORE + k, x1=CORE - k)); r['side_little'] = near.intersect(_box(x0=CORE + k)); r['side_thumb'] = near.intersect(_box(x1=-CORE - k)).cut(thumb)
    return r


def _grooves(y0=V.END - 1, y1=62.):
    w = KEY_W / 2; return [_box(s * CORE - KEY_D - KERF, s * CORE + KEY_D + KERF, y0, y1, KEY_Z - w, KEY_Z + w) for s in (-1, 1)]


def _insert(p, d): p, d = np.array(p, float), np.array(d, float); return [_rod(INSERT[0], p - .5 * d, p + INSERT[1] * d), _rod(SHANK, p, p + (INSERT[1] + 5) * d)]


def former(body):
    """{name: solid} in the assembled position. The five blocks and three strips together."""
    out = {}
    for n, r in _regions().items():
        s = body.intersect(r); out[n] = max(s.Solids(), key=lambda q: q.Volume())
        if abs(s.Volume() - out[n].Volume()) > .5: raise ValueError(f'{n} falls apart')
    for n in JOINTS:
        p, d, a = lane(n); own = JOINTS[n][3]; head = p - SEAT * d
        out[own] = out[own].fuse(*_cones(n)).cut(_rod(BORE, a - 30. * d if n == 'thumb' else a - 1. * d, head), _rod(SHANK, head - d, p + 6 * d))
        out[n] = out[n].cut(*_cones(n, .15), *_insert(p, d))
    return {n: _one(_foot_inserts(n, s.cut(*_grooves())) if n in STRIPS else s, n) for n, s in out.items()}


def _foot_inserts(n, s): x, z = FOOT_SCREWS[n]; return s.cut(*_insert((x, V.END, z), (0, 1, 0)))


def trial(body):
    """The wrist end of the same three strips, cut flat at TRIAL_TOP. No fingers, no driver lanes."""
    r = _regions(); return {'trial_' + n: _one(_foot_inserts(n, body.intersect(r[n]).intersect(_box(y1=TRIAL_TOP)).cut(*_grooves())), n) for n in STRIPS}


def key(y1=61.):
    """Loose key, two needed. Printed flat."""
    w = KEY_W / 2 - .15; d = KEY_D - .1; return _box(-d, d, V.END + .5, y1, KEY_Z - w, KEY_Z + w)


def foot(wire):
    """Stand that holds the three strips below the run-off band. It comes off first."""
    y0 = V.END - FLOOR; pocket = cq.Solid.extrudeLinear(V._smooth(wire, V.END, FIT), [], V3(0, 60, 0))
    s = cq.Workplane('XZ', origin=(0, y0, 0)).rect(120, 84).extrude(-6).edges('|Y').fillet(12).val()
    s = s.fuse(cq.Workplane('XZ', origin=(0, y0, 0)).rect(74, 43).extrude(-(FOOT_TOP - y0)).edges('|Y').fillet(13).val()).cut(pocket)
    for x, z in FOOT_SCREWS.values(): s = s.cut(_rod(SHANK, (x, y0 - 1, z), (x, 0, z)), _rod(BORE + .2, (x, y0 - 1, z), (x, y0 + 2.6, z)))
    return _one(s, 'foot')


def _ring(girth, y):
    """The lip's own 60 x 29 outline, grown evenly to a given girth."""
    d = (girth - GIRTHS[0]) / (2 * np.pi); return cq.Wire.assembleEdges(K.SP._section(y, K.W + 2 * d, K.H + 2 * d, K.R + d).Edges())


def gauge_height(girth, per=1.25): return (girth - GIRTHS[0]) / per + 12.


def gauge():
    """Tapered plug for the trial band, girth rising 1.25 mm per mm of height. It stands on its wide end, Y down here."""
    a, b = GIRTHS[0], GIRTHS[-1]; H = gauge_height(b)
    s = cq.Solid.makeLoft([_ring(a - 6., 0), _ring(a, 12.)], True).fuse(cq.Solid.makeLoft([_ring(a, 12.), _ring(b, H)], True), cq.Solid.makeLoft([_ring(b, H), _ring(b, H + 14.)], True))
    for g in GIRTHS:
        y = gauge_height(g); slab = _box(y0=y - .3, y1=y + .3)
        s = s.cut(slab.cut(cq.Solid.makeLoft([_ring(g - 2.6 - .75, y - .6), _ring(g - 2.6 + .75, y + .6)], True)))
    return _one(s, 'gauge')
