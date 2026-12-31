"""Collision scene. Bodies are (name, link, vertices, faces) in link frames; distances with FCL."""
import json
import numpy as np, fcl, cadquery as cq
from . import frames as F
def tess(s, tol=.05, ang=.25):
    s = s.val() if isinstance(s, cq.Workplane) else s; v, f = s.tessellate(tol, ang); return np.array([p.toTuple() for p in v]), np.array(f)
def load(npz, embed=None, prefix='', links=None):
    z = np.load(F.ROOT/'cache'/npz)
    for k in z.files:
        if not k.endswith('|v'): continue
        n, l, _, _ = k.split('|'); v = z[k].astype(float); f = z[k[:-1]+'f']
        if embed is not None and embed[0, 0] < 0: v = v*[-1, 1, 1]; f = f[:, ::-1]
        yield prefix+n, (links or {}).get(l, l), v, f
def digits():
    """A1 digit solids. Their spread-link origin was the MCP, so shift onto the pivot frame."""
    for d in F.FINGERS:
        E = F.embed(d); L = dict(carrier=f'{d}_spread', proximal=f'{d}_mcp', middle=f'{d}_pip', distal=f'{d}_dip')
        x, y = F.CONFIG['spread_pivot_local']['x'], F.CONFIG['spread_pivot_local']['y']
        for n, l, v, f in load(f'{d}.npz', E, d+'_', L):
            if l.endswith('_spread'): v = v - [E[0, 0]*x, y, 0]
            yield n, l, v, f
def thumb(): return [b for b in load('thumb.npz') if 'contacts' not in b[0]]
def motor_solid():
    b = cq.Workplane('YZ', origin=(-9.55, 0, 0)).circle(8.).extrude(19.); e = cq.Workplane('YZ', origin=(.75, 0, 0)).rect(16, 16).extrude(1.5).intersect(cq.Workplane('YZ', origin=(0, 0, 0)).circle(10.745).extrude(4))
    return b.union(e).union(cq.Workplane('YZ', origin=(9.45, 0, 0)).circle(6.7).extrude(.1)), cq.Workplane('YZ', origin=(-11.25, 0, 0)).rect(8, 12.6).extrude(1.7)
def palm_motors():
    J = json.loads((F.ROOT/'config'/'layout.json').read_text()); m, t = motor_solid(); (mv, mf), (tv, tf) = tess(m), tess(t)
    for j, e in J['motors'].items():
        M = np.array(e['T_palm_motor']); yield f'motor_{j}', 'palm', mv@M[:3, :3].T+M[:3, 3], mf; yield f'lead_{j}', 'palm', tv@M[:3, :3].T+M[:3, 3], tf
    for d, e in J['drums'].items():
        v, f = tess(cq.Workplane('YZ', origin=(-1.3, 0, 0)).circle(9.9).extrude(3.05)); s = 1 if e['face_x'] < e['centre'][0] else -1
        if s > 0: v = v*[-1, 1, 1]; f = f[:, ::-1]
        yield f'drum_{d}', 'palm', v+e['centre'], f
    p = J['pcb']; c = [*p['centre_xy'], p['underside_z']]
    yield 'pcb', 'palm', *tess(cq.Workplane('XY', origin=c).rect(*p['size'][:2]).extrude(1.2))
    for q in p['plugs']: yield 'plug_'+q['ref'], 'palm', *tess(cq.Workplane().box(7.4, 6, 3).translate(q['centre']))
    y = J['wrist_face_y']
    for i, (bx, bz) in enumerate(F.CONFIG['wrist']['bolt_xz']):          # M3 insert boss: 8 deep hole + 1 floor, 1.5 wall
        v, f = tess(cq.Workplane('XZ', origin=(bx, y, bz)).circle(3.6).extrude(-9.)); yield f'boss_{i}', 'palm', v, f
    for i in range(5):                                                    # wrist looms, one row, board rear edge to arm face
        a, b = cq.Vector(-3.2+3.1*i, y, 11.), cq.Vector(-3.2+3.1*i, p['centre_xy'][1]-15.05, 12.); yield f'loom_{i}', 'palm', *tess(cq.Solid.makeCylinder(1.2, (b-a).Length, a, b-a))
    for d, w in J['wires_palm'].items():
        for n, (a, b) in w.items():
            a, b = cq.Vector(*a), cq.Vector(*b); yield f'pwire_{d}_{n}', 'palm', *tess(cq.Solid.makeCylinder(.225, (b-a).Length, a, b-a))
def rods(q):
    """Rod and crank pins move with spread. World bodies for one pose."""
    J = json.loads((F.ROOT/'config'/'layout.json').read_text()); q = F.pose(q)
    for d, r in J['rods'].items():
        a = np.radians(-q[f'{d}_spread']); R = np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]]); c = np.array(r['crank_centre']); p = c+R@(np.array(r['crank_pin'])-c); u = np.array(r['carrier_pin'])-np.array(r['crank_pin'])
        L = np.hypot(*u); w = cq.Workplane('XY').box(L, 3.2, 1.5).translate((L/2, 0, 0)).union(cq.Workplane('XY', origin=(0, 0, -.75)).pushPoints([(0, 0), (L, 0)]).circle(2.2).extrude(1.5))
        v, f = tess(w); t = np.arctan2(u[1], u[0]); v = v@np.array([[np.cos(t), np.sin(t), 0], [-np.sin(t), np.cos(t), 0], [0, 0, 1]])+[*p, r['z']]; yield f'rod_{d}', 'palm', v, f
        h, f = tess(cq.Workplane('XY', origin=(0, 0, 11.5)).circle(6.6).extrude(1.6)); yield f'crank_{d}', 'palm', h+[*c, 0], f
class Body:
    def __init__(s, n, l, v, f):
        s.name, s.link = n, l; m = fcl.BVHModel(); m.beginModel(len(v), len(f)); m.addSubModel(np.asarray(v, float), np.asarray(f)); m.endModel(); s.m = m
        a, b = np.min(v, 0), np.max(v, 0); s.c = np.array([(x, y, z) for x in (a[0], b[0]) for y in (a[1], b[1]) for z in (a[2], b[2])])
def bound(A, Ta, B, Tb):
    out = 0.
    for R in (Ta[:3, :3], Tb[:3, :3]):
        a, b = ((o.c@M[:3, :3].T+M[:3, 3])@R for o, M in ((A, Ta), (B, Tb))); g = np.maximum(0, np.maximum(a.min(0)-b.max(0), b.min(0)-a.max(0))); out = max(out, float(np.linalg.norm(g)))
    return out
def dist(A, Ta, B, Tb):
    o = [fcl.CollisionObject(x.m, fcl.Transform(M[:3, :3], M[:3, 3])) for x, M in ((A, Ta), (B, Tb))]
    return max(0., fcl.distance(*o, fcl.DistanceRequest(), fcl.DistanceResult()))
def hit(A, Ta, B, Tb):
    o = [fcl.CollisionObject(x.m, fcl.Transform(M[:3, :3], M[:3, 3])) for x, M in ((A, Ta), (B, Tb))]; return fcl.collide(*o, fcl.CollisionRequest(), fcl.CollisionResult()) > 0
def near(A, Ta, B, Tb, g):
    """Contact first, then distance only if boxes are inside g. Returns the gap or None."""
    if bound(A, Ta, B, Tb) >= g: return None
    return 0. if hit(A, Ta, B, Tb) else dist(A, Ta, B, Tb)
