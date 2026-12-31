"""Independent mesh check of the exported STEP pair. Does not import miter.py.

The two solids are read back, meshed to about 0.5 um chord error, and turned against each other. At each pinion angle
the joint gear is rocked both ways until the solids overlap. That gives the free play, the transmission error and the
contact place directly from the CAD, with no involute formula.
Usage: check_mesh.py turn <joint> <first> <last> | errors | brep | flank | summary
"""
import onecpu
onecpu.limit_one_thread()
import json, sys, time
from math import acos, atan2, cos, degrees, pi, radians, sin, sqrt, tan
from pathlib import Path
import cadquery as cq
import manifold3d as mf
import numpy as np
HERE = Path(__file__).parent; RES = HERE/'results'; RES.mkdir(exist_ok=True)
Z = 20; PITCH = 360/Z; HEEL = 5*sqrt(2); VOL = 2e-7            # mm3 overlap that counts as touching


def load(joint='index_mcp'):
    a = cq.importers.importStep(str(HERE/'exports'/f'{joint}_pair.step')).solids().vals(); assert len(a) == 2
    return sorted(a, key=lambda s: s.BoundingBox().xmax)       # pinion ends at 5.35, joint gear at 6.40


def manifold(shape, tol=.0005, ang=.25):
    v, f = shape.tessellate(tol, ang); v = np.array([p.toTuple() for p in v]); f = np.array(f)
    _, i, k = np.unique(np.round(v, 7), axis=0, return_index=True, return_inverse=True); v = v[i]; f = k.reshape(-1)[f]   # weld faces
    f = f[(f[:, 0] != f[:, 1]) & (f[:, 1] != f[:, 2]) & (f[:, 0] != f[:, 2])]
    m = mf.Manifold(mf.Mesh64(vert_properties=v, tri_verts=f.astype(np.uint64))); assert m.status() == mf.Error.NoError, m.status()
    return m


class Pair:
    def __init__(self, joint='index_mcp'):
        p, g = load(joint)
        self.p, self.g = manifold(p), manifold(g)
        # keep only the toothed ends: pinion y > -5.6, gear x > 3.2
        self.p = self.p.trim_by_plane((0., 1., 0.), -5.6); self.g = self.g.trim_by_plane((1., 0., 0.), 3.2)

    def pinion(self, q, dy=0., dz=0., tilt=0.):
        """q = joint flexion. Pinion turns about its axis by the same angle, sign set by rolling at the pitch line.
        dy moves the pinion along its axis, dz offsets it, tilt changes the shaft angle (about Z)."""
        return self.p.rotate((0, -q, 0)).rotate((0, 0, tilt)).translate((0, dy, dz))

    def gear(self, q, dx=0.): return self.g.rotate((-q, 0, 0)).translate((dx, 0, 0))

    def zone(self, q, **err):
        """Both bodies near the mesh only (speed). The gear is cut 0.8 wider so rocking never exposes a cut face."""
        P, g = self.pinion(q, **err), self.gear(q)
        for n, h in (((1, 0, 0), 2.4), ((0, -1, 0), 2.4), ((0, 0, 1), -2.6), ((0, 0, -1), -2.6)): P = P.trim_by_plane(n, h)
        for n, h in (((1, 0, 0), 2.), ((0, -1, 0), 1.6), ((0, 0, 1), -3.4), ((0, 0, -1), -3.4)): g = g.trim_by_plane(n, h)
        return P, g

    @staticmethod
    def hit(P, g, e, dx=0.):
        o = P ^ g.rotate((-e, 0, 0)).translate((dx, 0, 0)); return o.volume() > VOL, o

    def play(self, q, span=1.2, tol=4e-4, dx=0., **err):
        """Free rock of the gear [lo, hi] in degrees and the overlap found just past each end."""
        P, near = self.zone(q, **err); out = []
        if self.hit(P, near, 0., dx)[0]:                          # interference at centre: search for any free window
            for e in np.linspace(-span, span, 49):
                if not self.hit(P, near, e, dx)[0]: c = e; break
            else: return None
        else: c = 0.
        for sg in (-1, 1):
            a, b, w = c, c + sg*.24, .24                       # expected end is near 0.185, widen only if needed
            while not self.hit(P, near, b, dx)[0]:
                a, w = b, 2*w; b = c + sg*w; assert w < 4, 'no contact inside search span'
            while abs(b - a) > tol:
                m = (a + b)/2
                if self.hit(P, near, m, dx)[0]: b = m
                else: a = m
            o = self.hit(P, near, b + sg*.02, dx)[1]              # push 0.02 deg further to show the bearing area
            v = o.to_mesh64().vert_properties[:, :3]; R = np.linalg.norm(v, axis=1)
            out.append(dict(e=(a + b)/2, r=[float(R.min()), float(R.max())], flanks=len(o.decompose())))
        return out


def normal(e_deg, R=HEEL):
    """Gear rotation to distance along the line of action at cone distance R (base cone of a 20 deg, 45 deg pitch gear)."""
    return radians(e_deg)*R*cos(radians(20))*sin(pi/4)


def turn(joint, lo, hi, step=1.5):
    G = Pair(joint); rows = []; t = time.time()
    for q in np.linspace(lo, hi, round((hi - lo)/step) + 1):
        a = G.play(float(q)); P, g = G.zone(float(q)); c = (a[0]['e'] + a[1]['e'])/2
        gap = P.min_gap(g.rotate((-c, 0, 0)), .05)
        rows.append(dict(q=float(q), lo=a[0]['e'], hi=a[1]['e'], centre_overlap_mm3=G.hit(P, g, 0.)[1].volume(), min_gap=gap,
                         r=[a[0]['r'], a[1]['r']], flanks=[a[0]['flanks'], a[1]['flanks']]))
    (RES/f'turn_{joint}_{lo:g}_{hi:g}.json').write_text(json.dumps(rows)); print(len(rows), 'poses', round(time.time() - t, 1), 's', rows[0])


def errors():
    """Assembly errors over one pitch in the middle of the range. dy>0 pushes the pinion toward the apex."""
    G = Pair(); out = {}; t = time.time()
    cases = {'nominal': {}, 'pinion +0.02 toward apex': dict(dy=.02), 'pinion -0.05 away': dict(dy=-.05),
             'both 0.02 toward apex': dict(dy=.02, dx=-.02), 'both 0.03 toward apex': dict(dy=.03, dx=-.03),
             'axis offset 0.02': dict(dz=.02), 'axis offset 0.05': dict(dz=.05),
             'shaft angle +0.2 deg': dict(tilt=.2), 'shaft angle -0.2 deg': dict(tilt=-.2)}
    for n, c in cases.items():
        r = [G.play(q, tol=1e-3, **c) for q in (36., 40.5, 45., 49.5)]
        if any(x is None for x in r): out[n] = 'jams'; print(n, 'jams'); continue
        w = [x[1]['e'] - x[0]['e'] for x in r]; k = [x[1]['e'] for x in r]
        out[n] = dict(normal_play_heel=[round(normal(min(w)), 4), round(normal(max(w)), 4)], drive_side_te_arcmin=round((max(k) - min(k))*60, 2),
                      contact_cone_distance=[round(min(x[1]['r'][0] for x in r), 2), round(max(x[1]['r'][1] for x in r), 2)])
        print(n, out[n])
    (RES/'errors.json').write_text(json.dumps(out, indent=1)); print(round(time.time() - t, 1), 's')


def brep():
    """Exact B-rep distance at three phases for standard (index_mcp) and short-bearing (little_pip) pinions."""
    O = cq.Vector(); out = {}
    cut = cq.Workplane().box(20, 5.6, 20, centered=(True, False, True)).translate((0, -5.6, 0)).val()
    for joint in ('index_mcp', 'little_pip'):
        p, g = load(joint); p = p.intersect(cut)
        for q in (0., 45., 49.5):
            t = time.time(); a = p.rotate(O, cq.Vector(0, 1, 0), -q); b = g.rotate(O, cq.Vector(1, 0, 0), -q)
            key = f'{joint}@{q:g}'
            out[key] = dict(min_distance=round(a.distance(b), 5), common_volume=a.intersect(b).Volume())
            print(key, out[key], round(time.time() - t, 1), 's')
    (RES/'brep.json').write_text(json.dumps(out, indent=1))


def flank():
    """Compare flank points sampled from the STEP faces with the spherical involute condition, written as a geodesic
    unwinding from the base circle rather than the azimuth formula used in the source."""
    th = asin_(cos(radians(20))*sin(pi/4)); per = {}
    for joint in ('index_mcp', 'little_pip'):
        p, _ = load(joint); res = []
        for f in p.Faces():
            if f.geomType() == 'PLANE': continue
            b = f._uvBounds(); pts = [f.positionAt(u, v).toTuple() for u in np.linspace(b[0], b[1], 7) for v in np.linspace(b[2], b[3], 5)]
            P = np.array(pts); R = np.linalg.norm(P, axis=1); d = np.arccos(-P[:, 1]/R); az = np.arctan2(-P[:, 2], P[:, 0])
            if not (np.ptp(R) > 1.5 and d.min() > th - 1e-4 and np.degrees(d.max() - d.min()) > 5): continue
            L = np.arccos(np.clip(np.cos(d)/cos(th), -1, 1)); w = np.arctan2(np.sin(L), sin(th)*np.cos(L))
            for s in (1, -1):
                start = az + s*w - s*L/sin(th); start = np.unwrap(start*1.)
                res.append((float(np.ptp(start)), float(np.median(start)), s))
        best = [min(res[i], res[i+1]) for i in range(0, len(res), 2)]
        e = np.array([b[0] for b in best])*HEEL*sin(th)*1000
        per[joint] = dict(flanks=len(best), max_form_error_um_at_heel=round(float(e.max()), 3))
    out = dict(flanks=per['index_mcp']['flanks'], max_form_error_um_at_heel=max(v['max_form_error_um_at_heel'] for v in per.values()), by_pinion=per)
    print(out)
    (RES/'flank.json').write_text(json.dumps(out, indent=1))


def asin_(x):
    from math import asin
    return asin(x)


def summary():
    joints = ('index_mcp', 'index_pip', 'little_mcp', 'little_pip')
    (RES/'mesh_summary.json').write_text(json.dumps(r := {j: one(j) for j in joints}, indent=1)); print(json.dumps(r, indent=1))


def one(joint):
    rows = {}
    for f in sorted(RES.glob(f'turn_{joint}_*.json')):
        for r in json.loads(f.read_text()): rows[r['q']] = r
    rows = [rows[k] for k in sorted(rows)]; q = np.array([r['q'] for r in rows]); lo = np.array([r['lo'] for r in rows]); hi = np.array([r['hi'] for r in rows])
    jn = normal(1)*(hi - lo); g = np.array([r['min_gap'] for r in rows])
    out = dict(poses=len(rows), q_range=[q.min(), q.max()], tooth_pitches=round((q.max() - q.min())/PITCH, 2),
               normal_backlash_heel_mm=[round(jn.min(), 4), round(jn.max(), 4)], joint_play_deg=[round((hi - lo).min(), 3), round((hi - lo).max(), 3)],
               transmission_error_arcmin=dict(one_flank=round(np.ptp(lo)*60, 3), other_flank=round(np.ptp(hi)*60, 3)),
               min_gap_centred_mm=[round(g.min(), 4), round(g.max(), 4)], overlap_at_centre_mm3=max(r['centre_overlap_mm3'] for r in rows),
               contact_cone_distance_mm=[round(min(x[0] for r in rows for x in r['r']), 2), round(max(x[1] for r in rows for x in r['r']), 2)],
               poses_with_two_or_more_contacts=int(sum(min(r['flanks']) >= 2 for r in rows)))
    return out


if __name__ == '__main__':
    c, a = sys.argv[1], sys.argv[2:]
    turn(a[0], float(a[1]), float(a[2])) if c == 'turn' else dict(errors=errors, brep=brep, flank=flank, summary=summary)[c]()
