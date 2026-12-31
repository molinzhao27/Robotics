"""A trial soft stop for thumb opposition, and what it clears (thumb_opposition drive frame, mm).

python -m engineering.overtravel.opp_fit.stop EXPORT PALM_BREP --touch 79.6 --out stop.json --step TRIAL_DIR

+X output, +Y along the yoke at 0 degrees. Opposition turns +Y toward +Z. EXPORT is a folder with
manifest.json and its STLs, Plate covers included. PALM_BREP is the released palm_frame. The yoke's
rounded shoulder (12.3 to 15.4 from the axis) is the only large face nothing else rides ahead of. A
small metal hook on the palm side carries a soft pad in front of it. Shapes are a feasibility check,
not a part to make.
"""
from __future__ import annotations

import argparse
import json
from functools import lru_cache
from math import cos, degrees, radians, sin
from pathlib import Path

import cadquery as cq
import numpy as np

from handcad.core import place
from slim import profile as S
from slim import thumb

J = 'thumb_opposition'
LO, HI = next(j.limits for j in S.joints() if j.name == J)
FACE = (12.8, 15.1)                     # part of the shoulder that is met, along the yoke's Y
PAD_X, PAD = (3.3, 10.0), 1.0           # height range of the pad along the axis, and thickness
RIM = 13.2, 15.55                       # hook in front: between the motor ears and the CMC motor's sweep
FOOT = (14.4, 17.6), (120., 167.)       # over the palm print and one seat screw, radius and direction
TOP = 5.5                               # height of the foot


def turn(shape, deg):
    return shape.rotate(cq.Vector(), cq.Vector(1, 0, 0), deg)


@lru_cache(maxsize=1)
def yoke() -> cq.Shape:
    return thumb._opposition()


@lru_cache(maxsize=1)
def shoulder():
    """Two points on the shoulder's straight edge line and its outward direction, yoke frame (Y, Z)."""
    f, = [f for f in yoke().Faces() if f.Area() > 30 and abs(f.normalAt().z - .865) < .01 and abs(f.normalAt().x) < .01]
    b, x = f.BoundingBox(), sum(PAD_X) / 2
    a, c = np.array([b.ymin, b.zmax]), np.array([b.ymax, b.zmin])
    d = (c - a) / np.linalg.norm(c - a)
    at = lambda y: a + d * (y - a[0]) / d[0]
    n = np.array([-d[1], d[0]])
    return at(FACE[0]), at(FACE[1]), n


def arm() -> float:
    p, q, n = shoulder()
    m = (p + q) / 2
    return float(m[0] * n[1] - m[1] * n[0])


def pad_area() -> float:
    p, q, _ = shoulder()
    return float(np.linalg.norm(q - p) * (PAD_X[1] - PAD_X[0]))


def sector(r, az, x) -> cq.Shape:
    full = cq.Workplane('YZ', origin=(x[0], 0, 0)).circle(r[1]).circle(r[0]).extrude(x[1] - x[0]).val()
    pts = [(0., 0.)] + [(60 * cos(radians(a)), 60 * sin(radians(a))) for a in np.linspace(*az, 9)]
    return full.intersect(cq.Workplane('YZ', origin=(x[0], 0, 0)).polyline(pts).close().extrude(x[1] - x[0]).val())


def slab(d0, d1, x) -> cq.Shape:
    """Everything between d0 and d1 ahead of the shoulder, in the yoke frame."""
    p, q, n = shoulder()
    u, m = (q - p) / np.linalg.norm(q - p), (p + q) / 2
    pts = [tuple(m + s * u * 40 + d * n) for s, d in ((-1, d0), (1, d0), (1, d1), (-1, d1))]
    return cq.Workplane('YZ', origin=(x[0], 0, 0)).polyline(pts).close().extrude(x[1] - x[0]).val()


def pad(touch: float) -> cq.Shape:
    """Soft pad whose face is flat on the shoulder at the angle `touch`."""
    return turn(slab(0., PAD, PAD_X), touch).intersect(sector(RIM, (80., 150.), PAD_X))


def meets(s: cq.Shape, a: float, b: float) -> float:
    """Angle where the exact yoke first overlaps `s`, known to lie between a and b."""
    while b - a > .02:
        m = (a + b) / 2
        a, b = (a, m) if turn(yoke(), m).intersect(s).Volume() > 1e-6 else (m, b)
    return b


def hook(touch: float, palm: cq.Shape | None = None) -> cq.Shape:
    """Metal behind the pad, joined to a foot that sits on the palm print, given in this frame."""
    front = turn(slab(PAD, 40., PAD_X), touch).intersect(sector(RIM, (80., 150.), PAD_X))
    foot = sector(*FOOT, (.95, TOP)).fuse(sector((RIM[0], FOOT[0][1]), (124., 150.), (PAD_X[0], PAD_X[1])))
    out = front.fuse(foot)
    return out if palm is None else max(out.cut(palm).Solids(), key=lambda v: v.Volume())


# --- clearance on the released meshes -------------------------------------------------------

def load(export: Path):
    import trimesh
    inv, out = np.linalg.inv(S.drive_frame(J)), {}
    for p in json.loads((export / 'manifest.json').read_text())['parts']:
        if 'loom' in p['name'] or 'tap_' in p['name'] or not (p['link'] == 'palm' or p['link'].startswith('thumb')):
            continue
        m = trimesh.load(export / p['stl'])
        out[p['name']] = p['link'], m, np.array(p['world_from_stl'])
    return inv, out


def bvh(v, f):
    import fcl
    b = fcl.BVHModel()
    b.beginModel(len(v), len(f))
    b.addSubModel(np.asarray(v, float), np.asarray(f))
    b.endModel()
    return b


def mesh(shape, tol=.02):
    v, f = shape.tessellate(tol, .15)
    return bvh([p.toTuple() for p in v], f)


def clearance(export: Path, touch: float, metal: cq.Shape):
    """Gaps of hook and pad to every rigid part, fixed ones in place and moving ones up to `touch`."""
    import fcl
    from slim.wiring import routes, shapes
    from scipy.spatial import cKDTree
    inv, parts = load(export)
    mine = {'hook': fcl.CollisionObject(mesh(metal)), 'pad': fcl.CollisionObject(mesh(pad(touch)))}
    solid = {n: (l, bvh(m.vertices, m.faces), w) for n, (l, m, w) in parts.items()}

    def gap(a, b):
        if fcl.collide(a, b, fcl.CollisionRequest(), fcl.CollisionResult()):
            return 0.
        return fcl.distance(a, b, fcl.DistanceRequest(), fcl.DistanceResult())

    def at(n, D):
        l, b, w = solid[n]
        T = inv @ D[l] @ w
        return fcl.CollisionObject(b, fcl.Transform(T[:3, :3], T[:3, 3]))

    D = S.delta({})
    fixed = {k: {n: round(gap(o, at(n, D)), 2) for n in solid if solid[n][0] == 'palm'} for k, o in mine.items()}
    out = {'fixed': {k: dict(sorted((n, g) for n, g in v.items() if g < 1.)) for k, v in fixed.items()}, 'moving': {}}
    worst = {k: {} for k in mine}
    for q in (*np.arange(LO, touch - 8, 20.), touch - 5, touch - 2, touch - .5):
        for c in (-15., 0., 30., 60., 65.):
            for b in (0., 75.):
                D = S.delta({J: q, 'thumb_cmc': c, 'thumb_mcp': b})
                for n in solid:
                    if solid[n][0] == 'palm' or (n == 'thumb_opposition_yoke' and q > touch - 3):
                        continue
                    o = at(n, D)
                    for k, m in mine.items():
                        g = gap(m, o)
                        if g < worst[k].get(n, (9.,))[0]:
                            worst[k][n] = round(g, 2), float(q), c, b
    out['moving'] = {k: dict(sorted(v.items(), key=lambda t: t[1][0])[:4]) for k, v in worst.items()}
    # Yoke alone: free just before the touch angle, pressed into the pad just after, metal still apart.
    Y = mesh(yoke(), .01)
    for q in (touch - .5, touch + .5, HI):
        T = np.eye(4)
        c_, s_ = cos(radians(q)), sin(radians(q))
        T[1:3, 1:3] = [[c_, -s_], [s_, c_]]
        o = fcl.CollisionObject(Y, fcl.Transform(T[:3, :3], T[:3, 3]))
        out.setdefault('yoke', {})[f'{q:g}'] = {k: round(gap(m, o), 3) for k, m in mine.items()}
    v = np.array([p.toTuple() for p in metal.tessellate(.1)[0]])
    near = min(cKDTree((x.reshape(-1, 3) - inv_o) @ R).query(v)[0].min() for q in (0., 40., touch)
               for R, inv_o in [(S.drive_frame(J)[:3, :3], S.drive_frame(J)[:3, 3])]
               for x in shapes.world({J: q}, tails=True).values())
    out['wire_mm'] = round(float(near - routes.OD / 2), 1)
    return out


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('export', type=Path)
    p.add_argument('palm', type=Path, help='BREP of the released palm_frame, world frame')
    p.add_argument('--touch', type=float, required=True, help='angle where the yoke meets the pad')
    p.add_argument('--out', type=Path, required=True)
    p.add_argument('--step', type=Path)
    a = p.parse_args()
    frame = place(cq.Shape.importBrep(str(a.palm)), np.linalg.inv(S.drive_frame(J)))
    whole, h, s = hook(a.touch), hook(a.touch, frame), pad(a.touch)
    out = {'touch_deg': a.touch, 'arm_mm': round(arm(), 2), 'pad_area_mm2': round(pad_area(), 1), 'pad_mm': PAD,
           'hook_mm3': round(h.Volume(), 1),
           'cut_away_mm3': round(whole.Volume() - h.Volume(), 1), 'solids': [len(whole.Solids()), len(s.Solids())],
           'meets_pad_deg': round(meets(s, a.touch - 6., a.touch + 2.), 2),
           'meets_metal_without_pad_deg': round(meets(h, a.touch, a.touch + 20.), 2), **clearance(a.export, a.touch, h)}
    a.out.write_text(json.dumps(out, indent=1) + '\n')
    print(json.dumps(out, indent=1))
    if a.step:
        a.step.mkdir(parents=True, exist_ok=True)
        cq.exporters.export(cq.Workplane(h), str(a.step / 'trial_hook.step'))
        cq.exporters.export(cq.Workplane(s), str(a.step / 'trial_pad.step'))


if __name__ == '__main__':
    main()
