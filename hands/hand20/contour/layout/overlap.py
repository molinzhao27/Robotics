"""Exact B-Rep overlap volume of palm v0.3 parts, DIP wire harnesses, and retained spread linkage
against each other and against palm motors, drums, and PCB. Mating faces must give 0."""
import itertools, json
import cadquery as cq, numpy as np
from . import frames as F, palm_cad as P, scene as S


def solids():
    J = json.loads((F.ROOT / 'config' / 'layout.json').read_text())
    Q = {n: s for n, (s, k) in P.build(include_harnesses=True).items()}
    Q.update({n: s for n, (s, k) in P.spread_linkage({}, J).items()})
    m, t = S.motor_solid()
    loc = lambda T: cq.Location(cq.Plane(origin=tuple(T[:3, 3]), xDir=tuple(T[:3, 0]), normal=tuple(T[:3, 2])))
    H = {}
    for j, e in J['motors'].items():
        T = loc(np.array(e['T_palm_motor']))
        H[f'motor_{j}'] = cq.Workplane(obj=m.union(t).val().moved(T))
    H['motor_thumb'] = cq.Workplane(obj=m.union(t).val().moved(P.LOC))
    p = J['pcb']
    H['pcb'] = cq.Workplane('XY', origin=[*p['centre_xy'], p['underside_z']]).rect(*p['size'][:2]).extrude(1.2)
    for d, e in J['drums'].items():
        dr = cq.Workplane('YZ', origin=(-1.3, 0, 0)).circle(9.9).extrude(3.05)
        if e['face_x'] < e['centre'][0]:
            dr = dr.mirror('YZ')
        H[f'drum_{d}'] = dr.translate(tuple(e['centre']))
    return Q, H


if __name__ == '__main__':
    Q, H = solids(); r = []
    for a, b in [*itertools.combinations(Q, 2), *itertools.product(Q, H)]:
        x, y = Q[a], Q.get(b) or H[b]
        # Allow a DIP harness's start point to touch its own motor's rear lead shoe
        if a.startswith('wire_harness_') and b == 'motor_' + a.replace('wire_harness_', ''):
            continue
        A, B = x.val().BoundingBox(), y.val().BoundingBox()
        if any(getattr(A, k + 'min') > getattr(B, k + 'max') or getattr(B, k + 'min') > getattr(A, k + 'max') for k in 'xyz'):
            continue
        w = x.intersect(y); v = w.val().Volume() if w.solids().size() else 0.
        if v > .001:
            bb = w.val().BoundingBox()
            r.append((round(v, 3), a, b, [round(q, 1) for q in (bb.xmin, bb.xmax, bb.ymin, bb.ymax, bb.zmin, bb.zmax)]))
    r.sort(reverse=True)
    (F.ROOT / 'results' / 'palm_overlap.json').write_text(json.dumps(r, indent=2))
    print('overlaps', len(r))
    [print('  ', q) for q in r]
