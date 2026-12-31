"""Check the limiters on the released Slim solids.

python -m engineering.overtravel.check RELEASE/assembly.step --out results.json [--plate STEP]

Solid distances at rest are exact. Sweeps use meshes of the same solids,
0.03 mm chord error at most, and every flat contact face is exact in them.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import cadquery as cq
import numpy as np

from engineering.overtravel import limiter as L
from engineering.overtravel import release as R
from slim import profile as S

PITCH = .35                      # M1.6 coarse
TOL, FINE = .03, .008            # chord error on ordinary parts and on the parts under test


def mesh(shape, tol=TOL):
    v, f = shape.tessellate(tol, .3 if tol == TOL else .1)
    return np.array([p.toTuple() for p in v]), np.array(f)


class Scene:
    """World-neutral parts that move with the Slim frames. Meshed on first use."""

    def __init__(self, parts: dict, link: dict):
        import fcl
        self.fcl, self.link, self.obj, self.box, self.src = fcl, link, {}, {}, parts
        for name, shape in parts.items():
            b = shape.BoundingBox(.1)
            c = np.array([b.xmin + b.xmax, b.ymin + b.ymax, b.zmin + b.zmax]) / 2
            self.box[name] = c, b.DiagonalLength / 2

    def solid(self, name):
        fcl = self.fcl
        if name not in self.obj:
            v, f = mesh(self.src[name], FINE if name.startswith('limit_') else TOL)
            b = fcl.BVHModel()
            b.beginModel(len(v), len(f))
            b.addSubModel(v, f)
            b.endModel()
            self.obj[name] = fcl.CollisionObject(b, fcl.Transform())
        T = self.T[name]
        self.obj[name].setTransform(fcl.Transform(T[:3, :3], T[:3, 3]))
        return self.obj[name]

    def pose(self, q, shift=None):
        D, self.at, self.T = S.delta(q), {}, {}
        for n in self.src:
            T = D[self.link[n]].copy()
            if shift and n in shift:
                T[:3, 3] += T[:3, :3] @ shift[n]
            self.T[n] = T
            self.at[n] = T[:3, :3] @ self.box[n][0] + T[:3, 3]

    def near(self, a, b, reach):
        return np.linalg.norm(self.at[a] - self.at[b]) - self.box[a][1] - self.box[b][1] < reach

    def hit(self, a, b):
        return self.near(a, b, 0.) and bool(self.fcl.collide(
            self.solid(a), self.solid(b), self.fcl.CollisionRequest(), self.fcl.CollisionResult()))

    def gap(self, a, b, reach=3.):
        if not self.near(a, b, reach):
            return reach
        if self.hit(a, b):
            return 0.
        return min(reach, self.fcl.distance(self.solid(a), self.solid(b),
                                            self.fcl.DistanceRequest(), self.fcl.DistanceResult()))


def seated(joint: str) -> dict[str, np.ndarray]:
    """World shift that closes each part onto its parent face."""
    F = S.drive_frame(joint)[:3, :3]
    out = {f'limit_{joint}_arch': F @ np.array([0., -L.SEAT, 0.])}
    a = np.radians(L.facets(joint)[0] - 90.)
    out[f'limit_{joint}_bar'] = F @ np.array([0., np.cos(a), np.sin(a)]) * L.SEAT
    return out


def contact(scene, joint, movers, against, side, shift=None, reach=45.):
    """First angle where a mover touches. Negative past_limit_deg is inside the stroke."""
    lo, hi = S._BY_NAME[joint].limits
    start = 0. if side < 0 else max(hi - 20., 0.)
    end = lo - reach if side < 0 else hi + reach

    def hits(q):
        scene.pose({joint: q}, shift)
        return [(a, b) for a in movers for b in against if scene.hit(a, b)]

    known = set(hits(start))
    last = start
    for q in np.arange(start, end, side * 1.)[1:]:
        found = [p for p in hits(q) if p not in known]
        if found:
            a, b = last, q
            while abs(b - a) > .005:
                m = (a + b) / 2
                if [p for p in hits(m) if p not in known]:
                    b = m
                else:
                    a = m
            return {'angle_deg': round(float(b), 2), 'past_limit_deg': round(float(lo - b if side < 0 else b - hi), 2),
                    'pairs': ['/'.join(p) for p in hits(b) if p not in known]}
        last = q
    return None


def bench(solids, link, joint, bars):
    """One joint alone: contact angles, negative controls and running gaps."""
    lo, hi = S._BY_NAME[joint].limits
    child = S._BY_NAME[joint].child
    extra = R.additions((joint,), (joint,) if joint in bars else (), solids)
    out_names = {a.replaces for a in extra if a.replaces}
    moving = R.subtree(child)
    finger = {n: s for n, s in solids.items()
              if link[n].split('_')[0] == joint.split('_')[0] and n not in out_names and 'loom' not in n
              and 'tap_' not in n}
    keep = {**finger, **{n: solids[n] for n in out_names}, **{a.name: a.world for a in extra}}
    who = {**link, **{a.name: a.link for a in extra}}
    s = Scene(keep, who)
    movers = [n for n in finger if link[n] in moving]
    limits = [a.name for a in extra if a.name.endswith(('_arch', '_bar'))]
    fixed = [n for n in finger if link[n] not in moving]
    r = {'limits_deg': [lo, hi]}
    r['without'] = {k: contact(s, joint, movers, fixed + list(out_names), d) for k, d in (('back', -1), ('bend', 1))}
    r['as_drawn'] = {k: contact(s, joint, movers, limits, d) for k, d in (('back', -1), ('bend', 1))}
    r['seated'] = {k: contact(s, joint, movers, limits, d, seated(joint)) for k, d in (('back', -1), ('bend', 1))}
    worst = (9., None, None)
    angles = np.linspace(lo, hi, int(hi - lo) + 1)
    for q in angles:
        s.pose({joint: q})
        for a in extra:
            for m in movers:
                g = s.gap(a.name, m)
                worst = min(worst, (g, float(q), f'{a.name}/{m}'), key=lambda t: t[0])
    r['running_gap_mm'] = {'gap': round(worst[0], 3), 'at_deg': worst[1], 'pair': worst[2], 'poses': len(angles)}
    # The screw threads both the ear and the arch, so the arch may end one pitch out.
    out = {f'limit_{joint}_arch': S.drive_frame(joint)[:3, 0] * PITCH}
    least = 9.
    for q in angles[::5]:
        s.pose({joint: q}, out)
        least = min([least] + [s.gap(f'limit_{joint}_arch', m) for m in movers])
    r['arch_one_pitch_out'] = {'stop': contact(s, joint, movers, limits[:1], -1, out), 'running_gap_mm': round(least, 3)}
    return r


def at_rest(solids, link, extra, reach=.6):
    """Exact distance and overlap from each added part to every part near it.

    Meshes only choose the near pairs. The trial cheek is the released cheek
    minus a slot, so only the material it lost and its bar need a check.
    """
    gone = {a.replaces for a in extra if a.replaces}
    world = {a.name: a.world for a in extra}
    boxes = {n: s.BoundingBox(.1) for n, s in {**solids, **world}.items()}

    def apart(a, b):
        a, b = boxes[a], boxes[b]
        return max(b.xmin - a.xmax, a.xmin - b.xmax, b.ymin - a.ymax,
                   a.ymin - b.ymax, b.zmin - a.zmax, a.zmin - b.zmax) > reach
    keep = {n: s for n, s in solids.items() if n not in gone}
    tested = [n for n in world if not n.endswith('_cheek')]
    pairs = [(a, n) for a in tested for n in keep if not apart(a, n)]
    pairs += [(a, n) for i, a in enumerate(tested) for n in list(world)[i + 1:]
              if n != a and not apart(a, n)]
    pairs += [(a, n) for a in tested for n in world if n.endswith('_cheek') and not apart(a, n)]
    every = {**keep, **world}
    used = {n for p in pairs for n in p}
    s = Scene({n: every[n] for n in used}, {n: 'palm' for n in used})
    s.pose('neutral')
    rows = {}
    for a, n in dict.fromkeys(pairs):
        if s.gap(a, n) > reach:
            continue
        d = every[a].distance(every[n])
        v = every[a].intersect(every[n]).Volume() if d < 1e-6 else 0.
        rows[f'{a}/{n}'] = {'gap_mm': round(d, 4), 'overlap_mm3': round(v, 5)}
    for a in extra:
        if a.name.endswith('_cheek'):
            old = solids[a.replaces]
            rows[f'{a.name} against release'] = {
                'added_mm3': round(world[a.name].cut(old).Volume(), 5),
                'removed_mm3': round(old.Volume() - world[a.name].Volume(), 3)}
    return rows


def wire_gap(a, q, world=None):
    """Lower bound in mm from one added part to every posed wire surface.

    Distance from the wire centrelines to the box round the part, in its own
    drive frame, less the wire radius.
    """
    from slim.wiring import routes, shapes
    F = np.linalg.inv(S.drive_frame(a.joint, q))
    b = a.local.BoundingBox()
    lo, hi = np.array([b.xmin, b.ymin, b.zmin]), np.array([b.xmax, b.ymax, b.zmax])
    best = (1e9, None)
    for name, x in (world or shapes.world(q)).items():
        p = np.asarray(x).reshape(-1, 3) @ F[:3, :3].T + F[:3, 3]
        d = np.linalg.norm(np.maximum(0, np.maximum(lo - p, p - hi)), axis=1).min() - routes.OD / 2
        best = min(best, (float(d), name))
    return best


def poses(solids, link, extra, covers=None):
    """All named poses on the whole hand. The solved wires follow each pose."""
    gone = {a.replaces for a in extra if a.replaces}
    keep = {n: s for n, s in solids.items() if n not in gone and not n.startswith(('loom_', 'tap_'))}
    keep |= covers or {}
    who = {**link, **{a.name: a.link for a in extra}, **{n: cover_link(n) for n in covers or {}}}
    tested = [a for a in extra if not a.name.endswith('_cheek')]
    s = Scene({**keep, **{a.name: a.world for a in tested}}, who)
    out = {}
    for name, q in S.POSES.items():
        s.pose(q)
        best = (9., None)
        for a in tested:
            for n in keep:
                if who[n] != a.link:
                    best = min(best, (s.gap(a.name, n, 2.), f'{a.name}/{n}'), key=lambda t: t[0])
        wire = min((*wire_gap(a, q), a.name) for a in tested)
        out[name] = {'nearest_other_link_mm': round(best[0], 3), 'pair': best[1],
                     'nearest_wire_mm': round(wire[0], 3), 'wire_pair': f'{wire[2]}/{wire[1]}'}
    return out


def rig(solids) -> dict:
    """The print rig as a joint of its own: overlaps, travel and stop angles."""
    from engineering.overtravel import rig as G
    from handcad.core import place
    F, j = S.drive_frame(G.JOINT), S._BY_NAME[G.JOINT]
    P = {f'limit_rig_{n}': place(s, F) for n, s in G.parts(solids).items() if not n.startswith('check')}
    link = {n: j.child if n.endswith('lever') else j.parent for n in P}
    s = Scene(P, link)
    lever, frame = ['limit_rig_lever'], ['limit_rig_base', 'limit_rig_cheek']
    shift = {k.replace(f'limit_{G.JOINT}', 'limit_rig'): v for k, v in seated(G.JOINT).items()}
    out = {'without': {k: contact(s, G.JOINT, lever, frame, d) for k, d in (('back', -1), ('bend', 1))}}
    for a in ('arch_fit', 'arch_push'):
        n = f'limit_rig_{a}'
        out[a] = {'as_drawn': contact(s, G.JOINT, lever, [n], -1),
                  'seated': contact(s, G.JOINT, lever, [n], -1, {n: shift['limit_rig_arch']})}
    out['bar'] = {'as_drawn': contact(s, G.JOINT, lever, ['limit_rig_bar'], 1),
                  'seated': contact(s, G.JOINT, lever, ['limit_rig_bar'], 1, shift)}
    lo, hi = j.limits
    worst = (9., None, None)
    for q in np.linspace(lo, hi, int(hi - lo) + 1):
        s.pose({G.JOINT: q})
        for n in P:
            if n not in lever:
                worst = min(worst, (s.gap(lever[0], n), float(q), n), key=lambda t: t[0])
    out['running_gap_mm'] = {'gap': round(worst[0], 3), 'at_deg': worst[1], 'part': worst[2]}
    # Each template at its stop: it must lie on both flats and miss everything else.
    out['template'] = {}
    for n, side in (('check_back', -1), ('check_bend', 1)):
        q = L.stop_angle(G.JOINT, side)
        T = np.linalg.inv(F) @ S.delta({G.JOINT: q})[j.child] @ F
        t = G.parts(solids)[n].translate(cq.Vector(2.8, 0, 0))
        local = {k: place(s_, T) if k == 'lever' else s_ for k, s_ in G.parts(solids).items()}
        out['template'][n] = {k: {'gap_mm': round(t.distance(local[k]), 4), 'overlap_mm3': round(t.intersect(local[k]).Volume(), 4)}
                              for k in ('base', 'lever', 'arch_push', 'cheek')}
    names = [n for n in P if n not in lever and not n.endswith('arch_push')]
    out['overlap_mm3'] = {f'{a[10:]}/{b[10:]}': round(P[a].intersect(P[b]).Volume(), 5)
                          for i, a in enumerate(names) for b in names[i + 1:]}
    out['overlap_mm3']['arch_push/base'] = round(P['limit_rig_arch_push'].intersect(P['limit_rig_base']).Volume(), 5)
    return out


def cover_link(name: str) -> str:
    if name in ('plate_palm', 'plate_shield', 'plate_palm_grip'):
        return 'palm'
    return '_'.join(name.split('_')[1:3])


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('step', type=Path)
    p.add_argument('--plate', type=Path, help='446-part Plate assembly STEP')
    p.add_argument('--part', choices=('bench', 'rest', 'poses', 'rig'), required=True)
    p.add_argument('--joints', nargs='*', default=list(R.MIDDLE))
    p.add_argument('--out', type=Path, required=True)
    a = p.parse_args()
    solids, link = R.read_step(a.step), R.links_of(a.step)
    if len(solids) != 412 or set(solids) != set(link):
        raise SystemExit(f'Expected the 412-part Slim mechanism, got {len(solids)}')
    bars = tuple(j for j in a.joints if j.endswith('_pip'))
    if a.part == 'bench':
        r = {}
        for j in a.joints:
            r[j] = bench(solids, link, j, bars)
            print(j, json.dumps(r[j]), flush=True)
    elif a.part == 'rig':
        r = rig(solids)
        print(json.dumps(r))
    else:
        extra = R.additions(tuple(a.joints), bars, solids)
        covers = {}
        if a.plate:
            covers = {n: s for n, s in R.read_step(a.plate).items() if n.startswith('plate_')}
        if a.part == 'rest':
            r = at_rest({**solids, **covers}, link, extra)
        else:
            r = poses(solids, link, extra, covers)
        print(json.dumps(r, indent=1))
    a.out.write_text(json.dumps(r, indent=1) + '\n')


if __name__ == '__main__':
    main()
