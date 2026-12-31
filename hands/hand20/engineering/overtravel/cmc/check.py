"""Check the CMC clips on the released Slim solids.

python -m engineering.overtravel.cmc.check RELEASE/assembly.step --part bench --out bench.json
    parts: bench, rest, poses (--plate STEP), fit

bench  One joint. Stop angles with and without each clip, a wrong clip as a
       negative control, position sensitivity and the running gap.
rest   Exact distance and overlap at zero pose, every part near the clips.
poses  All named poses, then a grid over the thumb's own range. Wires included.
fit    Path of each clip onto the plate with the CMC yoke still in place, and
       room for the screwdriver behind the two pin screws.
"""
from __future__ import annotations

import argparse
import json
from functools import lru_cache
from itertools import product
from pathlib import Path

import cadquery as cq
import numpy as np
import trimesh
from scipy.spatial import cKDTree

from engineering.overtravel.cmc import clip as K
from engineering.overtravel.cmc import common as C
from handcad.core import place
from slim import profile as S
from slim.wiring import routes, shapes

J, PARENT, CHILD = K.JOINT, 'thumb_opposition', 'thumb_cmc'


def parts() -> dict[str, cq.Shape]:
    """Clips and pins in world millimetres at zero pose. All ride on the parent."""
    F = S.drive_frame(J)
    return {**{f'cmc_{s}_clip': place(K.clip(s), F) for s in K.SIDES},
            **{f'cmc_{s}_pin': place(K.pin(s), F) for s in K.SIDES}}


def shift(side, y, z, x=0.) -> np.ndarray:
    """World transform for a move in the joint frame. z is away from the plate."""
    T = np.eye(4)
    T[:3, 3] = S.drive_frame(J)[:3, :3] @ np.array([x, y, K.SIGN[side] * z])
    return T


def stock(solids):
    gone = {K.replaced(s) for s in K.SIDES}
    return {n: s for n, s in solids.items() if n not in gone and not n.startswith(('loom_', 'tap_'))}


def bench(solids, link) -> dict:
    near = {n: s for n, s in solids.items() if link[n].startswith('thumb') and not n.startswith(('loom_', 'tap_'))}
    new = parts()
    who = {**link, **{n: PARENT for n in new}}
    s = C.Scene({**near, **new}, who, new)
    movers = [n for n in near if link[n] in C.subtree(CHILD)]
    fixed = [n for n in near if n not in movers]
    lo, hi = S._BY_NAME[J].limits
    out = {'limits_deg': [lo, hi]}
    find = lambda against, side, extra=None: C.contact(s, J, movers, against, side, 0. if side < 0 else 40., extra=extra)
    out['released'] = {'back': find(fixed, -1), 'bend': find(fixed, 1)}
    home = {f'cmc_{k}_clip': shift(k, -K.SEAT, -K.SEAT) for k in K.SIDES}
    for k, d in (('back', -1), ('bend', 1)):
        n = f'cmc_{k}_clip'
        out[f'{k}_clip'] = {'as_drawn': find([n], d), 'seated': find([n], d, home), 'other_direction': find([n], -d)}
    # A clip made 3.5 degrees too long must be caught inside the stroke.
    wrong = {f'cmc_{k}_clip': place(K.clip(k, -1.), S.drive_frame(J)) for k in K.SIDES}
    w = C.Scene({**near, **wrong}, who, wrong)
    out['too_long_clip_touches'] = {k: C.contact(w, J, movers, [f'cmc_{k}_clip'], d, 20., reach=5.)
                                    for k, d in (('back', -1), ('bend', 1))}
    # Angle change for 0.05 mm of clip position, measured on the solids.
    out['deg_per_0.05_mm'] = {}
    for k, d in (('back', -1), ('bend', 1)):
        n, base = f'cmc_{k}_clip', out[f'{k}_clip']['seated']['angle_deg']
        out['deg_per_0.05_mm'][k] = {t: round(find([n], d, {n: shift(k, -K.SEAT + y, -K.SEAT + z)})['angle_deg'] - base, 2)
                                     for t, y, z in (('y', .05, 0.), ('z', 0., .05))}
    worst = (9., 0., '')
    for q in np.arange(lo, hi + .5, 1.):
        s.pose({J: q})
        for a, b in product(new, movers):
            worst = min(worst, (s.gap(a, b), float(q), f'{a}/{b}'))
    out['running_gap_mm'] = {'gap': round(worst[0], 3), 'at_deg': worst[1], 'pair': worst[2]}
    return out


def rest(solids, link, covers) -> dict:
    keep, new = {**stock(solids), **covers}, parts()
    keep |= {n: s for n, s in solids.items() if n.startswith(('loom_thumb', 'tap_thumb'))}
    s = C.Scene({**keep, **new}, {n: 'palm' for n in (*keep, *new)}, new)
    s.pose('neutral')
    out, names = {}, list(new)
    for i, a in enumerate(names):
        for b in (*keep, *names[i + 1:]):
            if s.gap(a, b, .8) < .8:
                other = keep.get(b, new.get(b))
                d = new[a].distance(other)
                out[f'{a}/{b}'] = {'gap_mm': round(d, 4), 'overlap_mm3': round(new[a].intersect(other).Volume(), 5) if d < 1e-6 else 0.}
    return out


@lru_cache(maxsize=4)
def _cloud(side) -> np.ndarray:
    v, f = C.mesh(K.clip(side), .03)
    m = trimesh.Trimesh(v, f)
    return np.vstack([v, trimesh.sample.sample_surface_even(m, 6000, seed=1)[0]])


def wire_gap(q, move=(0., 0., 0.), sides=K.SIDES) -> tuple[float, str]:
    """Clip surface to wire surface from dense points, good to about 0.15 mm."""
    F, best = np.linalg.inv(S.drive_frame(J, q)), (99., '')
    for n, x in shapes.world(q).items():
        p = np.asarray(x) @ F[:3, :3].T + F[:3, 3]
        line = np.concatenate([p[:, :-1] + (p[:, 1:] - p[:, :-1]) * t for t in np.linspace(0, 1, 6)[:-1]], axis=1)
        line = line.reshape(-1, 3)
        line = line[np.linalg.norm(line, axis=1) < 45]
        if len(line):
            tree = cKDTree(line)
            for side in sides:
                d = tree.query(_cloud(side) + np.array(move))[0].min() - routes.OD / 2
                best = min(best, (float(d), f'{side}/{n}'))
    return best


def poses(solids, link, covers) -> dict:
    keep, new = {**stock(solids), **covers}, parts()
    who = {**link, **{n: C.cover_link(n) for n in covers}, **{n: PARENT for n in new}}
    s = C.Scene({**keep, **new}, who, new)
    other = [n for n in keep if who[n] != PARENT]

    def nearest(q):
        s.pose(q)
        return min((s.gap(a, b, 2.), f'{a}/{b}') for a in new for b in other)
    out = {'named': {}, 'thumb_range': {}}
    for n, q in S.POSES.items():
        g, w = nearest(q), wire_gap(q)
        out['named'][n] = {'cmc_deg': q[J], 'gap_mm': round(g[0], 3), 'pair': g[1], 'wire_mm': round(w[0], 2), 'wire': w[1]}
    # Thumb alone against the hand at neutral. The hand itself may touch here,
    # so only the clips are judged.
    lim = lambda n: S._BY_NAME[n].limits
    bad, least, count = [], (9., ''), 0
    for o, c, m in product(np.linspace(*lim('thumb_opposition'), 8), np.linspace(*lim(J), 6), np.linspace(*lim('thumb_mcp'), 3)):
        g = nearest({'thumb_opposition': o, J: c, 'thumb_mcp': m})
        count += 1
        least = min(least, (g[0], f'{g[1]} at {o:.0f}/{c:.0f}/{m:.0f}'))
        if g[0] < .1:
            bad.append([round(o), round(c), round(m), g[1]])
    out['thumb_range'] = {'poses': count, 'smallest_gap_mm': round(least[0], 3), 'where': least[1], 'under_0.1': bad}
    return out


def fit(solids, link) -> dict:
    """Slide each clip on with the joint turned out of the way. Nothing else is removed but two screws."""
    new = parts()
    keep = {n: s for n, s in stock(solids).items()}
    who = {**link, **{n: PARENT for n in new}}
    out = {}
    for side in K.SIDES:
        n = f'cmc_{side}_clip'
        s = C.Scene({**keep, n: new[n]}, who, [n])
        rows = {}
        for q in ((65., 45., 20., 0.) if side == 'back' else (-15., 0., 20.)):
            pose = {J: q}
            least = (9., '')
            for t in np.r_[np.arange(0, 3, .25), np.arange(3, 26.1, 1.)]:
                s.pose(pose, {n: shift(side, 0., t)})
                least = min(least, min((s.gap(n, b, 1.), f'{b} at {t:g}') for b in keep))
            wire = min(wire_gap(pose, (0., 0., K.SIGN[side] * t), (side,)) for t in np.arange(0., 26.1, 1.))
            rows[f'{q:g}'] = {'smallest_gap_mm': round(least[0], 3), 'against': least[1],
                              'wire_gap_mm': round(wire[0], 2), 'wire': wire[1]}
        out[side] = {'path': rows}
        # Driver: 2.5 shaft and a 40 mm straight run behind the screw head.
        y, z = K.ear(side)
        F = S.drive_frame(J)
        shaft = place(cq.Solid.makeCylinder(1.25, 40., cq.Vector(-42.3, y, z), cq.Vector(1, 0, 0)), F)
        d = C.Scene({**keep, 'driver': shaft}, {**who, 'driver': PARENT})
        view = {}
        for q in (-15., 0., 30., 65.):
            d.pose({J: q})
            g = min((d.gap('driver', b, 2.), b) for b in keep if 'ear_screw' not in b)
            I = np.linalg.inv(S.drive_frame(J, {J: q}))
            w = 99.
            for x in shapes.world({J: q}).values():
                p = np.asarray(x).reshape(-1, 3) @ I[:3, :3].T + I[:3, 3]
                on = (p[:, 0] < -2.3) & (p[:, 0] > -42.3)
                if on.any():
                    w = min(w, float(np.hypot(p[on, 1] - y, p[on, 2] - z).min()) - 1.25 - routes.OD / 2)
            view[f'{q:g}'] = {'part_gap_mm': round(g[0], 3), 'part': g[1], 'wire_gap_mm': round(w, 3)}
        out[side]['driver'] = view
    return out


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('step', type=Path)
    p.add_argument('--part', choices=('bench', 'rest', 'poses', 'fit'), required=True)
    p.add_argument('--plate', type=Path, help='446-part Plate assembly STEP')
    p.add_argument('--out', type=Path, required=True)
    a = p.parse_args()
    solids, rows = C.release(a.step)
    link = {n: r['link'] for n, r in rows.items()}
    covers = {n: s for n, s in C.read_step(a.plate).items() if n.startswith('plate_')} if a.plate else {}
    r = {'bench': lambda: bench(solids, link), 'rest': lambda: rest(solids, link, covers),
         'poses': lambda: poses(solids, link, covers), 'fit': lambda: fit(solids, link)}[a.part]()
    a.out.write_text(json.dumps(r, indent=1) + '\n')
    print(json.dumps(r))


if __name__ == '__main__':
    main()
