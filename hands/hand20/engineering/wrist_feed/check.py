"""Check the study route in swept CAD and with sloppy hand placement.

    python -m engineering.wrist_feed.check cad  [--mechanism LABEL=DIR ...] [--step FILE]
    python -m engineering.wrist_feed.check hand|limits|free

cad measures exact distances from the wires and the lashing to the palm, guard
and board, and to every part of each neutral-pose export given.
hand settles the wires again with errors a person could make, limits with larger
ones, and free does it for the released wire lengths. The wires are ideal springs
without friction, set or gravity.
"""
from __future__ import annotations

import argparse
import hashlib
import json
from itertools import combinations
from pathlib import Path

import cadquery as cq
import numpy as np

from engineering.wrist_feed import route
from engineering.wrist_feed.route import GOAL, OD, TAPE_T, TAPE_Y, TAPE_Z, LEGS, ratio

OUT = route.HERE / 'results.json'
SLOT_Z = -2.2                                   # tape underside in the tie slot
KNOT = ((16.95, .9, -.2), (19.35, 2.9, 2.2))    # room kept for a flat knot, thumb side stays clear


def save(key, value):
    d = json.loads(OUT.read_text()) if OUT.exists() else {}
    d[key] = value
    OUT.write_text(json.dumps(d, indent=1) + '\n')


def arcs(x):
    """Smallest radius of the exact arcs the exporter would draw, per wire."""
    from slim.electronics import _arcs
    return np.array([min(e.radius() for e in _arcs(w)[0].Edges() if e.geomType() == 'CIRCLE') for w in x])


def lashing():
    y0, y1 = TAPE_Y
    box = lambda t: cq.Solid.makeBox(LEGS[1] - LEGS[0] + 2*t, y1 - y0, TAPE_Z - SLOT_Z - TAPE_T + 2*t,
                                     cq.Vector(LEGS[0] - t, y0, SLOT_Z + TAPE_T - t))
    outer, inner = box(TAPE_T), box(0)
    turn = lambda s, r: s.fillet(r, cq.Workplane(obj=s).edges('|Y').vals())
    knot = cq.Solid.makeBox(*(np.subtract(KNOT[1], KNOT[0])), cq.Vector(*KNOT[0]))
    return turn(outer, .6).cut(turn(inner, .3)), knot


def turn_at_plug(x, back=3.):
    """Largest wire heading away from the plug axis, this far behind it."""
    out = []
    for w in x:
        s = np.r_[0, np.linalg.norm(np.diff(w[::-1], axis=0), axis=1).cumsum()]
        i = np.searchsorted(s, back)
        t = w[::-1][i-1] - w[::-1][i+1]
        out.append(np.degrees(np.arccos(t[1] / np.linalg.norm(t))))
    return float(max(out))


def summary(x):
    a = arcs(x).reshape(5, 4).min(1)
    n = route.radius(x).reshape(5, 4).min(1)
    return dict(export_arc_radius_mm=a.round(2).tolist(), solved_radius_mm=n.round(2).tolist(),
                worst_radius_mm=round(float(min(a.min(), n.min())), 2),
                worst_inner_over_od=round(float(ratio(min(a.min(), n.min()))), 2),
                turn_3mm_behind_plug_deg=round(turn_at_plug(x), 1),
                length_mm=route.lengths(x).round(2).tolist())


def distance(a, b):
    return float(a.distance(b))


def cad(mechanism=(), step=None):
    from slim import electronics, palm
    old, new = route.production(), route.load()
    wires = [electronics.wire(w) for w in new]
    rows = [cq.Compound.makeCompound(wires[4*i:4*i+4]) for i in range(5)]
    tape, knot = lashing()
    assert all(s.isValid() for s in (*wires, tape))
    parts = {p.name: p.shape for p in [*palm.build(), *electronics._board()]}
    far = lambda s: s.BoundingBox().ymin > 18 or s.BoundingBox().zmax < -9
    parts = {n: s for n, s in parts.items() if not far(s)}
    gaps = {}
    for i, r in enumerate(rows):
        near = sorted((round(distance(r, s), 3), n) for n, s in parts.items()
                      if n not in (f'interposer_j{i+1}', f'interposer_j{i+6}'))
        gaps[f'J{i+1}'] = near[:3]
    frame, guard = parts['palm_frame'], parts['palm_guard']
    wire_gap = min(distance(a, b) for a, b in combinations(wires, 2))
    out = dict(
        production=summary(old), study=summary(new), nearest_parts_mm=gaps,
        wire_to_wire_mm=round(wire_gap, 3),
        crossings_upper_lower=layers(new),
        tape=dict(to_frame_mm=round(distance(tape, frame), 3), to_guard_mm=round(distance(tape, guard), 3),
                  to_wires_mm=round(min(distance(tape, r) for r in rows), 3),
                  knot_to_frame_mm=round(distance(knot, frame), 3), knot_to_guard_mm=round(distance(knot, guard), 3),
                  knot_to_wires_mm=round(min(distance(knot, r) for r in rows), 3),
                  inside_length_mm=round(2 * (LEGS[1] - LEGS[0] + TAPE_Z - SLOT_Z - TAPE_T), 1)))
    for label, folder in (m.split('=', 1) for m in mechanism):
        out.setdefault('exports', {})[label] = against_export(Path(folder), [*rows, tape, knot])
    if step:
        a = cq.Assembly(name='wrist_feed_study')
        for i, r in enumerate(rows):
            a.add(r, name=f'loom_j{i+1}_study')
        a.add(tape, name='lashing_study')
        a.export(str(step))
    save('cad', out)
    return out


def against_export(folder, shapes):
    """Mesh distances to every other part of the exported mechanism."""
    import fcl
    import trimesh

    def mesh_object(m):
        b = fcl.BVHModel()
        b.beginModel(len(m.faces), len(m.vertices))
        b.addSubModel(m.vertices, m.faces)
        b.endModel()
        return fcl.CollisionObject(b)

    raw = (folder / 'manifest.json').read_bytes()
    manifest = json.loads(raw)
    assert manifest['pose'] == 'neutral'
    parts = manifest['parts']
    names = [*(f'J{i+1}' for i in range(5)), 'tape', 'knot']
    mine = []
    for s in shapes:
        V, F = s.tessellate(.01, .15)
        m = trimesh.Trimesh([v.toTuple() for v in V], F, process=False)
        mine.append((m.bounds, mesh_object(m)))
    skip = {'wrist_loom_band', *(f'loom_j{i+1}' for i in range(5))}
    rows, checked = [], 0
    for p in parts:
        if p['name'] in skip:
            continue
        data = (folder / p['stl']).read_bytes()
        assert hashlib.sha256(data).hexdigest() == p['stl_sha256'], p['name']
        checked += 1
        m = trimesh.load(folder / p['stl'])
        m.apply_transform(np.array(p['world_from_stl']))
        other = None
        for n, ((lo, hi), o) in zip(names, mine):
            own = n.startswith('J') and p['name'] in (f'interposer_j{n[1]}', f'interposer_j{int(n[1])+5}')
            if own or np.any(m.bounds[0] > hi + 6) or np.any(m.bounds[1] < lo - 6):
                continue
            other = other or mesh_object(m)
            hit = fcl.collide(o, other, fcl.CollisionRequest(), fcl.CollisionResult())
            d = 0. if hit else fcl.distance(o, other, fcl.DistanceRequest(), fcl.DistanceResult())
            rows.append((round(float(d), 3), n, p['name']))
    rows.sort()
    return dict(manifest_sha256=hashlib.sha256(raw).hexdigest(), parts=len(parts), compared=checked,
                overlaps=[r for r in rows if r[0] <= 0], closest=rows[:4],
                closest_cover=next((r for r in rows if r[2].startswith(('balanced_', 'plate_', 'organic_'))), None))


def _settle(x, L, steps, ends=None):
    """Relax through one or more obstacle sets. Settled means balanced and not stretched."""
    for obstacles in steps:
        for _ in range(4):
            x, info = route.relax(x, L, obstacles, 40, ends, OD)
            if info['residual'] < .3:
                break
    r = route.radius(x).reshape(5, 4).min(1)
    stretch = float(np.abs(route.lengths(x) / L - 1).max())
    ok = bool(info['residual'] < .5 and stretch < 5e-4)
    palm_wall = route.walls(None, gap=0.)[0]
    return dict(settled=ok, meets_goal=bool(ok and ratio(r.min()) >= GOAL), radius_mm=r.round(2).tolist(),
                worst_inner_over_od=round(float(ratio(r.min())), 2),
                palm_gap_mm=round(float(palm_wall.gap(x.reshape(-1, 3))[0].min()) - OD / 2, 2),
                residual=round(info['residual'], 3), stretch=round(stretch, 5))


def _cases(which):
    x = route.load()
    L, a, b = route.lengths(x), x[:, 0].copy(), x[:, -1].copy()
    ends = lambda dz=0., dx=0.: (a, b + [dx, 0, dz])
    # Real palm surface here, not the wider gap the drawn route keeps.
    W = lambda tape_z=TAPE_Z, **k: route.walls(tape_z, gap=.1, **k)
    if which == 'hand':
        return x, {
            'as drawn': (L, [W()], None),
            'not tied': (L, [W(None)], None),
            'all wires 0.8 short': (L - .8, [W()], None),
            'all wires 0.8 long': (L + .8, [W()], None),
            'neighbours 0.8 apart in length': (L + np.tile([.4, -.4], 10), [W()], None),
            'one length mark for each row': (np.repeat(L.reshape(5, 4).mean(1), 4), [W()], None),
            'board 0.3 sideways, 0.3 low': (L, [W()], ends(-.3, .3)),
            'tape loop 1 mm short': (L, [W(4.2)], None),
        }
    return x, {
        'plugs lifted 1.4 with the tie closed': (L, [W()], ends(1.4)),
        'tape loop 1 mm short, wires 0.8 short': (L - .8, [W(4.2)], None),
        'tape pulled down to one layer': (L, [W(4.2), W(3.75)], None),
        'tape at the plug end of the slot': (L, [W(tape_y=(2.28, 3.8))], None),
    }


def _free_cases():
    """The released wires with their own lengths, simply not held straight at the strap."""
    p = route.production()
    s = [np.r_[0, np.linalg.norm(np.diff(w, axis=0), axis=1).cumsum()] for w in p]
    x = np.stack([np.stack([np.interp(np.linspace(0, u[-1], route.NODES), u, w[:, k]) for k in range(3)], 1)
                  for u, w in zip(s, p)])
    L, W = np.array([u[-1] for u in s]), route.walls(3.96, gap=.05)
    lift = (p[:, 0], p[:, -1] + [0, 0, 1.4])
    return x, {'released strap height': (L, [W, W], None),
               'released strap height, plugs lifted 1.4': (L, [W, W], lift)}


def settle(which):
    x, cases = _free_cases() if which == 'free' else _cases(which)
    out = {}
    for name, (L, steps, ends) in cases.items():
        out[name] = _settle(x, L, steps, ends)
        print(name, out[name], flush=True)
    save(which, out)
    return out


def layers(x):
    """Rows that cross in plan view, as (upper, lower) row numbers."""
    out = set()
    for i, j in combinations(range(20), 2):
        if i // 4 == j // 4:
            continue
        p, q = x[i], x[j]
        y = np.linspace(-24, 9, 400)
        at = lambda w, k: np.interp(y, w[:, 1], w[:, k])
        d = at(p, 0) - at(q, 0)
        for n in np.flatnonzero(d[:-1] * d[1:] < 0):
            up = at(p, 2)[n] > at(q, 2)[n]
            out.add((i // 4 + 1, j // 4 + 1) if up else (j // 4 + 1, i // 4 + 1))
    return sorted(out)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('what', choices=('cad', 'hand', 'limits', 'free'))
    p.add_argument('--mechanism', nargs='*', default=[], metavar='LABEL=DIR')
    p.add_argument('--step')
    a = p.parse_args()
    if a.what == 'cad':
        print(json.dumps(cad(a.mechanism, a.step), indent=1))
    else:
        settle(a.what)


if __name__ == '__main__':
    main()
