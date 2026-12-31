"""Checks on the jig solids. Nominal CAD only.

python -m qualification.opposition_wire_jig.check frames --snapshot DIR --wires DIR --predicted DIR
python -m qualification.opposition_wire_jig.check motion
python -m qualification.opposition_wire_jig.check access
python -m qualification.opposition_wire_jig.check wires --predicted DIR
python -m qualification.opposition_wire_jig.check views --predicted DIR
python -m qualification.opposition_wire_jig.check limit --predicted DIR
python -m qualification.opposition_wire_jig.check collect --out DIR          # results.json from the rest
--snapshot is an .../out folder with slim/mechanism, --wires a slim/wiring folder with the route
under test. Add --dress legacy for the parts on hold, --out DIR to write the result there.
"""
from __future__ import annotations

import argparse
import json
from dataclasses import replace
from pathlib import Path

import cadquery as cq
import numpy as np
import trimesh

from qualification.opposition_wire_jig import jig, predict
from qualification.thumb_wire_jig.check import _overlaps, _seen, flat_radius
from qualification.thumb_wire_jig.export import sha
from slim import electronics
from slim.profile import drive_frame, pose
from slim.wiring import rod, routes, shapes

ANGLES = (-20., 0., 22.5, 75., 85.)                 # on the solver's own 2.5 degree grid


def stored(folder: Path, dress):
    """Solved wires of a slim/wiring folder, only if they were solved for this very route."""
    layout = json.loads((folder / 'summary.json').read_text())['crossings'][jig.JOINT]['layout']
    if not np.allclose(layout, list(vars(jig.route(dress)).values()), atol=1e-9):
        raise ValueError(f'{folder} holds another route: {layout}')
    data = np.load(folder / 'shapes.npz')
    return {round(float(a), 2): np.asarray(x, float) for a, x in
            zip(data[f'{jig.JOINT}.angles'], data[f'{jig.JOINT}.nodes'])}


def frames(snapshot: Path, folder: Path, dress, predicted: Path):
    """Clamps against wire solids built from the stored route, brace against the frozen palm, model against stored wires."""
    out, wires = {}, stored(folder, dress)
    for angle in ANGLES:
        q = pose({jig.JOINT: angle})
        D = drive_frame(jig.JOINT, q)
        to_jig = np.eye(4)
        to_jig[:3, :3] = jig.J
        to_jig = to_jig @ np.linalg.inv(D)
        worst = [0., 0.]
        for w, points in enumerate(shapes._tails(wires[angle]) @ D[:3, :3].T + D[:3, 3]):
            flat = [f for f in electronics.wire(points, moving=True).Faces() if f.geomType() == 'PLANE']
            if len(flat) != 2:
                raise ValueError('Expected two flat wire ends')
            for side, T in (('fixed', np.eye(4)), ('moving', jig.second(angle))):
                C = T @ jig.clamp_frame(side, dress)
                want = np.array([shapes.END, -jig.wire_one_side(side, dress) * routes.OFFSETS[w], -routes.WIRE_X])
                got = []
                for f in flat:
                    c, n = np.array(f.Center().toTuple()), np.array(f.normalAt().toTuple())
                    got.append((((to_jig[:3, :3] @ c + to_jig[:3, 3]) - C[:3, 3]) @ C[:3, :3], (to_jig[:3, :3] @ n) @ C[:3, :3]))
                p, n = min(got, key=lambda g: np.linalg.norm(g[0] - want))
                worst = [max(worst[0], float(np.linalg.norm(p - want))),
                         max(worst[1], float(np.degrees(np.arccos(min(1., abs(n[0]))))))]
        out[f'{angle:g}'] = dict(worst_end_offset_mm=round(worst[0], 4), worst_heading_error_deg=round(worst[1], 3))
    out['stored_route'] = dict(layout=list(vars(jig.route(dress)).values()),
                               **{f'{n}_sha256': sha(folder / n) for n in ('summary.json', 'shapes.npz')})
    mine, apart = np.load(predicted / f'predicted_{dress}.npz'), {}
    for key in mine.files:
        way, a = key.split('_')
        if float(a) in wires:
            apart[key] = float(np.linalg.norm(mine[key] - wires[float(a)], axis=2).max())
    out['jig_model_to_stored_wires_mm'] = {way: dict(worst=round(max(v for k, v in apart.items() if k.startswith(way)), 3),
        over_a_tenth=[k.split('_')[1] for k, v in apart.items() if k.startswith(way) and v > .1]) for way in ('closing', 'opening')}
    m = json.loads((snapshot / 'slim' / 'mechanism' / 'manifest.json').read_text())
    part = {p['name']: p for p in m['parts']}['palm_frame']
    palm = trimesh.load(snapshot / 'slim' / 'mechanism' / part['stl']).apply_transform(np.array(part['world_from_stl']))
    # Points over the straight outer edge. The two rounded corners come from the same source solid.
    S, U = np.meshgrid(np.linspace(2., 23.5, 44), np.linspace(0, 4, 5))
    B = jig.brace_frame()[1]
    p = np.stack([S.ravel(), 0 * S.ravel(), U.ravel()], 1)
    brace = jig.solids(dress)['brace']
    mine = max(brace.distance(cq.Vertex.makeVertex(*map(float, v))) for v in p)
    _, d, _ = trimesh.proximity.closest_point(palm, p @ B[:3, :3].T + B[:3, 3])
    out['brace_edge'] = dict(parts=len(m['parts']), skeleton=m['skeleton_sha256'][:12],
                             jig_to_source_mm=round(float(mine), 4), palm_frame_to_source_mm=round(float(d.max()), 4))
    return out


def motion(dress):
    """Parts and hardware clear over the whole travel, and the arm cannot slip off."""
    hit = {}
    for q in sorted({*jig.STOPS, *range(-20, 86, 5)}):
        every = {**jig.assembly(q, dress), **jig.hardware(q, dress)}
        if found := _overlaps(every, every):
            hit[q] = found
    arm, post, free = jig.solids(dress)['arm'], jig.solids(dress)['fixed_post'], []
    for q in (-20, 33, 85):
        a = arm.moved(jig.matrix(jig.arm_turn(q)))
        if a.moved(cq.Location((0, 0, 1.5))).intersect(post).Volume() < .5:
            free.append(f'{q} lifts off')
        for way in range(0, 360, 15):
            d = np.radians(way)
            if max(a.moved(cq.Location((s * np.cos(d), s * np.sin(d), 0))).intersect(post).Volume() for s in (2., 6., 10.)) < .5:
                free.append(f'{q} slides out at {way}')
    moving = {n: s for n, s in jig.assembly(25, dress).items() if n in ('arm', 'moving_post')}
    moving |= {n: s for n, s in jig.hardware(25, dress).items() if '_moving_' in n}
    way_on = {dz: f for dz in (-1., -3., -5., -7.) if
              (f := _overlaps({n: s.moved(cq.Location((0, 0, dz))) for n, s in moving.items()}, {'fixed_post': post}))}
    # The pin must stand in both the arm and the plate, and only at its own angle.
    pins, plate = [], jig.solids(dress)['plate']
    for q in jig.STOPS:
        pin, a = jig.hardware(q, dress)['screw_pin'], arm.moved(jig.matrix(jig.arm_turn(q)))
        b, r = pin.BoundingBox(), jig.RINGS[jig.STOPS[q]]
        held = b.zmin <= jig.PLATE_LOW + .5 and b.zmax > jig.ARM_TOP
        nudged = [pin.moved(cq.Location((0, 0, 0), (0, 0, 1), d)).intersect(plate).Volume() > .01 for d in (-2., 2.)]
        if not (held and all(nudged) and pin.intersect(a).Volume() < .01):
            pins.append(q)
    play = float(np.degrees((jig.PIN_HOLE - 3.) / min(jig.RINGS)))
    return dict(overlaps=hit, ways_off=free, blocked_when_fitting=way_on, pins_wrong=pins, pin_play_deg=round(play, 2))


def access(dress):
    """Every nut can reach its seat, stays seated without a flat roof, and every screw can take a 2.5 mm key."""
    B, L = jig.brace_frame()[0], jig.clamp_frame('fixed', dress)
    parts, hard, q = jig.assembly(35, dress), jig.hardware(35, dress), 35   # 35 degrees clears the brace
    arm, down = jig.matrix(jig.arm_turn(q)), np.array([0., 0, -1])
    way = dict(fixed=('plate', down), moving=('arm', down), brace=('fixed_post', -B[:3, 1]),
               cap_fixed=('fixed_post', L[:3, 0]), cap_moving=('moving_post', -jig.second(q)[:3, 2]))
    nuts, keys, turns = {}, {}, {}
    for name, nut in ((n[4:], s) for n, s in hard.items() if n.startswith('nut_')):
        part, d = way.get(name) or way[name[:-2]]
        path = [nut.moved(cq.Location(tuple(d * k))).intersect(parts[part]).Volume() for k in np.arange(0, 20.1, .5)]
        nuts[name] = round(max(path), 4)
        # Pulled 0.6 toward the screw head, the nut must hit its roof. That is what it bears on.
        head = jig.screw_places(q, dress)[name][1][:3, 2]
        turns[name] = round(nut.moved(cq.Location(tuple(head * .6))).intersect(parts[part]).Volume(), 3)
    for name, (_, T, _) in jig.screw_places(q, dress).items():
        key = jig._cyl(1.45, jig.HEAD_H + .05, 40.).moved(jig.matrix(T))
        hit = {n: round(v, 3) for n, s in {**parts, **hard}.items() if (v := key.intersect(s).Volume()) > .001}
        if hit:
            keys[name] = hit
    return dict(nut_path_overlap_mm3=nuts, nut_bears_mm3=turns, keys_blocked=keys)


def _sets(predicted, dress):
    data = np.load(predicted / f'predicted_{dress}.npz')
    for q in jig.STOPS:
        for d in ('closing', 'opening'):
            yield q, d, data[f'{d}_{q}']


def wires(predicted, dress):
    """Smallest distance from the free wires to each printed part, and to the seats left off the jig."""
    out = {}
    for q, kind, x in _sets(predicted, dress):
        line = cq.Compound.makeCompound([cq.Wire.makePolygon([cq.Vector(*p) for p in w[2:-2]]) for w in jig.place(x)])
        gap = {n: round(line.distance(s) - routes.OD / 2, 3) for n, s in
               {**jig.assembly(q, dress), **jig.hardware(q, dress)}.items() if 'nut' not in n and n != 'plate'}
        seats = [w for w in routes.obstacles(jig.JOINT, q) if isinstance(w, rod.Can)][2:]
        seat = min(float(w.gap(x[:, 2:-2].reshape(-1, 3))[0].min()) for w in seats) - routes.OD / 2
        out[f'{q} {kind}'] = dict(sorted(gap.items(), key=lambda t: t[1])[:5]) | {'seat not on jig': round(seat, 3)}
    return out


def directions(q):
    """Toward the camera. A is straight down, B square to the orange motor back."""
    return dict(A=np.array([0., 0, 1]), B=jig.second(q)[:3, 2])


def views(predicted, dress):
    """What each photo shows, and what a radius read from it would be."""
    out = {}
    for q, kind, x in _sets(predicted, dress):
        if kind == 'opening':
            continue
        p = jig.place(x)
        k = np.linalg.norm(rod.curvature(p), axis=2)
        w, i = np.unravel_index(k.argmax(), k.shape)
        tris = np.concatenate([np.array([v.toTuple() for v in vs])[np.array(f)] for vs, f in
                               (s.tessellate(.1, .3) for s in {**jig.assembly(q, dress), **jig.hardware(q, dress)}.values())])
        r = dict(true_radius=round(float(1 / k.max()), 2))
        for name, c in directions(q).items():
            flat, usable = flat_radius(p, c)
            r[name] = dict(same_spot_radius=round(float(flat[w, i]), 2) if usable[w, i] else None,
                           tightest_wire_seen=round(float(_seen(p[w, 2:-2], c, tris).mean()), 2),
                           tight_spot_seen=bool(_seen(p[w, i:i + 3], c, tris).any()))
        out[f'{q}'] = r
    return out


def limit(predicted, nodes=87):
    """Can the wires stay under 1.20 mm? Finer wires than the solver's 44 points, which let the wire cut the motor rim.

    One factor at a time around the candidate, at the two worst angles. The assumed 0.50 mm solder height stays.
    """
    data, c, out, keep = np.load(predicted / 'predicted_candidate.npz'), jig.CANDIDATE, {}, (routes.OD, routes.WIRE_X)
    cases = dict(candidate=(c, .63), wire_055=(c, .55), wire_050=(c, .50),
                 slack_35=(replace(c, slack=3.5), .63), slack_45=(replace(c, slack=4.5), .63),
                 exit_11=(replace(c, exit=10.85), .63), exit_16=(replace(c, exit=15.85), .63))
    try:
        for name, (r, od) in cases.items():
            routes.OD, routes.WIRE_X = od, -(routes.REAR + routes.TERM + od / 2)
            h = np.array([routes.wire_length(jig.JOINT, r, o) for o in routes.OFFSETS]) / (nodes - 1)
            for q in (-20, 85):
                old, s, t = data[f'closing_{q}'], np.linspace(0, 1, nodes), np.linspace(0, 1, data[f'closing_{q}'].shape[1])
                x = np.array([[np.interp(s, t, w[:, k]) for k in range(3)] for w in old]).transpose(0, 2, 1)
                x, info = rod.relax(rod.pin(x, routes.start_strip(r), routes.ends(jig.JOINT, q, r), h), h, od,
                                    predict.solids(q), 600, 1e-5)
                got = predict.row(x, q, info['residual'])
                out[f'{name} {q}'] = {k: got[k] for k in ('radius', 'stands_out', 'brace_gap', 'residual')}
    finally:
        routes.OD, routes.WIRE_X = keep
    return out


def collect(folder: Path):
    """The small summary kept in git."""
    read = lambda n: json.loads((folder / f'{n}.json').read_text())
    m, keep = read('manifest'), {str(q) for q in jig.STOPS}
    def model(dress):
        return {k: ({q: r for q, r in v.items() if q in keep} if isinstance(v, dict) else v)
                for k, v in read(f'predicted_{dress}').items()}
    out = dict(manifest={k: v for k, v in m.items() if k not in ('parts', 'legacy_parts')},
               **{g: {n: {k: v for k, v in p.items() if k != 'overhangs'} for n, p in m[g].items()} for g in ('parts', 'legacy_parts')})
    for dress in jig.ROUTES:
        out[dress] = dict(predicted=model(dress), frames=read(f'frames_{dress}'), motion=read(f'motion_{dress}'))
    out['access'] = read('access_candidate')
    out['print'] = {k: v | {'shape_steps': v['shape_steps'][:3]} for k, v in read('printcheck').items()}
    return out | {'wires': read('wires_candidate'), 'views': read('views_candidate'), 'limit': read('limit_candidate')}


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('check', choices=('frames', 'motion', 'access', 'wires', 'views', 'limit', 'collect'))
    p.add_argument('--dress', choices=tuple(jig.ROUTES), default='candidate')
    p.add_argument('--snapshot', type=Path)
    p.add_argument('--wires', type=Path, default=Path('slim/wiring'))
    p.add_argument('--predicted', type=Path)
    p.add_argument('--out', type=Path)
    a = p.parse_args()
    arg = dict(frames=[a.snapshot, a.wires, a.dress, a.predicted], motion=[a.dress], access=[a.dress], wires=[a.predicted, a.dress], views=[a.predicted, a.dress],
               limit=[a.predicted],
               collect=[a.out])[a.check]
    result = globals()[a.check](*arg)
    name = 'results' if a.check == 'collect' else f'{a.check}_{a.dress}'
    if a.out:
        (a.out / f'{name}.json').write_text(json.dumps(result, indent=1) + '\n')
    if a.check != 'collect':
        for k, v in result.items():
            print(name, k, v)
