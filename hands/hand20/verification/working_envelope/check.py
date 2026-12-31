"""Do the six wires behind the motors have real room on the bare working hand?

    python -m verification.working_envelope.check NAME --core DIR --plate DIR --tolerance DIR --out DIR
    python -m verification.working_envelope.check guard --core DIR --plate DIR --tolerance DIR --out DIR
    python -m verification.working_envelope.check palm --core DIR --plate DIR --out DIR      # one short recheck
    python -m verification.working_envelope.check merge --core DIR --plate DIR --tolerance DIR --out DIR

`--work DIR` also proves the parts against a built 416-part working hand.
The strict 10.85 result is printed first and is never changed by anything below it.
"""
from __future__ import annotations

import argparse
import itertools
import json
from hashlib import sha256
from pathlib import Path

import fcl
import numpy as np

from slim import profile as P
from slim.architecture import motion_guard as G
from slim.wiring import routes, shapes, simulate  # shapes first: simulate imports it back
from tools.working_protection import cmc_guard

from . import measure as M
from .scene import CURL, R, SIX, Hand, StaleInput, allowed, angles, behind, bvh, frame, gap, local
from .tolerance import CASES, WINDOW, in_window, moving_key, radius

HERE = Path(__file__).parent
MESH = G.MESH + G.LOOM_MESH         # .04, what the true surfaces may stand proud of the meshes, both sides
FAT = routes.LANE / 2 - R           # .085, from the 0.63 jacket to the 0.80 the lane was drawn for
NEED = {'rigid part': .10, 'other wires': .10, 'soft contact': .10, 'solder tap': .10, 'wrist electronics': .10}
CLAMP_N = 400.                      # assumed clamp of one M1.6 screw, near the 0.10 N m maker's ceiling with K = 0.15
RIGID_REAR = .40                    # what a pocket keeps to any part behind it, after build errors
REACH = 12.30                       # the thumb CMC sample must stay inside this, from the motor centre
FLOOR = {'thumb_opposition': 5.3, 'thumb_cmc': 5.2}     # mm bend radius, the live wiring check; 6.9 elsewhere

# Room kept for each wire bundle behind 10.85, in the first motor's drive frame: depth, then the limits of
# Y, Z, (Y+Z)/sqrt2 and (Y-Z)/sqrt2, an eight-sided prism. Drawn round the swept wire with every build error
# and the 0.80 jacket. What makes it real room is the measured gap to the parts around it, tested below.
POCKETS = {
    'index_spread': (.65, (-3.3, 11.7), (-3.3, 10.8), (-3.4, 13.6), (-3.4, 3.3)),
    'middle_spread': (.40, (-3.3, 11.7), (-3.3, 8.5), (-3.4, 12.7), (-2.3, 4.2)),
    'ring_spread': (.45, (-3.4, 12.1), (-3.4, 8.5), (-3.5, 12.8), (-2.3, 4.6)),
    'little_spread': (.60, (-3.4, 13.6), (-3.4, 7.3), (-3.4, 12.8), (-1.9, 6.8)),
    'thumb_opposition': (.70, (-1.2, 13.), (-6.7, 7.8), (-1.7, 11.9), (-1.6, 11.3)),
    'thumb_cmc': (1.45, (-4.7, 11.9), (-13.5, 1.), (-9.2, 5.1), (-3.6, 12.8)),
}
SIDES = np.array([[1., 0.], [0., 1.], [.5 ** .5, .5 ** .5], [.5 ** .5, -.5 ** .5]])


def cases(name, folder):
    """The stored build-error shapes of one crossing. Refuses shapes of other wires."""
    out = {}
    for i, case in enumerate(CASES):
        f = Path(folder) / f'{name}.{i}.npz'
        if case.startswith(('plus', 'window', 'beyond')) and name != 'thumb_cmc':
            continue
        d = np.load(f)
        if str(d['moving_key']) != moving_key() or str(d['case']) != case:
            raise StaleInput(f'{f.name} was solved for other wires')
        out[case] = np.asarray(d['angles'], float), np.asarray(d['nodes'], float)
    return out


def overrun(name, table=None, limit=None):
    """Strict diagnostic: furthest jacket point past 10.85 and its angle."""
    q = angles(name)
    q = q[q <= limit] if limit is not None else q
    return max((float(behind(local(name, a, table=table)).max()), float(a)) for a in q)


def swept(name, tables):
    """Bounds past 10.85 over the travel and every table: furthest reach and the four `SIDES`. 0.80 jacket."""
    pts, peak = [], -np.inf
    for t in (None, *tables):
        for a in angles(name, 5.):
            x = local(name, float(a), table=t)
            over = behind(x) + 2 * FAT
            if not np.isfinite(over).all():
                raise ValueError('nonfinite wire in pocket check')
            peak = max(peak, float(over.max()))
            pts.append(x[over > 0])
    x = np.concatenate(pts)
    if not len(x):
        # No grown geometry crosses the design plane. There are no lateral
        # bounds to measure, even if the wire is exactly tangent to the plane.
        return (peak,)
    grow = R + FAT
    return (float(behind(x).max()) + 2 * FAT, *((float(u.min()) - grow, float(u.max()) + grow) for u in SIDES @ x[:, 1:].T))


def pocket_holds(name, bounds):
    """Smallest wall of the reserved pocket round the swept wire. Negative means the wire leaves it."""
    depth, *sides = POCKETS[name]
    if len(bounds) == 1 and bounds[0] <= 0:
        return -bounds[0]
    if len(bounds) != len(POCKETS[name]):
        raise ValueError('missing pocket bounds')
    return min(depth - bounds[0], *(min(b[0] - s[0], s[1] - b[1]) for s, b in zip(sides, bounds[1:])))


def pocket_solid(name):
    """The pocket as a closed solid in the drive frame."""
    from scipy.spatial import ConvexHull, HalfspaceIntersection
    depth, *sides = POCKETS[name]
    planes = [[*(k * n), -k * v] for n, (lo, hi) in zip(SIDES, sides) for k, v in ((-1, lo), (1, hi))]
    inside = [(sides[0][0] + sides[0][1]) / 2, (sides[1][0] + sides[1][1]) / 2]
    ring = HalfspaceIntersection(np.array(planes), np.array(inside)).intersections
    v = np.array([[x, *p] for x in (routes.OUTER_X - depth, routes.OUTER_X) for p in ring])
    return bvh(v, ConvexHull(v).simplices)


def pocket_ok(p):
    """The wire stays in, parts keep 0.40 and other wires 0.10, after the mesh allowance."""
    wires = p['nearest_wires']
    return bool(p['smallest_wall'] >= 0 and p['nearest_part']['gap'] - MESH >= RIGID_REAR
                and (wires is None or wires['gap'] - MESH >= NEED['other wires']))


def placed(shape, F):
    return fcl.CollisionObject(shape, fcl.Transform(F[:3, :3], F[:3, 3]))


def around(hand, name, solid, T, sweep, skip=lambda k: False, far=6.):
    """Smallest gap from a solid fixed in a drive frame to every other body and wire, over a sweep."""
    best = {}
    for q in sweep:
        if not allowed(q):
            continue
        D, F = P.delta(q), frame(name, q) @ T
        obj = placed(solid, F)
        for k, b in hand.bodies.items():
            if skip(k):
                continue
            c = (b['points'].min(0) + b['points'].max(0)) / 2
            if np.linalg.norm(D[k[0]][:3, :3] @ c + D[k[0]][:3, 3] - F[:3, 3]) > \
                    np.linalg.norm(np.ptp(b['points'], axis=0)) / 2 + 14 + far:
                continue
            d, part = hand.nearest(obj, k, D)
            M._keep(best, part, d, part, q)
        for other, x in M.others(name, q).items():
            if np.linalg.norm(x.reshape(-1, 3) - F[:3, 3], axis=1).min() < 14 + far:
                M._keep(best, other, gap(obj, fcl.CollisionObject(M.thread(x), fcl.Transform())) - R, other, q)
    return sorted(best.values(), key=lambda v: v['gap'])


def some_poses(n=40, seed=7):
    """Named poses and seeded whole-hand poses, for the exposure checks."""
    out = [dict(p) for p in P.POSES.values()]
    rng = np.random.default_rng(seed)
    lo, hi = np.array([P._BY_NAME[j].limits for j in P.JOINTS]).T
    while len(out) < n:
        q = dict(zip(P.JOINTS, map(float, lo + rng.random(len(lo)) * (hi - lo))))
        if allowed(q):
            out.append(q)
    return out


def exposure(hand, name, guard=None):
    flat, balls = [], []
    for i, q in enumerate(some_poses()):
        extra, pts = [], []
        if guard is not None:
            F = frame('thumb_cmc', q)
            extra, pts = [placed(guard['model'], F)], [guard['points'] @ F[:3, :3].T + F[:3, 3]]
        d = M.recess(name, q, M.hull(hand, q, pts))
        if d is not None:
            flat.append(d)
            if not balls or i % 4 == 0:
                balls.append(M.ball(hand, name, q, extra))
    if not flat:
        return dict(below_any_flat_surface=None, largest_ball_that_reaches=0, no_wire_past_design_plane=True)
    return dict(below_any_flat_surface=round(min(flat), 2), largest_ball_that_reaches=max(balls, default=0))


def palm_contact(hand, step=.5, table=None):
    """The thumb opposition wires against the palm frame alone, over the full joint travel to 85.

    Poses alone do not show this: the highest named pose is 74.2. Needs only the two exports, so it can be rerun
    by itself on a changed palm.
    """
    key = next(k for k, b in hand.bodies.items() if 'palm_frame' in b['names'])
    b = hand.bodies[key]
    t = b['points'].reshape(-1, 3, 3)[b['owner'] == b['names'].index('palm_frame')].reshape(-1, 3)
    frame_part = fcl.CollisionObject(bvh(t, np.arange(len(t)).reshape(-1, 3)), fcl.Transform())
    lo, hi = P._BY_NAME['thumb_opposition'].limits
    a = np.linspace(lo, hi, int((hi - lo) / step) + 1)
    g = []
    for v in a:
        w, _ = M.lines_at('thumb_opposition', M.full({'thumb_opposition': float(v)}), table)
        g.append([gap(fcl.CollisionObject(M.thread(x[None]), fcl.Transform()), frame_part) - R for x in w])
    g = np.array(g)
    low = g.min(1)
    first = lambda level: next((round(float(v), 2) for v, d in zip(a, low) if d < level), None)
    i = int(low.argmin())
    return dict(clear_over_full_travel=bool(low.min() >= NEED['rigid part'] + MESH),
                needed_gap_lost_at_deg=first(NEED['rigid part'] + MESH), touches_at_deg=first(0.),
                smallest=round(float(low[i]), 3), at_deg=round(float(a[i]), 1), wire=int(g[i].argmin()) + 1,
                highest_named_pose_deg=max(p['thumb_opposition'] for p in P.POSES.values()))


def bench_rule(errors):
    """The thumb CMC cut window and the 12.30 sample rule, against every case cut inside the window."""
    inside = {c: e for c, e in errors.items() if in_window(c)}
    far = max(inside, key=lambda c: inside[c]['over'])
    tight = min(inside, key=lambda c: inside[c]['radius'])
    return dict(cut_window_mm=list(WINDOW), cases=len(inside), limit_from_motor_centre=REACH,
                furthest=round(-routes.OUTER_X + inside[far]['over'], 3), furthest_case=far,
                reach_ok=bool(-routes.OUTER_X + inside[far]['over'] <= REACH),
                tightest_bend=inside[tight]['radius'], tightest_case=tight,
                under_bend_floor=[c for c, e in inside.items() if e['radius'] < FLOOR['thumb_cmc']],
                outside_the_window={c: e['radius'] for c, e in errors.items() if not in_window(c)})


def crossing(hand, name, folder, random=600):
    tables = cases(name, folder)
    over, at = overrun(name)
    row = dict(crossing=name, fixed_to=P._BY_NAME[name].parent, wires=M.loom_of(name),
               strict_10_85=dict(over=round(over, 4), at_deg=at, passed=bool(over <= 1e-4)))
    row['nominal'] = M.margins(hand, name, M.poses(name, random))
    errors, lowest = {}, {}
    for case, t in tables.items():
        m = M.margins(hand, name, M.corners(name), t)
        errors[case] = dict(over=round(overrun(name, t)[0], 3), radius=round(radius(t[1]), 2),
                            gap=min(v['gap'] for v in m['whole'].values()))
        for k, v in m['whole'].items():
            if k not in lowest or v['gap'] < lowest[k]['gap']:
                lowest[k] = v | dict(case=case)
    row['build_errors'], row['lowest_with_errors'] = errors, lowest
    floor = FLOOR.get(name, 6.9)
    row['bend_floor'] = floor
    row['cases_under_bend_floor'] = [c for c, e in errors.items() if e['radius'] < floor]
    row['kept_after_all'] = {
        k: round(min(lowest.get(k, v)['gap'], v['gap']) - FAT * (2 if k == 'other wires' else 1) - MESH, 3)
        for k, v in row['nominal']['whole'].items()}
    row['room_ok'] = all(v >= NEED[k] for k, v in row['kept_after_all'].items())
    bounds = swept(name, tables.values())
    beside = around(hand, name, pocket_solid(name), np.eye(4), M.poses(name, random // 3, step=5.), lambda k: k[1] in ('tap', 'stator') and k[2] == name)
    row['pocket'] = dict(depth=POCKETS[name][0], y_z_diagonals=POCKETS[name][1:],
                         swept=[round(bounds[0], 3), *([round(v, 2) for v in b] for b in bounds[1:])],
                         smallest_wall=round(pocket_holds(name, bounds), 3),
                         nearest_part=next(v for v in beside if not v['to'].startswith('loom_')),
                         nearest_wires=next((v for v in beside if v['to'].startswith('loom_')), None))
    row['pocket_ok'] = pocket_ok(row['pocket'])
    row['exposure'] = exposure(hand, name)
    if name == 'thumb_opposition':
        row['palm_frame_contact'] = palm_contact(hand) | dict(
            smallest_with_build_errors={c: palm_contact(hand, 2.5, t)['smallest'] for c, t in tables.items()})
    if name == 'thumb_cmc':
        row['bench_rule'] = bench_rule(errors)
    return row


def guard_model(shift=0.):
    v, f = cmc_guard.mesh(cmc_guard.build())
    v = v + [shift, 0, 0]
    return dict(model=bvh(v, f), points=v, faces=f)


def thumb_grid(step=5.):
    """Both big thumb joints over their whole travel, the others at their ends and the fingers straight."""
    lim = lambda j: P._BY_NAME[j].limits
    for o in angles('thumb_opposition', step):
        for c in np.linspace(*lim('thumb_cmc'), 5):
            for m in lim('thumb_mcp'):
                yield M.full(dict(thumb_opposition=float(o), thumb_cmc=float(c), thumb_mcp=m))


def guard(hand, folder, random=600, g=None):
    """The thumb CMC guard against its own link, everything that moves, and the wires with build errors."""
    import cadquery as cq
    name = cmc_guard.JOINT
    shape, g = cmc_guard.build(), g or guard_model()
    replaced = set(cmc_guard.SCREWS)
    link = cmc_guard.LINK
    own, moving = {}, {}
    # Its own link, part by part. It must touch the yoke rim and nothing else.
    F0 = frame(name)
    obj = placed(g['model'], F0)
    for k, b in hand.bodies.items():
        if k[0] != link:
            continue
        tris = b['points'].reshape(-1, 3, 3)
        for i, part in enumerate(b['names']):
            if part not in replaced:
                t = tris[b['owner'] == i].reshape(-1, 3)
                own[part] = round(gap(obj, fcl.CollisionObject(bvh(t, np.arange(len(t)).reshape(-1, 3)), fcl.Transform())), 3)
    for v in around(hand, name, g['model'], np.eye(4),
                    itertools.chain(M.poses(name, random, step=5.), thumb_grid()), lambda k: k[0] == link):
        moving[v['to']] = v
    wires = {}
    for case, t in {'production': None, **cases(name, folder)}.items():
        wires[case] = round(min(gap(placed(g['model'], np.eye(4)), fcl.CollisionObject(M.thread(local(name, float(a), True, t)), fcl.Transform()))
                                for a in angles(name)) - R, 3)
    # Fitted last, straight along the motor axis with the thumb at rest.
    q = M.full({})
    D, slide = P.delta(q), 99.
    body = [k for k in hand.bodies if k[0] != link and np.linalg.norm(hand.bodies[k]['points'].mean(0) - F0[:3, 3]) < 60]
    loose = [M.thread(x) for x in [M.lines_at(name, q)[0], *M.others(name, q).values()]]
    for s in np.arange(.5, 30., .5):
        T = np.eye(4)
        T[0, 3] = -s
        o = placed(g['model'], F0 @ T)
        slide = min(slide, *(gap(o, hand.place(k, D)) for k in body),
                    *(gap(o, fcl.CollisionObject(m, fcl.Transform())) - R for m in loose))
    near = sorted(moving.values(), key=lambda v: v['gap'])
    kept = min(wires.values()) - 2 * FAT - MESH - cmc_guard.FILM - cmc_guard.FIT
    free = near[0]['gap'] - MESH - cmc_guard.FIT
    seat = seating()
    touching = [k for k, v in own.items() if v < .2]
    return dict(status='optional extra part with two M1.6x5 screws, not one of the 416 parts',
                material=cmc_guard.MATERIAL, screw=cmc_guard.SCREW,
                volume_mm3=round(shape.Volume(), 1), solids=len(shape.Solids()), valid=bool(shape.isValid()),
                own_link=dict(sorted(own.items(), key=lambda kv: kv[1])[:4]), touching=touching,
                moving=near[:5], moving_kept=round(free, 3), own_wires=wires, own_wires_kept=round(kept, 3), seating=seat, slide_on=round(slide, 3),
                exposure=exposure(hand, name, g),
                ok=bool(touching == ['thumb_opposition_yoke'] and seat['overlap_with_yoke_mm3'] == 0
                        and seat['gap_to_yoke_sides_at_least'] > cmc_guard.FIT and free >= RIGID_REAR
                        and kept >= RIGID_REAR and slide >= .20
                        and min(v for k, v in own.items() if k not in touching) > cmc_guard.FIT))


def seating():
    """The guard's feet and screws on the live yoke solid, and the pressure under a screw head.

    No torque or preload is known for these screws. The pressure is for one assumed clamp force.
    """
    import cadquery as cq
    from slim import thumb
    yoke = next(p for p in thumb.build() if p.name == 'thumb_opposition_yoke').shape
    F = frame(cmc_guard.JOINT)
    yoke = yoke.moved(cq.Location(cq.Plane(*(tuple(map(float, F[:3, k])) for k in (3, 0, 2)))).inverse)
    g, slab = cmc_guard.build(), .02
    feet, heads = {}, {}
    for name, a in cmc_guard.SCREWS.items():
        base = next(b for h, (_, b) in cmc_guard.POSTS.items() if h == a)
        near = cq.Workplane('YZ', origin=(cmc_guard.SEAT_X - 1., 0, 0)).center(
            *(cmc_guard.PCD_R * np.array([np.cos(np.radians(a)), np.sin(np.radians(a))]))).circle(6.).extrude(2.).val()
        lowered = g.intersect(near).translate(cq.Vector(slab, 0, 0))
        feet[name] = dict(on_rim_mm2=round(lowered.intersect(yoke).Volume() / slab, 2), headings=base)
        heads[name] = round(np.pi / 4 * (cmc_guard.HEAD_D ** 2 - cmc_guard.BORE ** 2), 2)
    ring = min(heads.values())
    seat, ear = (P.CONFIG['interface'][k] for k in ('seat_x', 'stator_ear_x'))
    # Off its seat by 0.50, whatever is closer than that is a side of the yoke, not the seat.
    side = g.translate(cq.Vector(-.5, 0, 0)).distance(yoke)
    return dict(overlap_with_yoke_mm3=round(float(g.intersect(yoke).Volume()), 4),
                gap_to_yoke_sides_at_least=round(float(side), 3), feet=feet,
                head_ring_mm2=ring, assumed_clamp_n=CLAMP_N, pressure_under_head_mpa=round(CLAMP_N / ring),
                stack_mm=dict(foot=cmc_guard.FOOT, yoke=seat[1] - seat[0], ear=ear[1] - ear[0], screw=5.), plastic_in_the_clamp=False)


def digest(*files):
    return sha256(b''.join(Path(f).read_bytes() for f in files)).hexdigest()


def code():
    return digest(*(HERE / f for f in ('scene.py', 'measure.py', 'tolerance.py', 'check.py')), Path(cmc_guard.__file__), Path(G.__file__))


def merge(inputs, out):
    rows = {n: json.loads((out / f'{n}.json').read_text()) for n in (*SIX, 'guard')}
    for n, r in rows.items():
        if r.pop('inputs') != inputs:
            raise StaleInput(f'{n}.json belongs to other inputs')
    g = rows.pop('guard')
    strict = {n: r['strict_10_85'] for n, r in rows.items()}
    return dict(schema='hand20.working_envelope.v2', inputs=inputs,
                strict_10_85_passed=all(s['passed'] for s in strict.values()), strict_10_85=strict,
                opposition_clear_over_full_travel=rows['thumb_opposition']['palm_frame_contact']['clear_over_full_travel'],
                cmc_cut_window_keeps_the_bend=not rows['thumb_cmc']['bench_rule']['under_bend_floor'],
                working_rules=dict(cup_curl_gap_mm=CURL, joint_travel='full, thumb opposition to 85'),
                wires_too_tight_if={n: r['cases_under_bend_floor'] for n, r in rows.items() if r['cases_under_bend_floor']},
                room_ok=all(r['room_ok'] and r['pocket_ok'] for r in rows.values()) and g['ok'],
                crossings=rows, guard=g)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('part', choices=(*SIX, 'guard', 'palm', 'merge'))
    for a in ('core', 'plate', 'work', 'tolerance', 'out'):
        p.add_argument(f'--{a}', type=Path, required=a not in ('work', 'tolerance'))
    a = p.parse_args()
    if a.part != 'palm' and a.tolerance is None:
        p.error('--tolerance is needed')
    a.out.mkdir(parents=True, exist_ok=True)
    hand = Hand(a.core, a.plate, a.work)
    if a.part == 'palm':
        r = palm_contact(hand)
        (a.out / 'palm.json').write_text(json.dumps(r | dict(inputs=hand.inputs), indent=1) + '\n')
        print(json.dumps(r))
        raise SystemExit(0 if r['clear_over_full_travel'] else 1)
    inputs = hand.inputs | dict(tolerance_sha256=digest(*sorted(a.tolerance.glob('*.npz'))), method_sha256=code())
    if a.part == 'merge':
        r = merge(inputs, a.out)
        (a.out / 'results.json').write_text(json.dumps(r, indent=1) + '\n')
        print(json.dumps({k: r[k] for k in ('strict_10_85_passed', 'opposition_clear_over_full_travel',
                                          'cmc_cut_window_keeps_the_bend', 'room_ok')}))
        return
    r = guard(hand, a.tolerance) if a.part == 'guard' else crossing(hand, a.part, a.tolerance)
    (a.out / f'{a.part}.json').write_text(json.dumps(r | dict(inputs=inputs), indent=1) + '\n')
    if a.part == 'guard':
        print(json.dumps({k: v for k, v in r.items() if k != 'moving'}), [(m['to'], m['gap']) for m in r['moving']])
    else:
        print(a.part, 'strict', r['strict_10_85'], 'kept', r['kept_after_all'], 'pocket', r['pocket']['swept'],
              r['pocket']['smallest_wall'], [(m['to'], m['gap']) for m in (r['pocket']['nearest_part'], r['pocket']['nearest_wires'])], r['exposure'],
              'under bend floor', r['cases_under_bend_floor'], r.get('palm_frame_contact', ''), r.get('bench_rule', ''))


if __name__ == '__main__':
    main()
