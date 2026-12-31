#!/usr/bin/env python3
"""HAND20 Slim reach study. Kinematics only, never a motor command.

    python slim/reach/reach.py solve    --revision links --work DIR [--part 1/2]
    python slim/reach/reach.py merge    --revision links --work DIR
    python slim/reach/reach.py verify   --revision links --work DIR [--part 1/2]
    python slim/reach/reach.py hinges   --revision links --work DIR [--part 1/2]
    python slim/reach/reach.py controls --revision links --work DIR

To check paths that are already published, without solving anything again:

    python slim/reach/reach.py adopt  --revision full_plate --work DIR
    python slim/reach/reach.py direct --revision full_plate --work DIR
    python slim/reach/reach.py bind   --revision full_plate --work DIR --bare EXPORT --plate EXPORT --working EXPORT

`adopt` takes over every angle of results/waypoints.json. `direct` drives each of its moves in one straight
line. `bind` proves that these solids are those of the three exports and of the two motion audits.

`--root` is the HAND20 folder holding slim/ and handcad/ (default: two levels up).
Parts split the work between at most two processes. Every process is one thread.
"""
from __future__ import annotations

import reach_bodies                 # sets the thread caps before NumPy loads
import argparse
from hashlib import sha256
import json
from pathlib import Path
import sys
import time

import numpy as np

HERE = Path(__file__).resolve().parent
TOL, LAG = .02, 1 / 11
STATUS = ('Every listed path was checked clear, forward and reverse, by the motion audits of the 443-part Plate hand and '
          'the 416-part working hand. Ask slim.architecture.motion_guard.staged_move or '
          'tools.working_hand.motion.staged_move, which refuse when anything changed. Nominal geometry and sampled '
          'wires only. No load, grip, physical test or motor approval.')


def audit_table(m, args, out):
    """Read the program lead's table in place. Refuse off-profile or ambiguous paths."""
    import reach_paths as H
    import reach_targets as T
    from slim.reach import load_table
    path = getattr(args, 'table', None) or out / 'waypoints.json'
    table = load_table(path)
    if (table['geometry_key'] != m.record['key'] or table['contract'] != m.record['contract']
            or table['units'] != 'degrees'):
        raise ValueError('geometry, units or joint contract mismatch')
    if [r['id'] for r in table['paths']] != [key(*pair) for pair in H.legs()]:
        raise ValueError('missing, renamed, reordered or repeated move')
    points = dict(table['endpoints'])
    for name, q in points.items():
        if '+fan' not in name and not name.startswith('pregrasp_'):
            if not np.array_equal(q, T.vector(m, name.replace('contact_', 'pinch_'))):
                raise ValueError('off-profile endpoint ' + name)
    for row in table['paths']:
        a, b = row['id'].split('>')
        w = row.get('waypoints', [])
        if not w and not getattr(args, 'table', None):
            continue  # the experimental solver can explicitly report a missing path
        if len(w) < 2 or w[0]['name'] != a or w[-1]['name'] != b or not {a,b} <= points.keys():
            raise ValueError('missing or renamed endpoints of ' + row['id'])
        s = np.array([k['s'] for k in w], float)
        if s[0] != 0 or s[-1] != 1 or not np.all(np.diff(s) > 0):
            raise ValueError('invalid progress on ' + row['id'])
        if row.get('fan') != ('personal' if a.endswith('+fan') else 'slim'):
            raise ValueError('wrong fan convention ' + row['id'])
        for knot in w:
            name, q = knot['name'], knot['q_deg']
            if len(q) != 20 or not np.isfinite(q).all():
                raise ValueError('invalid joint vector ' + name)
            if name in points and q != points[name]:
                raise ValueError('inconsistent endpoint ' + name)
            if name.startswith(('contact_', 'pregrasp_')):
                points[name] = q
        if getattr(args, 'table', None):
            for name, side in [(a, w), (b, w[::-1])]:
                if name.startswith('contact_'):
                    d = T.finger_of(name)
                    tag = '+fan' if name.endswith('+fan') else ''
                    if [k['name'] for k in side[1:3]] != [f'pregrasp_{d}_near{tag}', f'pregrasp_{d}{tag}']:
                        raise ValueError('missing closing or release stage ' + row['id'])
                    idle = [i for i,j in enumerate(m.P.JOINTS) if not j.startswith(d+'_')]
                    if any(side[0]['q_deg'][i] != side[1]['q_deg'][i] for i in idle):
                        raise ValueError('terminal stroke moves another digit ' + name)
    for name, q in points.items():
        if name.startswith(('contact_', 'pregrasp_')) and name.endswith('+fan'):
            d = T.finger_of(name)
            if any(x != y and (not j.endswith('_spread') or j.startswith(d+'_'))
                   for j,x,y in zip(m.P.JOINTS,q,points[name.removesuffix('+fan')],strict=True)):
                raise ValueError('fan changed active digits or idle curl ' + name)
    if getattr(args, 'table', None):
        doc = json.loads((getattr(args, 'contacts', None) or HERE / 'results' / 'contacts.json').read_text())
        if doc['geometry'] != table['geometry_key'] or doc['units'] != 'degrees':
            raise ValueError('wrong contact register')
        for d in m.P.FINGERS:
            for name, kind in [(f'contact_{d}', 'poses'), (f'pregrasp_{d}_near', 'near'), (f'pregrasp_{d}', 'pregrasp')]:
                if points[name] != [v for digit in m.P.DIGITS for v in doc[kind]['pinch_'+d][digit]]:
                    raise ValueError('unregistered approach or contact ' + name)
    return table


def code_hash():
    from slim.architecture import motion_guard as G
    return sha256(b''.join((HERE / f'{n}.py').read_bytes() for n in
                           ('reach', 'reach_bodies', 'reach_model', 'reach_paths', 'reach_targets', 'contact_rules', 'paths'))
                  + Path(G.__file__).read_bytes()
                  + (HERE / 'personal_targets.json').read_bytes()
                  + (HERE / 'legacy_pinches.json').read_bytes()).hexdigest()


def save(path, data):
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix('.tmp')
    tmp.write_text(json.dumps(data, indent=1, allow_nan=False, default=float) + '\n')
    tmp.replace(path)


def split(items, part):
    k, n = map(int, part.split('/'))
    return items[k - 1::n]


def key(a, b):
    return f'{a}>{b}'


def tip_errors(m, name, q):
    """Distance of each skin tip from its Personal landmark, where one exists."""
    import reach_targets as T
    want = T._DATA['tips'].get(name.removesuffix('+fan'))
    tips = m.P.tips(dict(zip(m.P.JOINTS, q)))
    return want and {d: round(float(np.linalg.norm(tips[d] - want[d])), 2) for d in want}


def solve(m, args, out):
    import reach_paths as H
    t0 = time.time()
    E = H.endpoints(m)
    rows, hints, last = [], {}, time.time()
    # Keep both fan variants of a leg in one part, so the first can seed the second.
    for a, b in split(H.legs(tagged=False), args.part):
        for tag in H.tags(a, b):
            A, B = a + tag, b + tag
            direct = H.path_check(m, [E[A], E[B]], A, B, tol=.05)
            row = {'from': A, 'to': B, 'direct': dict(
                ok=direct['ok'], limiter=direct['legs'][0]['limiter'], gaps=H.summary(direct))}
            points, margin = H.assemble(m, E, A, B, hints.get((a, b), ()))
            if points:
                vias = [q for n, q in points if n.startswith('via')]
                hints[a, b] = [vias] if vias else []
                row['points'] = [dict(name=n, q=q.tolist()) for n, q in points]
                row['margin_mm'] = margin
            rows.append(row)
            print('direct', 'ok ' if direct['ok'] else 'BAD', key(A, B), '|',
                  ' '.join(n for n, _ in points) if points else 'NO PATH', '| margin', margin,
                  round(time.time() - last, 1), flush=True)
            last = time.time()
    save(out / f'solve-{args.part.replace("/", "of")}.json',
         dict(endpoints={k: v.tolist() for k, v in E.items()}, legs=rows, seconds=round(time.time() - t0, 1)))


def merge(m, args, out):
    """Join solver parts into the waypoint table used by the verifier and viewer."""
    import reach_paths as H
    parts = [json.loads(p.read_text()) for p in sorted(out.glob('solve-*of*.json'))]
    if any(p['endpoints'] != parts[0]['endpoints'] for p in parts):
        raise SystemExit('Solver parts disagree on the endpoints')
    order = [key(a, b) for a, b in H.legs()]
    rows = sorted((r for p in parts for r in p['legs']), key=lambda r: order.index(key(r['from'], r['to'])))
    if [key(r['from'], r['to']) for r in rows] != order:
        raise SystemExit('Missing or repeated legs, rerun every solver part')
    E, paths = parts[0]['endpoints'], []
    for r in rows:
        if 'points' not in r:
            paths.append({'id': key(r['from'], r['to']), 'status': 'no path found'})
            continue
        q = [p['q'] for p in r['points']]
        turn = [float(abs(np.subtract(b, a)).max()) for a, b in zip(q, q[1:])]
        s = np.r_[0., np.cumsum(turn)] / sum(turn)
        paths.append({'id': key(r['from'], r['to']), 'fan': 'personal' if r['from'].endswith('+fan') else 'slim',
                      'slowest_joint_travel_deg': round(sum(turn), 2),
                      'waypoints': [dict(s=round(float(u), 5), name=p['name'], q_deg=p['q'])
                                    for u, p in zip(s, r['points'])]})
    save(out / 'waypoints.json', dict(
        schema='slim.reach.waypoints/1', revision=m.revision, geometry_key=m.record['key'],
        contract=m.P.CONFIG['schema'], units='degrees', joints=list(m.P.JOINTS),
        rule='Straight joint-space interpolation between listed waypoints only, in the listed order or exactly '
             'reversed. s is normalised path position, equal slowest-joint travel per unit. Not a time law, '
             'not a motor command. Any other interpolation between these poses is unchecked.',
        endpoints={k: v for k, v in E.items()}, paths=paths))
    save(out / 'direct.json', [dict(id=key(r['from'], r['to']), **r['direct']) for r in rows])
    print(len(paths), 'paths', sum('waypoints' not in p for p in paths), 'missing')


def adopt(m, args, out):
    """The published table for this geometry. No angle, name or position is changed."""
    from slim.reach import paths as R
    from slim.architecture import motion_guard as G
    from tools.working_hand import motion as M
    table = R.load_table()
    moves = [a.allowlist()['moves'] for a in (G, M)]       # both raise when their audit is not current
    for row in table['paths']:
        for listed in moves:
            if listed[row['id']]['waypoints_sha256'] != G._waypoint_sha(row):
                raise SystemExit(f"{row['id']}: not the angles of the motion audits")
    head = dict(schema=table['schema'], revision='option_c', geometry_key=m.record['key'], contract=table['contract'],
                status=STATUS)
    save(out / 'waypoints.json', head | {k: v for k, v in table.items() if k not in head})


def direct(m, args, out):
    """Every move of the table in one straight line. A failure is a result here, not an error."""
    import reach_paths as H
    table, rows = audit_table(m, args, out), []
    if table['geometry_key'] != m.record['key']:
        raise SystemExit('Waypoint table belongs to other geometry')
    for path in table['paths']:
        a, b = path['id'].split('>')
        W = path['waypoints']
        if W[0]['q_deg'] != table['endpoints'][a] or W[-1]['q_deg'] != table['endpoints'][b]:
            raise SystemExit(f"{path['id']}: ends differ from the endpoints of the table")
        c = H.path_check(m, [np.array(W[i]['q_deg'], float) for i in (0, -1)], a, b, tol=.05)
        rows.append(dict(id=path['id'], ok=c['ok'], limiter=c['legs'][0]['limiter'], bad=c['legs'][0]['bad'],
                         gaps=H.summary(c)))
        print('direct', 'ok ' if c['ok'] else 'BAD', path['id'], c['legs'][0]['bad'], flush=True)
        save(out / 'direct.json', rows)


def bind(m, args, out):
    """Hold the solids of this model to the exports, and the exports to the two motion audits."""
    from slim.architecture import motion_guard as G
    from slim.wiring import shapes, simulate
    from tools.working_hand import motion as M
    raw = {k: (getattr(args, k) / 'manifest.json').read_bytes() for k in ('bare', 'plate', 'working')}
    E = {k: json.loads(v) for k, v in raw.items()}
    sha = {k: sha256(v).hexdigest() for k, v in raw.items()}
    rows, errors = {k: {p['name']: p for p in e['parts']} for k, e in E.items()}, []
    pins, lists = (G.pinned(), M.pinned()), (G.allowlist(), M.allowlist())
    from slim.reach import DEFAULT_TABLE
    table = audit_table(m, args, out)
    if (args.table or out/'waypoints.json').read_bytes() != DEFAULT_TABLE.read_bytes():
        raise SystemExit('Compile the bind report only for the exact table read by the two guards')
    if any(len(rows[k]) != len(E[k]['parts']) or len(rows[k]) != count
           for k, count in [('bare',412), ('plate',443), ('working',416)]):
        errors.append('incomplete neutral manifest or duplicate part')
    for listed in lists:
        if set(listed['moves']) != {r['id'] for r in table['paths']}:
            errors.append('a motion audit has an incomplete or different route set')
            continue
        for row in table['paths']:
            if listed['moves'][row['id']]['waypoints_sha256'] != G._waypoint_sha(row):
                errors.append(f"{row['id']} changed after its motion audit")
    # The Plate pin holds every mesh by its hash, the working one holds all three manifests.
    if pins[0]['parts'] != G.inventory(E['plate']) or pins[0]['sources_sha256'] != E['plate']['sources_sha256']:
        errors.append('the Plate export is not the audited one')
    if (pins[1]['manifest_sha256'], pins[1]['parents']['bare_manifest_sha256'],
            pins[1]['parents']['plate_manifest_sha256']) != (sha['working'], sha['bare'], sha['plate']):
        errors.append('the exports are not those of the working-hand audit')
    for k, v in m.record['source_sha256'].items():
        if E['plate']['sources_sha256'].get(k, v) != v:
            errors.append(f'{k}: the model was meshed from another version')
    # The model holds each exported solid once, with no other real part. Wires and taps are left to the guard.
    apart = {'loom', 'wire', 'wire bundle', 'lead', 'flex tail', 'rear tap'}
    want = {n for n, p in rows['plate'].items() if p['meta'].get('role') not in apart}
    have = {b['name']: b for b in m.bodies if b['cls'] not in ('tail', 'plan')}
    if set(have) != want:
        errors.append(f'solids differ from the Plate export: {sorted(set(have) ^ want)[:6]}')
    worst = 0.
    for n in sorted(set(have) & want):
        s, p = m.shape(n)[0], rows['plate'][n]
        if have[n]['link'] != p['link'] or abs(s.Volume(1e-6) - p['volume_mm3']) > 1e-5 * p['volume_mm3']:
            errors.append(f'{n}: link or volume differs from the export')
        T = np.array(p['world_from_stl'])
        t = G._stl(args.plate / p['stl'], p['stl_sha256']).reshape(-1, 3) @ T[:3, :3].T + T[:3, 3]
        v = m.verts[[b['name'] for b in m.bodies].index(n)]
        worst = max(worst, float(abs(np.r_[t.min(0) - v.min(0), t.max(0) - v.max(0)]).max()))
    if worst > .06:
        errors.append(f'outer sizes differ from the export by {worst:.3f} mm')
    wires = shapes.world()
    if not (len(wires) == 25 and all(len(x) == 4 for x in wires.values())):
        errors.append('expected 25 four-wire bundles')
    # Co-located parts with the same volume can still have different geometry.
    # Compare every wire and every tap by name, placement, centre and mesh bytes.
    dynamic = set(rows['plate']) - want
    if (dynamic != set(wires) | {'tap_' + j for j in m.P.JOINTS} or len(dynamic) != 45
            or dynamic & set(have)):
        errors.append('the dynamic exclusions of the native model changed')
    dynamic_sha256 = {}
    for n in sorted(dynamic):
        p = rows['plate'][n]
        for k in ('bare', 'plate', 'working'):
            r = rows[k].get(n)
            if (r != p or sha256((getattr(args, k) / r['stl']).read_bytes()).hexdigest() != p['stl_sha256']):
                errors.append(f'{n}: stale {k} wire or rear tap')
        dynamic_sha256[n] = p['stl_sha256']
    differ = sorted(n for n, p in rows['working'].items() if p['stl_sha256'] != rows['plate'][n]['stl_sha256'])
    if differ != [f'palm_guard_{i}_screw' for i in range(1, 5)]:
        errors.append(f'the working hand has other shared solids: {differ[:6]}')
    if errors:
        raise SystemExit('; '.join(errors[:8]))
    audits = {}
    for name, d in zip(('plate', 'working'), lists):
        if set(d['hinges']) != set(m.P.JOINTS):
            raise SystemExit(f'{name} motion audit lacks a hinge check')
        gaps = {k: min(r['smallest_sampled_gap'][k]['gap_mm'] for r in d['moves'].values()
                       if k in r['smallest_sampled_gap']) for k in ('rigid', 'loom', 'pads')}
        audits[name] = dict(parts=d['parts'], hinges_clear=sum(h['state'] == 'clear' for h in d['hinges'].values()),
                            moves=len(d['moves']), moves_clear=sum(r['verdict'] == 'clear' for r in d['moves'].values()),
                            held={k:r['verdict'] for k,r in d['moves'].items() if r['verdict'] != 'clear'},
                            hinges_held={k:r['state'] for k,r in d['hinges'].items() if r['state'] != 'clear'},
                            smallest_sampled_gap_mm=gaps, inventory_sha256=d['inventory_sha256'],
                            scene_sha256=d['scene_sha256'], method_sha256=d['method_sha256'])
    save(out / 'binding.json', dict(
        geometry_key=m.record['key'], code_sha256=code_hash(), guard_sha256=sha256(Path(G.__file__).read_bytes()).hexdigest(),
        waypoints_sha256=sha256((args.table or out/'waypoints.json').read_bytes()).hexdigest(),
        exports={k: dict(variant=E[k]['variant'], parts=len(rows[k]), manifest_sha256=sha[k]) for k in E},
        wire_stamp=simulate.stamp(), skeleton_sha256=G.profile_sha(), solids_compared=len(have),
        largest_outer_size_difference_mm=round(worst, 4), left_to_the_motion_audits=sorted(set(rows['plate']) - want),
        dynamic_sha256=dynamic_sha256, shared_solids_that_differ=differ, motion_audits=audits))
    print(len(have), 'solids equal the Plate export, outer sizes within', round(worst, 4), 'mm')


def lagged(q0, q1, lag):
    """Same leg with fingers and thumb out of step by lag / (1 - lag) of the leg."""
    ts = sorted({0., abs(lag), 1. - abs(lag), 1.})
    def at(t):
        u = np.array([np.clip((t - lag) / (1 - abs(lag)) if lag > 0 else t / (1 - abs(lag)), 0, 1)] * 16
                     + [np.clip((t + lag) / (1 - abs(lag)) if lag < 0 else t / (1 - abs(lag)), 0, 1)] * 4)
        return q0 + u * (q1 - q0)
    return [at(t) for t in ts]


def verify(m, args, out):
    """Recompute every path from the saved table. Shares no state with the solver."""
    import reach_paths as H
    import reach_targets as T
    table = audit_table(m, args, out)
    lag_cache, exact_cache = {}, {}
    method = code_hash()
    checkpoint = out / f'verify-{args.part.replace("/", "of")}.json'
    previous = {}
    if getattr(args, 'resume', False) and checkpoint.is_file():
        previous = {row['id']: row for row in json.loads(checkpoint.read_text())}
    contacts, rows, t0 = {}, [], time.time()
    for path in split(table['paths'], args.part):
        inputs = sha256(json.dumps([m.record, method, path], sort_keys=True, allow_nan=False).encode()).hexdigest()
        if path['id'] in previous and previous[path['id']].get('inputs_sha256') == inputs:
            rows.append(previous[path['id']])
            print('UNCHANGED', path['id'], flush=True)
            continue
        if 'waypoints' not in path:
            rows.append(dict(id=path['id'], ok=False, why='no path found'))
            continue
        a, b = path['id'].split('>')
        points = [np.array(w['q_deg'], float) for w in path['waypoints']]
        fwd = H.path_check(m, points, a, b, tol=TOL, samples=61)
        back = H.path_check(m, points[::-1], b, a, tol=TOL, samples=47)
        F, B = H.summary(fwd), H.summary(back)
        # Same swept geometry, so the two independent brackets must overlap.
        shift = max(abs(F[k]['gap'] - B[k]['gap']) for k in F)
        exact, gap_error = {}, 0.
        for k, g in F.items():
            if g['pair'] is None or any(n.startswith('plan_') for n in g['pair']):
                continue
            i, t = g['leg'], g['t']
            q = points[i] + t * (points[i + 1] - points[i])
            ek = tuple(q), tuple(g['pair'])
            if ek not in exact_cache:
                exact_cache[ek] = m.exact(q, g['pair'])['gap']
            e = exact_cache[ek]
            exact[k] = round(e, 4)
            gap_error = max(gap_error, abs(e - g['gap']))
        slack = np.inf, None
        signed = {}
        for i, (p, q) in enumerate(zip(points, points[1:])):
            meet = [T.finger_of(n) for n, on in ((a, i == 0), (b, i == len(points) - 2))
                    if on and n.startswith('contact_')]
            for lag in (-LAG, LAG):
                sign = 'thumb_lags' if lag < 0 else 'fingers_lag'
                evidence = signed.setdefault(sign, dict(gaps={}, limiters=[], clear=True))
                L = lagged(p, q, lag)
                for sub, (u, v) in enumerate(zip(L, L[1:])):
                    ck = tuple(u), tuple(v), tuple(meet)
                    if ck not in lag_cache:
                        kinds = ('thumb', 'palm', 'target') + (('touch',) if m.nominal_touch == 0. else ())
                        r, _ = m.minimum(u, v, meet, tol=.05, only=kinds)
                        lag_cache[ck] = r, H.limit_check(m, u, v)
                    r, limits = lag_cache[ck]
                    if limits:
                        evidence['limiters'].append(dict(leg=i, sub=sub, **limits))
                        evidence['clear'] = False
                    for k, g in r.items():
                        if k != 'touch' and g['gap'] < slack[0]:
                            slack = g['gap'], k
                        if g['hit'] or g['gap'] <= 0. or g['bound'] is None or g['bound'] <= 0.:
                            evidence['clear'] = False
                        prev = evidence['gaps'].get(k)
                        if prev is None or (g['bound'] or 0.) < (prev['bound'] or 0.):
                            evidence['gaps'][k] = dict(g, leg=i, sub=sub)
        turn = np.sign(np.round(np.diff(points, axis=0), 6))
        swings = [m.P.JOINTS[j] for j in range(20)
                  if len({s for s in turn[:, j] if s}) > 1]
        row = dict(id=path['id'], inputs_sha256=inputs, waypoints=len(points), forward=F, reverse=B, reverse_ok=back['ok'],
                   forward_ok=fwd['ok'], reverse_bad=[r['bad'] for r in back['legs']],
                   reversal_shift_mm=round(shift, 4), exact_mm=exact, mesh_to_exact_mm=round(gap_error, 4),
                   limiter=[r['limiter'] for r in fwd['legs'] + back['legs'] if r['limiter']],
                   lag=dict(out_of_step=round(LAG / (1 - LAG), 4), gap_mm=round(slack[0], 3), kind=slack[1],
                            signed=signed),
                   joints_that_reverse=swings, bad=[r['bad'] for r in fwd['legs']])
        finger = T.finger_of(b) if b.startswith('contact_') else None
        if finger:
            ckey = tuple(points[-2]), tuple(points[-1])
            if ckey not in contacts:
                contacts[ckey] = H.touchdown(m, points[-2], points[-1], finger)
            row['touchdown'] = contacts[ckey]
        if a.startswith('contact_'):
            # Departure is the same closing check with the first leg reversed.
            departure = T.finger_of(a)
            ckey = tuple(points[1]), tuple(points[0])
            if ckey not in contacts:
                contacts[ckey] = H.touchdown(m, points[1], points[0], departure)
            row['reverse_touchdown'] = contacts[ckey]
        row['ok'] = bool(fwd['ok'] and back['ok'] and shift <= 2 * TOL + 1e-3 and gap_error <= .05
                         and slack[0] > 0 and all(x['clear'] for x in signed.values())
                         and all(row[k].get('closing') and all(row[k]['on_pad'].values())
                                 for k in ('touchdown','reverse_touchdown') if k in row))
        rows.append(row)
        save(checkpoint, rows)
        print('PASS' if row['ok'] else 'FAIL', row['id'], len(points),
              {k: (g['gap'], g['bound']) for k, g in F.items()}, 'lag', row['lag']['gap_mm'],
              'shift', row['reversal_shift_mm'], round(time.time() - t0), flush=True)
    save(checkpoint, rows)
    return not all(r['ok'] for r in rows)


def hinges(m, args, out):
    """Each link against its own parent over the whole joint range, one angle at a time."""
    rows, name = [], [b['name'] for b in m.bodies]
    for j in split(list(m.P.JOINTS), args.part):
        J, ids = m.J[j], range(len(m.bodies))
        turning = lambda i: name[i] in (f'{j}_rotor', f'drive_{j}_rotor') or name[i].startswith(f'{j}_rotor_screw')
        housing = lambda i: name[i] in (f'{j}_stator', f'drive_{j}_stator', f'drive_{j}_contacts')
        child = [i for i in ids if m.bodies[i]['link'] == j]
        parent = [i for i in ids if m.bodies[i]['link'] == J.parent and m.bodies[i]['cls'] != 'plan']
        row = dict(joint=j, range_deg=J.limits)
        for label, A, B in (('root_to_own_motor', [i for i in child if not turning(i)], [i for i in parent if housing(i)]),
                            ('link_to_parent', child, [i for i in parent if not housing(i)])):
            a, b = m.group(A), m.group(B)
            def gap(angle):
                D = m.P.delta({j: float(angle)})
                import fcl
                for g in (a, b):
                    g['obj'].setTransform(fcl.Transform(D[g['link']][:3, :3], D[g['link']][:3, 3]))
                return m.query(a, b)

            # These faces run at a near-constant gap. Sweeping the entire range
            # at <=1 degree also includes the actual stops, which matter at DIP.
            angles = np.linspace(*J.limits, int(np.ceil(J.limits[1] - J.limits[0])) + 1)
            (d, u, v), angle = min(((gap(t), t) for t in angles), key=lambda r: r[0][0])
            pair = (name[u], name[v])
            exact = m.exact([angle if k == j else 0. for k in m.P.JOINTS], pair)['gap']
            row[label] = dict(gap_mm=round(d, 4), exact_mm=round(exact, 5),
                              at_deg=round(angle, 3), pair=pair, samples=len(angles),
                              ok=bool(d > 0 and exact >= .40 - 1e-6))
        rows.append(row)
        print(j, row['root_to_own_motor'], row['link_to_parent'], flush=True)
    save(out / f'hinges-{args.part.replace("/", "of")}.json', rows)
    return any(not r[k]['ok'] for r in rows for k in ('root_to_own_motor', 'link_to_parent'))




def controls(m, args, out):
    """Moves and poses that must be caught, kept apart from the recommended paths."""
    import reach_targets as T
    rows, vec = [], lambda n: T.vector(m, n)
    for a, b in (('rest', 'fist'), ('open', 'fist'), ('open', 'pinch_little'), ('open', 'pinch_ring'),
                 ('rest', 'pinch_little')):
        q0, q1 = vec(a), vec(b)
        touch = T.finger_of(b)
        seen, worst = [], (0., None, None)
        ts = np.linspace(0, 1, 81)
        for t in ts:
            for kind, x, y in m.contacts(q0 + t * (q1 - q0), touch):
                seen.append((round(float(t), 4), kind, x, y))
        for t, kind, x, y in seen:
            if not any(n.startswith(('plan_', 'plate_')) or n.endswith('_tail') for n in (x, y)):
                v = m.exact(q0 + t * (q1 - q0), (x, y), volume=True)['common_mm3']
                worst = max(worst, (round(v, 3), t, (x, y)), key=lambda r: r[0])
        rows.append(dict(control=f'straight {a} to {b}', must='collide', contact_from=seen[0][0] if seen else None,
                         contact_to=seen[-1][0] if seen else None, pairs=sorted({(x, y) for _, _, x, y in seen}),
                         largest_common_mm3=worst[0], at=worst[1], pair=worst[2], ok=bool(seen)))
        print(rows[-1], flush=True)
    for label, q in {
            'all four fingers 95/55/40 at zero spread': [0, 95, 55, 40] * 4 + [0] * 4,
            'little finger 95/110/80': [0] * 12 + [0, 95, 110, 80] + [0] * 4}.items():
        q = np.array(q, float)
        r = m.at(q, cap=8.)
        d, pair = min(r.values(), key=lambda x: x[0])
        e = m.exact(q, pair, volume=True)
        rows.append(dict(control=label, limiter=m.allowed(q), nearest=pair, mesh_mm=round(d, 4),
                         exact_mm=round(e['gap'], 4), common_mm3=round(e['common_mm3'], 3)))
        print(rows[-1], flush=True)
    for f in m.P.FINGERS:
        q = T.legacy(m, f)
        rows.append(dict(control=f'legacy pinch_{f}', short_of_nominal_touch_mm=round(
            T.meet_gap(m, q, f) - m.nominal_touch, 3)))
        print(rows[-1], flush=True)
    save(out / 'controls.json', rows)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('step', choices=('solve', 'merge', 'adopt', 'direct', 'bind', 'verify', 'hinges', 'controls'))
    p.add_argument('--root', type=Path, default=HERE.parents[1])
    p.add_argument('--revision', choices=('ref', 'links', 'covered', 'full_plate'), required=True)
    p.add_argument('--work', type=Path, required=True, help='cache and results, outside the source tree')
    p.add_argument('--part', default='1/1')
    p.add_argument('--table', type=Path, help='read the staged program in place for verify, direct and bind')
    p.add_argument('--contacts', type=Path, help='explicit location of the registered poses and approach angles')
    p.add_argument('--resume', action='store_true', help='reuse local verify rows only on identical method, geometry and full-precision input')
    for name in ('bare', 'plate', 'working'):
        p.add_argument(f'--{name}', type=Path, help=f'neutral {name} export, for bind')
    a = p.parse_args()
    if a.step == 'bind' and None in (a.bare, a.plate, a.working):
        p.error('bind needs --bare, --plate and --working')
    cache = reach_bodies.build(a.root, a.revision, a.work / 'cache')
    from reach_model import Model
    m = Model(a.root, cache)
    out = a.work / a.revision
    save(out / 'geometry.json', dict(m.record, code_sha256=code_hash()))
    return int(bool(globals()[a.step](m, a, out)))


if __name__ == '__main__':
    sys.exit(main())
