"""Collect native full-Plate evidence and report the exact registered program.

The program table is an input only. Normal publication requires the independent
working and Plate motion audits, the three matching neutral exports and the
working-hand contact measurements. A verification-only export contains no
motion decision, geometry certificate, load or release.
"""
from __future__ import annotations

import argparse
from hashlib import sha256
import json
from pathlib import Path
from types import SimpleNamespace

import reach_bodies as B
import reach
import numpy as np

HERE = Path(__file__).resolve().parent


def check(ok, why):
    if not ok:
        raise ValueError(why)


def read(path):
    return json.loads(Path(path).read_text())


def digest(data):
    return sha256(data).hexdigest()


def encode(doc, compact=True):
    fmt = {'separators': (',', ':')} if compact else {'indent': 1}
    return (json.dumps(doc, allow_nan=False, **fmt) + '\n').encode()


def write(path, data):
    if path.name == 'waypoints.json':
        raise ValueError('waypoints are read-only')
    if path.exists() and path.read_bytes() == data:
        return
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix('.tmp')
    tmp.write_bytes(data)
    tmp.replace(path)


def register(P, table):
    """Derive the complete 20-axis contact and both approach registers, without rounding."""
    knots = {}
    for path in table['paths']:
        for w in path['waypoints']:
            name, q = w['name'], w['q_deg']
            if name.startswith(('contact_', 'pregrasp_')) or name == 'hero':
                check(knots.setdefault(name,q) == q, 'changed stage ' + name)

    def groups(name):
        return {d: [knots[name][i] for i,j in enumerate(P.JOINTS) if j.startswith(d+'_')] for d in P.DIGITS}
    sets = {}
    for section, prefix, suffix in [('poses','contact_',''), ('pregrasp','pregrasp_',''), ('near','pregrasp_','_near')]:
        sets[section] = {'pinch_'+d: groups(prefix+d+suffix) for d in P.FINGERS}
    return dict(schema='slim.reach.contacts/1', geometry=table['geometry_key'], units='degrees',
                order=['spread or opposition','mcp or cmc','pip or mcp','dip or ip'],
                note='Unloaded targets at finite positive pad gaps. Follow every listed waypoint in order or exact reverse.',
                **sets, hero=groups('hero'))


def collect(src, stem, keys, field):
    rows = [r for file in sorted(src.glob(stem+'-*of*.json')) for r in read(file)]
    by_name = {r[field]:r for r in rows}
    check(len(rows) == len(keys) and set(by_name) == set(keys), 'incomplete or repeated ' + stem)
    return [by_name[k] for k in keys]


def checked_inputs(args, P):
    src = args.work / args.revision
    rec = read(args.work/'cache'/args.revision/'bodies.json')
    key = digest(json.dumps([B.source_hashes(args.root),B.LINEAR,B.ANGULAR,Path(B.__file__).read_text()],
                            sort_keys=True).encode())
    method = reach.code_hash()
    check(rec['key'] == key and rec['revision'] == 'full_plate' and len(rec['bodies']) == 418
          and rec['source_sha256'] == B.source_hashes(args.root) and rec['largest_deviation_mm'] <= .035,
          'missing or stale full Plate geometry')
    check(read(src/'geometry.json') == dict(rec,code_sha256=method), 'method or geometry changed')
    table = reach.audit_table(SimpleNamespace(record=rec,P=P), args, src)
    contacts = encode(register(P, table), compact=False)
    check(contacts == args.contacts.read_bytes(), 'contact register differs from program')
    return rec, table, contacts


def checked_native(args, P):
    rec, table, contacts = checked_inputs(args, P)
    src = args.work / args.revision
    method = reach.code_hash()
    ids = [row['id'] for row in table['paths']]
    checks = collect(src,'verify',ids,'id')
    for entry, row in zip(table['paths'],checks,strict=True):
        inputs = digest(json.dumps([rec,method,entry], sort_keys=True, allow_nan=False).encode())
        check(row['inputs_sha256'] == inputs, 'stale verification ' + row['id'])
        start,end = row['id'].split('>')
        check(('touchdown' in row) == end.startswith('contact_')
              and ('reverse_touchdown' in row) == start.startswith('contact_')
              and row['waypoints'] == len(entry['waypoints']), 'missing or extra witness ' + row['id'])
        check(set(row['lag']['signed']) == {'thumb_lags','fingers_lag'} and row['lag']['out_of_step'] == .1,
              'missing timing check ' + row['id'])
    return rec, table, checks, {'contacts':contacts,'verify':encode(checks)}


def straight_checks(args, P, table, files):
    src = args.work / args.revision
    ids = [r['id'] for r in table['paths']]
    direct = read(src/'direct.json')
    hinges = collect(src, 'hinges', P.JOINTS, 'joint')
    controls = read(src/'controls.json')
    check(len(ids) == len(set(ids)) == 44 and [r['id'] for r in direct] == ids
          and all(type(r['ok']) is bool and r['ok'] == (not r['bad'] and not r['limiter']) for r in direct)
          and len(controls) == len({r['control'] for r in controls}) == 11,
          'missing straight-path or negative control')
    files.update(direct=encode(direct), hinges=encode(hinges), controls=encode(controls))
    return direct, hinges, controls


def checked_binding(args, rec, table, files):
    from slim.architecture import motion_guard as G
    from slim.wiring import shapes, simulate
    from slim import profile as P
    from tools.working_hand import motion as M

    src = args.work / args.revision
    ids = [r['id'] for r in table['paths']]
    direct, hinges, controls = straight_checks(args, P, table, files)
    landing = read(args.landing)
    bound = read(src/'binding.json')
    motion = bound['motion_audits']
    import_keys = dict(bare=412,plate=443,working=416)
    check(set(bound['exports']) == set(import_keys) and all(bound['exports'][k]['parts'] == v
          for k,v in import_keys.items()), 'wrong export inventories')
    check(set(motion) == {'plate','working'} and all(r['moves'] == len(ids) and r['parts'] == import_keys[k]
          for k,r in motion.items()), 'incomplete motion audits')
    for name,guard in (('plate',G), ('working',M)):
        audit = motion[name]
        review = guard.allowlist()
        fields = ('inventory_sha256','method_sha256','scene_sha256','parts')
        check(all(review[k] == audit[k] for k in fields) and set(review['moves']) == set(ids)
              and set(review['hinges']) == set(P.JOINTS), 'changed motion sources or methods for '+name)
        moves = review['moves']
        check(all(moves[p['id']]['waypoints_sha256'] == G._waypoint_sha(p)
                  and moves[p['id']]['method_sha256'] == audit['method_sha256'] for p in table['paths']),
              'changed route in motion records for '+name)
        check(audit['held'] == {k:r['verdict'] for k,r in moves.items() if r['verdict'] != 'clear'}
              and audit['hinges_held'] == {k:r['state'] for k,r in review['hinges'].items() if r['state'] != 'clear'},
              'changed motion verdicts for '+name)
        audit['inventory_file_sha256'] = digest(guard.INVENTORY.read_bytes())
        audit['allowlist_file_sha256'] = digest(guard.ALLOWLIST.read_bytes())
        audit['ring_routes'] = {
            k: {field:moves[k][field] for field in ('verdict','samples','smallest_sampled_gap')}
            for k in ids if 'contact_ring' in k}
        check(len(audit['ring_routes']) == 10, 'incomplete ring evidence')
    check(bound['solids_compared'] == 398 and len(bound['left_to_the_motion_audits']) == 45
          and set(bound['dynamic_sha256']) == set(bound['left_to_the_motion_audits'])
          and set(shapes.world()) <= set(bound['dynamic_sha256']), 'incomplete wire and rigid inventory')
    source = landing['source']
    check(source['method_sha256'] == digest((HERE/'landing.py').read_bytes())
          and source['verify_sha256'] == digest(files['verify'])
          and source['refit_sha256'] == digest((HERE/'refit.py').read_bytes()), 'stale landing or fit replay')
    check(bound['geometry_key'] == rec['key'] == landing['geometry_key']
          and bound['code_sha256'] == reach.code_hash()
          and bound['guard_sha256'] == digest(Path(G.__file__).read_bytes())
          and bound['skeleton_sha256'] == source['skeleton_sha256'] == G.profile_sha()
          and bound['waypoints_sha256'] == landing['waypoints_sha256'] == digest(args.table.read_bytes())
          and bound['wire_stamp'] == source['wire_stamp'] == simulate.stamp()
          and source['parts'] == 416 and set(landing['poses']) == set(P.FINGERS),
          'stale landing, program or motion evidence')
    for k in import_keys:
        expected = source['manifest_sha256'] if k == 'working' else source['parents'][k+'_manifest_sha256']
        check(bound['exports'][k]['manifest_sha256'] == expected, 'different neutral export ' + k)
    files.update(landing=args.landing.read_bytes())
    support_bytes = (args.work/'support.json').read_bytes()
    support = json.loads(support_bytes)
    check(support['key'] == rec['key'] and set(support['poses']) == set(P.FINGERS)
          and support['method_sha256'] == digest((HERE/'support.py').read_bytes())
          and support['verify_sha256'] == digest(files['verify']), 'different support or contact evidence')
    files['support'] = support_bytes
    control = args.work / 'cache' / args.revision / 'selection.json'
    geo = {k:v for k,v in rec.items() if k != 'bodies'} | bound
    if control.is_file():
        geo['cache_selection'] = read(control)
        evidence = support['retained_electronics']
        check(evidence['plate_manifest_sha256'] == geo['exports']['plate']['manifest_sha256']
              and set(evidence['exact_mesh_matches']) == set(geo['cache_selection']['fixed_electronics'])
              and len(evidence['exact_mesh_matches']) == 12, 'incomplete electronics re-export check')
    geo.update({k+'_sha256': digest(v) for k,v in files.items()})
    geo.update(contact_method_sha256=digest((HERE/'landing.py').read_bytes()),
               audit_driver_sha256=digest((HERE/'audit.py').read_bytes()),
               report_sha256=digest(Path(__file__).read_bytes()), released=False)
    files['geometry'] = encode(geo)
    return geo, direct, hinges, controls, landing, support


def why(r):
    if r['ok']:
        return 'pass'
    out = []
    if not r['forward_ok'] or not r['reverse_ok']:
        out.append('pose or clearance')
    if r['mesh_to_exact_mm'] > .05 or r['reversal_shift_mm'] > .041:
        out.append('distance mismatch')
    for sign, check_row in r['lag']['signed'].items():
        if not check_row['clear']:
            out.append(sign.replace('_',' '))
    for k in ('touchdown','reverse_touchdown'):
        t = r.get(k)
        if t and (not t.get('closing') or not all(t['on_pad'].values())):
            out.append(k.replace('_',' '))
    return '**held** (' + ', '.join(out or ['numerical test']) + ')'


def bound_mm(values):
    if any(g['hit'] or g['bound'] is None for g in values):
        return '**held**'
    return f"{min(g['bound'] for g in values):.4f}"


def report(geo, table, checks, direct, hinges, controls, landing, support, strip):
    by = {r['id']:r for r in checks}
    passed = sum(r['ok'] for r in checks)
    joint_fields = ('root_to_own_motor','link_to_parent')
    good_hinges = sum(all(h[k]['ok'] for k in joint_fields) for h in hinges)
    words = []
    w = words.append
    w('# R120 L8 fingertip reach')
    w('')
    w(f"**{passed} of 44 staged paths passed** the Plate reach checks. "
      f"{sum(not r['ok'] for r in direct)} of the same 44 endpoint pairs failed a straight-line screen. "
      f"{good_hinges} of 20 joint sweeps met the independent hinge criterion.")
    w('')
    w('The soft surfaces stop short of contact. The gaps are for an unloaded hand. '
      'No pressure, friction, grip, physical safety or motor approval follows from these results.')
    w('')
    w('## Closest points')
    w('')
    w('Angles are signed lateral and pitch angles in the distal link frame. '
      'Both digits must stay within ±45° laterally and −30° to 80° in pitch. '
      'The final stroke moves the active finger with the thumb fixed. The little finger must also land on its outer flank.')
    w('')
    w('| Finger | Plate CAD gap (mm) | Working STL gap (mm) | Finger angles (°) | Thumb angles (°) | Approach (°) | Cup inset (mm) | Nail or shell gap (mm) | Core gap (mm) |')
    w('|---|---:|---:|---:|---:|---:|---:|---:|---:|')
    fingers = ('index','middle','ring','little')
    def angle(x):
        return f"{x['lateral_deg']:+.2f} / {x['pitch_deg']:+.2f}"
    for d in fingers:
        r = by['rest>contact_'+d]['touchdown']
        z = landing['poses'][d]
        w(f"| {d} | {r['exact_gap_mm']:.5f} | {z['gap_mm']:.5f} | {angle(r['finger'])} | {angle(r['thumb'])} "
          f"| {r['approach_deg']:.2f} | {r['pulp_inset_mm']:.2f} | {r['nail_gap_mm']:.3f} | {r['hard_core_gap_mm']:.3f} |")
    w('')
    count = sum(c['thumb']['feature'] == 'Edge' for c in support['poses'].values())
    cone = max(c[part]['normal_cone_residual'] for c in support['poses'].values() for part in ('finger','thumb'))
    w(f"In {count} of {len(fingers)} pinches the closest point on the thumb pad is an edge. "
      'At an edge, the angle test uses the shortest line between solids. The two adjacent faces have different normals. '
      'Fitting each outward direction as a nonnegative combination of the adjacent face normals gave a largest '
      f"unit-vector residual of {cone:.2g}. The measured gap and edge geometry do not predict a loaded contact patch.")
    w('')
    w('| Finger | Cup feature | Thumb feature | Thumb normal change (°) | Separating planes (mm) | Common volume (mm³) |')
    w('|---|---|---|---:|---:|---:|')
    for d in fingers:
        c = support['poses'][d]
        w(f"| {d} | {c['finger']['feature']} | {c['thumb']['feature']} | {c['thumb']['largest_normal_change_deg']:.3f} "
          f"| {c['support_plane_gap_mm']:.5f} | {c['common_volume_mm3']:.6g} |")
    w('')
    w('The next table gives working-hand triangle distances through the approach. '
      'The final columns count the projected area where separation is within 0.25 mm of the minimum, using two grid sizes. '
      'This describes the local surface shape. Predicting loaded area and pressure would require a material model and a load.')
    w('')
    w('| Finger | Pregrasp (mm) | Near (mm) | Final (mm) | Area on 0.025 mm grid (mm²) | Area on 0.05 mm grid (mm²) |')
    w('|---|---:|---:|---:|---:|---:|')
    for d in fingers:
        r = landing['poses'][d]
        areas = [g['patches'][1]['projected_area_mm2'] for g in r['projection']]
        w(f"| {d} | {r['trace_mm'][0][0]:.4f} | {r['trace_mm'][1][0]:.4f} | {r['gap_mm']:.4f} "
          f"| {areas[0]:.4f} | {areas[1]:.4f} |")
    w('')
    w('The table below checks how the unloaded triangle gap changes near the target. '
      'Each of the eight active joints was perturbed by ±0.0001° independently. '
      'The last column gives the largest difference between the geometric derivative and the centered mesh measurement. '
      'These local derivatives give no allowance for assembly error, wire motion or wear.')
    w('')
    w('| Finger | Most sensitive joint | Signed derivative (mm/°) | Maximum difference (mm/°) |')
    w('|---|---|---:|---:|')
    for d in fingers:
        sensitivity = landing['poses'][d]['separation_sensitivity']
        gradient = sensitivity['tangent_mm_per_deg']
        j = max(gradient, key=lambda joint: abs(gradient[joint]))
        w(f"| {d} | `{j}` | {gradient[j]:+.5f} | {sensitivity['max_abs_difference_mm_per_deg']:.3g} |")
    w('')
    if strip:
        w('![Stages of the four unloaded pinches and the fist](results/strip.png)')
        w('')
        w('The projection highlights the active finger in blue and the thumb in orange. '
          'It uses convex outlines for orientation. Use the numerical distances above for clearance. '
          'The path coordinate `s` runs from 0 to 1 and has no timing units.')
        w('')
    w('## Routes')
    w('')
    signed = [s for r in checks for s in r['lag']['signed'].values()]
    w(f"{sum(s['clear'] for s in signed)} of {len(signed)} signed timing checks cleared. "
      'These checks require positive lower bounds and no joint-limit violations. '
      'Finger-to-finger motion follows the nominal sequence under a common timing offset. '
      'The minima below cover all 44 paths. A hit or a missing bound is shown as a hold.')
    w('')
    w('| Pair group | Nominal lower bound (mm) | Signed-offset lower bound (mm) |')
    w('|---|---:|---:|')
    for k,label in (('fingers','Finger pairs'), ('palm','Palm'), ('thumb','Other thumb-to-finger pairs'),
                    ('target','Active distal pairs including a hard part'), ('touch','Assigned soft pair')):
        nominal = [r[s][k] for r in checks for s in ('forward','reverse') if k in r[s]]
        lagged = [s['gaps'][k] for s in signed if k in s['gaps']]
        values = [bound_mm(v) if v else '–' for v in (nominal,lagged)]
        w(f"| {label} | {values[0]} | {values[1]} |")
    w('')
    w('Follow every listed knot in order or in exact reverse. The regular gap columns show the lowest nominal running '
      'bound across both directions, and the bound for the assigned soft pair where applicable. '
      'Timing columns give the lowest bounds for the thumb, palm and active distal pair at each signed 10% offset. '
      'All gaps are in mm. A dash means no assigned pad pair. Wire clearance is assessed by the separate motion audits.')
    w('')
    w('| Move | Knots | Running | Soft pair | Thumb lags | Fingers lag | Staged | Straight screen |')
    w('|---|---:|---:|---:|---:|---:|---|---|')
    for r,straight in zip(checks, direct, strict=True):
        running = [r[s][k] for s in ('forward','reverse') for k in ('thumb','palm','fingers')]
        pair = [r[s]['touch'] for s in ('forward','reverse') if 'touch' in r[s]]
        skew = [bound_mm(list(r['lag']['signed'][k]['gaps'].values())) for k in ('thumb_lags','fingers_lag')]
        w(f"| `{r['id']}` | {r['waypoints']} | {bound_mm(running)} | {bound_mm(pair) if pair else '–'} "
          f"| {skew[0]} | {skew[1]} | {why(r)} | {'clear' if straight['ok'] else 'held'} |")
    w('')
    w('The straight screen tests clearance and pose limits only. It does not test approach direction, skew or wires. '
      'A clear straight row grants no permission to skip stages.')
    w('')
    w('### Ring arrivals and departures')
    w('')
    w('The timing column gives the lower bound for the assigned pads over both timing signs. '
      'Where a path connects two pinches, that bound includes both endpoints. '
      'The wire columns show the smallest sampled wire gap on the synchronized path. '
      'A timing-offset wire gap cannot be inferred from these samples.')
    w('')
    w('| Move | Ring CAD gap (mm) | Timing bound (mm) | Plate wires (mm) | Working wires (mm) |')
    w('|---|---:|---:|---:|---:|')
    def wire(variant, move):
        info = geo['motion_audits'][variant]['ring_routes'][move]
        if info['verdict'] != 'clear':
            return '**held**'
        return f"{info['smallest_sampled_gap']['loom']['gap_mm']:.4f}"
    for move,r in by.items():
        if 'contact_ring' not in move:
            continue
        hit = r['reverse_touchdown' if move.startswith('contact_ring') else 'touchdown']
        timing = bound_mm([s['gaps']['touch'] for s in r['lag']['signed'].values()])
        w(f"| `{move}` | {hit['exact_gap_mm']:.5f} | {timing} | {wire('plate',move)} | {wire('working',move)} |")
    w('')
    w('## Hinges and controls')
    w('')
    w('Each joint ran through its stops with a sampling interval of at most 1°. '
      'The closest measured pair in each of two groups was rechecked on the exact solids. '
      'Both groups require a positive triangle gap and at least 0.40 mm CAD clearance, allowing 0.000001 mm numerical tolerance.')
    w('')
    w('| Joint | Root to motor (mm) | Link to parent (mm) | Result |')
    w('|---|---:|---:|---|')
    for r in hinges:
        a,b = (r[k] for k in joint_fields)
        w(f"| `{r['joint']}` | {a['exact_mm']:.5f} | {b['exact_mm']:.5f} | "
          f"{'pass' if a['ok'] and b['ok'] else '**held**'} |")
    w('')
    straight_controls = [r for r in controls if 'contact_from' in r]
    misses = sum(not r['ok'] for r in straight_controls)
    w(f"At 81 samples per stroke, **{misses} of {len(straight_controls)} historical collision expectations failed**. "
      'The original tests and their verdicts remain in [controls.json](results/controls.json). '
      'A missed collision expectation grants no clearance for a straight movement.')
    w('')
    for c in controls:
        if 'contact_from' in c:
            state = (f"first detected contact at {c['contact_from']:.4f} and last at {c['contact_to']:.4f} "
                     f"of the stroke, with {c['largest_common_mm3']:.3f} mm³ maximum tested CAD overlap"
                     if c['ok'] else '**no collision detected at those samples**')
            w(f"- The {c['control']} control had {state}.")
        elif 'common_mm3' in c:
            state = 'rejected by the pose rules' if c['limiter'] else 'accepted by the pose rules'
            w(f"- The {c['control']} pose was {state}. Its measured CAD clearance was {c['exact_mm']:.4f} mm "
              f"and the intersecting volume was {c['common_mm3']:.3f} mm³.")
        elif 'short_of_nominal_touch_mm' in c:
            w(f"- The `{c['control']}` control stopped {c['short_of_nominal_touch_mm']:.3f} mm short of touch.")
    w('')
    w('## Geometry and motion evidence')
    w('')
    w(f"The reach cache uses {geo['solids_compared']} Plate solids and 20 motor tail keepouts. "
      f"The largest difference in outer dimensions against the export was {geo['largest_outer_size_difference_mm']:.4f} mm. "
      'The 25 four-wire bundles and 20 rear taps match by manifest and mesh hash in all three exports. '
      'The working hand uses the four shorter bare guard screws. The two full motion audits below check their own wires. '
      'The wire speed estimate is sampled. Their scope is synchronized movement.')
    if 'retained_electronics' in support:
        w('Each of the 12 retained electronic components was also exported from its cached CAD solid. '
          'Every STL matched its counterpart in the complete Plate export byte for byte.')
    w('')
    w('| Neutral export | Parts | Manifest SHA-256 |')
    w('|---|---:|---|')
    for k in ('bare','plate','working'):
        e = geo['exports'][k]
        w(f"| {k} | {e['parts']} | `{e['manifest_sha256']}` |")
    w('')
    w('| Motion audit | Hinges clear | Routes clear | Rigid (mm) | Wires (mm) | Pads (mm) |')
    w('|---|---:|---:|---:|---:|---:|')
    for k,r in geo['motion_audits'].items():
        gaps = r['smallest_sampled_gap_mm']
        w(f"| {k} | {r['hinges_clear']}/20 | {r['moves_clear']}/44 | {gaps['rigid']:.4f} "
          f"| {gaps['loom']:.4f} | {gaps['pads']:.4f} |")
    w('')
    for k,r in geo['motion_audits'].items():
        if r['held'] or r['hinges_held']:
            w(f"**{k} holds** include " + ', '.join(sorted({*r['held'], *r['hinges_held']})) + '.')
            w('')
    w(f"The largest sampled chord error was {geo['largest_deviation_mm']:.5f} mm. "
      f"The largest mesh-to-CAD distance difference was {max(r['mesh_to_exact_mm'] for r in checks):.4f} mm. "
      f"The largest forward/reverse difference was {max(r['reversal_shift_mm'] for r in checks):.4f} mm.")
    w('')
    w(f"Wire stamp `{geo['wire_stamp']}`. Program SHA-256 `{geo['waypoints_sha256']}`. "
      'The complete source, scene, method and result hashes are in [geometry.json](results/geometry.json).')
    return '\n'.join(words)+'\n'


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--root', type=Path, default=HERE.parents[1])
    p.add_argument('--revision', choices=['full_plate'], default='full_plate')
    p.add_argument('--work', type=Path, required=True)
    p.add_argument('--out', type=Path, required=True)
    p.add_argument('--table', type=Path, default=HERE/'results/waypoints.json')
    p.add_argument('--contacts', type=Path, default=HERE/'results/contacts.json')
    p.add_argument('--landing', type=Path)
    group = p.add_mutually_exclusive_group()
    group.add_argument('--verify-only', action='store_true', help='write native verify.json only, without a binding')
    group.add_argument('--direct-only', action='store_true',
                       help='write screen results and their native geometry for the viewer, without a binding')
    args = p.parse_args()
    args.root = B.use_root(args.root)
    from slim import profile as P
    out = args.out/'results'
    if args.direct_only:
        check(not (out/'geometry.json').exists() or read(out/'geometry.json').get('scope') == 'direct_only',
              'choose a separate output for early screens')
        rec, table, contacts = checked_inputs(args, P)
        files = {'contacts':contacts}
        direct, hinges, controls = straight_checks(args, P, table, files)
        geo = {k:v for k,v in rec.items() if k != 'bodies'}
        geo.update(scope='direct_only', released=False, geometry_key=rec['key'],
                   code_sha256=reach.code_hash(), waypoints_sha256=digest(args.table.read_bytes()),
                   audit_driver_sha256=digest((HERE/'audit.py').read_bytes()), report_sha256=digest(Path(__file__).read_bytes()))
        geo.update({k+'_sha256': digest(v) for k,v in files.items()})
        for name, data in files.items():
            write(out/(name+'.json'), data)
        write(out/'geometry.json', encode(geo))
        print(len(direct), 'straight rows, failures', [r['id'] for r in direct if not r['ok']])
        return
    rec, table, rows, files = checked_native(args, P)
    if args.verify_only:
        write(out/'verify.json', files['verify'])
        print(len(rows), 'native rows', sum(r['ok'] for r in rows), 'passed', digest(files['verify']))
        return
    args.landing = args.landing or args.work/'landing.json'
    geo, direct, hinges, controls, landing, support = checked_binding(args,rec,table,files)
    strip = args.work/'strip.png'
    md = report(geo,table,rows,direct,hinges,controls,landing,support,strip.is_file())
    for name, data in files.items():
        write(out/(name+'.json'), data)
    if strip.is_file():
        write(out/'strip.png', strip.read_bytes())
    write(args.out/'RESULTS.md', md.encode())
    print(md.splitlines()[2])


if __name__ == '__main__':
    main()
