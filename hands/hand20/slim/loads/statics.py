"""Quasi-static loads of the Slim hand from one strict neutral export.

    python -m slim.loads.statics --manifest output/slim/manifest.json --out slim/loads/results

SI inside, slim.profile frames outside. Every ceiling is a motor torque limit
only. It is never a rated load of a bearing, screw, link or fingertip.
"""
from __future__ import annotations

import argparse
import csv
import hashlib
import json
from pathlib import Path

import numpy as np
from numpy.linalg import norm

from slim import profile as P
from slim.loads import ledger
from slim.reach.contact_rules import CORE, covered_contact

G = 9.80665
RATED, PEAK = .35, .90          # J1506 output, published, 1:1 at every hinge
CAPS = {'40pct': .4 * RATED, '60pct': .6 * RATED, 'rated': RATED, 'peak': PEAK}
FACE = P.CONFIG['interface']['root_x'][0] / 1000
MOUNT = np.array([0., -.025, 0.])   # arm face, slim-palm.md
SOFT = float(P.CONFIG['interface']['tip_allowance'])
PAD_R = 8.5                         # nominal pad offset, also used by the sphere control
SPHERE_GATE_MM = .60                # maximum mismatch for the idealized 17 mm model
PROBE = 2.
CHAINS = {d: [j for j in P.joints() if j.digit == d] for d in P.DIGITS}


def _extra(fingers, thumb):
    return P.pose({j.name: a for d, c in CHAINS.items()
                   for j, a in zip(c, thumb if d == 'thumb' else fingers)})


# `reach` and `hook` repeat the baseline study, so the two hands compare.
POSES = {**{k: v for k, v in P.POSES.items() if k != 'pinch'},   # pinch repeats pinch_index
         'reach': _extra((0, 40, 0, 0), (25, 10, 0, 0)),
         'hook': _extra((0, 5, 85, 55), (25, 15, 50, 45))}


def world(T, point):
    return T[:3, 3] / 1000 + T[:3, :3] @ point


def chain(digit, q, model):
    """Pivots, signed axes, drive outputs and first mass moments about pivots."""
    F, C = P.frames(q), CHAINS[digit]
    o = np.array([F[j.name][:3, 3] for j in C]) / 1000
    a = np.array([F[j.name][:3, :3] @ j.axis for j in C])
    u = np.array([P.drive_frame(j.name, q)[:3, 0] for j in C])
    m = np.array([model.links[j.name][0] for j in C])
    c = np.array([world(F[j.name], model.links[j.name][1]) for j in C])
    carried = np.cumsum(m[::-1])[::-1]
    h = np.cumsum((m[:, None] * c)[::-1], 0)[::-1] - carried[:, None] * o
    # The bearing carries its own rotor, so the output face load excludes it.
    rm = np.array([model.rotors[j.name][0] for j in C])
    rc = np.array([world(F[j.name], model.rotors[j.name][1]) for j in C])
    fm = carried - rm
    fh = h - rm[:, None] * (rc - o) - fm[:, None] * FACE * u
    return dict(F=F[C[-1].name], o=o, a=a, u=u, m=carried, h=h, fm=fm, fh=fh, names=[j.name for j in C])


def worst_bend(u, h):
    """Largest |u x (h x g)| over every gravity direction. Exact, by SVD."""
    def skew(v):
        return np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
    return G * np.linalg.svd(skew(u) @ skew(h), compute_uv=False)[0]


def pad_centre(digit, F):
    return world(F, np.array([0, P.lengths(digit)[2] - PAD_R, 0]) / 1000)


def contacts(digit, F, tips, other=None):
    """name -> (skin point, force direction on the finger) in world metres.

    end   finished skin tip, 2 mm past the hard core, pushed dorsally
    pad   palmar skin crest, one pad radius behind the tip, pushed dorsally
    pinch optional 17 mm surrogate for tangency controls only. Actual load
          inputs use the two outer-surface witnesses from reach verification.
    """
    length = P.lengths(digit)[2]
    out = {'end': (world(F, np.array([0, tips[digit]['end'] + SOFT, 0]) / 1000), F[:3, 2]),
           'pad': (world(F, np.array([0, length - PAD_R, tips[digit]['palmar'] - SOFT]) / 1000), F[:3, 2])}
    if other is not None:
        c = pad_centre(digit, F)
        n = (c - other) / norm(c - other)
        out['pinch'] = c - n * PAD_R / 1000, n
    return out


def ceiling(names, bias, slope, cap):
    """Force that first brings any drive to `cap`, and that drive."""
    if (bias > cap).any():
        return 0., names[int(np.argmax(bias))]
    with np.errstate(divide='ignore'):
        f = np.where(slope > 1e-12, (cap - bias) / np.maximum(slope, 1e-12), np.inf)
    i = int(np.argmin(f))
    return float(f[i]), names[i] if np.isfinite(f[i]) else 'none'


def profile_sha256():
    path = Path(P.__file__).resolve().parent / 'architecture' / 'profile.json'
    return hashlib.sha256(path.read_bytes()).hexdigest() if path.is_file() else None


def sphere_control(q, f):
    """Measure how far the two nominal spheres are from tangency. Never a load input."""
    F = P.frames(q)
    a, b = pad_centre(f, F[f+'_dip']), pad_centre('thumb', F['thumb_ip'])
    error = abs(1000. * norm(a-b) - 2. * PAD_R)
    return dict(mismatch_mm=float(error), tolerance_mm=SPHERE_GATE_MM, tangent=bool(error < SPHERE_GATE_MM))


def _verify_contact(td, f, q):
    """Refuse stale normals or reversed closest points even in a nominally passing row."""
    why = f'invalid reach touchdown for contact_{f}'
    try:
        measured = covered_contact(f, td)
        ledger.need(td['pair'] == [f'plate_{f}_dip_cup', 'thumb_ip_pad'] and td['touch'] == 1.
                    and td['contact_mode'] == ('lateral_opposition' if f == 'little' else 'palmar_pinch')
                    and abs(td['pulp_inset_mm'] - (td['finger']['point_mm'][1] - td['cup_y_min_mm'])) < 1.e-6
                    and td['nominal_mm'] == 0. and td['end_overlap_mm'] == 0.
                    and td['on_pad'] == measured['on_pad'] and all(measured['on_pad'].values())
                    and td['closing'] is True and measured['closing'], why)
        frames = P.frames(q)
        n = np.asarray(td['normal_finger_to_thumb'], dtype=float)
        points = np.asarray(td['world_witness_mm'], dtype=float)
        ledger.need(n.shape == (3,) and abs(norm(n)-1.) <= 1.e-6 and points.shape == (2, 3)
                    and np.allclose(points[1]-points[0], n*td['exact_gap_mm'], atol=1.e-6, rtol=0)
                    and np.allclose(points[1], td['world_point_mm'], atol=1.e-6, rtol=0), why)
        for name, link, point, normal in [('finger', f+'_dip', points[0], n), ('thumb', 'thumb_ip', points[1], -n)]:
            T = frames[link]
            global_point = (T @ [*td[name]['point_mm'], 1.])[:3]
            x, y, z = T[:3, :3].T @ normal
            angles = np.degrees([np.arctan2(x, np.hypot(y,z)), np.arctan2(y, -z)])
            ledger.need(np.allclose(point, global_point, atol=1.e-6, rtol=0)
                        and np.allclose(angles, [td[name]['lateral_deg'], td[name]['pitch_deg']],
                                        atol=1.e-6, rtol=0), why)
    except (KeyError, TypeError, IndexError, ValueError) as exc:
        raise ledger.Rejected(why) from exc


def _verify_route(r):
    """Cross-check the verdict against the stored bounds, including both signs of timing skew."""
    why = f'unverified route evidence for {r["id"]}'
    try:
        lag = r['lag']
        signed = lag['signed']
        ledger.need(r['forward_ok'] is True and r['reverse_ok'] is True and not r['limiter']
                    and not any(r['bad']) and not any(r['reverse_bad'])
                    and len(r['bad']) == len(r['reverse_bad']) == r['waypoints'] - 1
                    and 0. <= r['mesh_to_exact_mm'] <= .05 and 0. <= r['reversal_shift_mm'] <= .041
                    and lag['out_of_step'] == .1 and lag['gap_mm'] > 0.
                    and set(signed) == {'thumb_lags', 'fingers_lag'}, why)
        for direction in ('forward', 'reverse'):
            gaps = r[direction]
            ledger.need(set(gaps) == {'fingers', 'thumb', 'palm', 'target', 'touch'}, why)
            for key, g in gaps.items():
                floor = CORE if key == 'target' else 0. if key == 'touch' else .40
                ledger.need(not g['hit'] and 0. < g['bound'] <= g['gap'] and g['bound'] >= floor, why)
        for check in signed.values():
            ledger.need(check['clear'] is True and not check['limiters']
                        and set(check['gaps']) == {'thumb', 'palm', 'target', 'touch'}
                        and all(not g['hit'] and 0. < g['bound'] <= g['gap'] for g in check['gaps'].values()), why)
    except (KeyError, TypeError, ValueError) as exc:
        raise ledger.Rejected(why) from exc


def reach_pinch_contacts_detailed(reach_dir=None, *, strict=True):
    """Load verified Plate outer-surface pinch touchdowns from slim/reach/results.

    Returns (contacts_by_pose, rejected_by_pose, geometry_key).
    - Always raises ledger.Rejected if reach evidence exists but disagrees with
      the current profile.json SHA-256 (stale reach evidence never accepted).
    - When strict=True (default), raises ledger.Rejected if ANY finger's reach
      paths fail verification (fail-closed release gate).
    - When strict=False (explicit partial mode), omits unqualified pinches from
      contacts_by_pose (never emitting force/load claims for them) and records
      each gated pinch with its exact failure reasons in rejected_by_pose.
    """
    base = Path(reach_dir) if reach_dir is not None else Path(P.__file__).resolve().parent / 'reach' / 'results'
    geom_path, verify_path = base / 'geometry.json', base / 'verify.json'
    ledger.need(geom_path.is_file() and verify_path.is_file(), 'missing reach geometry or verification')
    geom = json.loads(geom_path.read_text())
    expected_sha = profile_sha256()
    got_sha = (geom.get('source_sha256') or {}).get('slim/architecture/profile.json')
    if not expected_sha or got_sha != expected_sha:
        raise ledger.Rejected('stale slim/reach/results/geometry.json: profile.json sha256 differs')
    for name in ('slim/profile.py', 'slim/thumb.py', 'slim/mechanical_digits.py'):
        actual = Path(P.__file__).resolve().parents[1] / name
        ledger.need(actual.is_file() and hashlib.sha256(actual.read_bytes()).hexdigest()
                    == geom['source_sha256'].get(name), f'stale geometry source {name}')
    ledger.need(geom.get('revision') == 'full_plate' and geom.get('contract') == P.CONFIG['schema'],
                'wrong reach revision or contract')
    rows = json.loads(verify_path.read_text())
    contacts_poses = {}
    contacts_path = base / 'contacts.json'
    ledger.need(contacts_path.is_file(), 'missing contacts.json')
    if contacts_path.is_file():
        cdoc = json.loads(contacts_path.read_text())
        if not geom.get('key') or cdoc.get('geometry') != geom.get('key'):
            raise ledger.Rejected('stale contacts.json: geometry key differs from geometry.json')
        ledger.need(cdoc.get('schema') == 'slim.reach.contacts/1' and cdoc.get('units') == 'degrees'
                    and geom.get('skeleton_sha256') == ledger.skeleton_hash(), 'stale reach data')
        for p in (contacts_path, verify_path):
            ledger.need(hashlib.sha256(p.read_bytes()).hexdigest() == geom.get(p.stem+'_sha256'),
                        f'stale {p.name}: evidence hash differs')
        for pname, by_digit in (cdoc.get('poses') or {}).items():
            ledger.need(isinstance(by_digit, dict) and set(by_digit) == set(P.DIGITS),
                        f'incomplete contact angles for {pname}')
            angles = {}
            for d, vals in by_digit.items():
                if d in CHAINS and len(vals) == len(CHAINS[d]):
                    for j, v in zip(CHAINS[d], vals):
                        angles[j.name] = float(v)
            ledger.need(set(angles) == set(P.JOINTS) and angles == P.POSES.get(pname),
                        f'stale or incomplete contact angles for {pname}')
            contacts_poses[pname] = P.pose(angles)
    ledger.need(set(contacts_poses) == {f'pinch_{d}' for d in P.FINGERS}, 'incomplete pinch register')
    ledger.need(len({r['id'] for r in rows}) == len(rows) == 44, 'missing or duplicate reach paths')
    moves = [(s, e) for s in ('open','personal','rest') for e in ('fist', *('contact_'+f for f in P.FINGERS))]
    moves += [('contact_'+a, 'contact_'+b) for a,b in zip(P.FINGERS, P.FINGERS[1:])]
    moves += [('contact_index','fist'), ('contact_middle','fist'), ('open','rest')]
    expected = {f'{a}{t}>{b}{t}' for a,b in moves for t in ('','+fan')} | {'open>hero','rest>hero'}
    ledger.need({r['id'] for r in rows} == expected, 'wrong reach route names')
    out, rejected = {}, {}
    for i, f in enumerate(P.FINGERS):
        starts = ['open', 'personal', 'rest'] + ([f'contact_{P.FINGERS[i-1]}'] if i else [])
        exits = ([f'contact_{P.FINGERS[i+1]}'] if i+1 < len(P.FINGERS) else []) + (['fist'] if i < 2 else [])
        arrivals = {f'{s}{fan}>contact_{f}{fan}' for fan in ('', '+fan') for s in starts}
        releases = {f'contact_{f}{fan}>{s}{fan}' for fan in ('', '+fan') for s in exits}
        required = arrivals | releases
        hits = [r for r in rows if r['id'] in required]
        def witness(r):
            return r.get('touchdown' if r['id'] in arrivals else 'reverse_touchdown')
        ledger.need(len(hits) == len(required) and all(witness(r) for r in hits),
                    f'incomplete reach paths for contact_{f}')
        td = witness(hits[0])
        all_ok = all(r.get('ok') is True for r in hits)
        if not all_ok:
            if strict:
                raise ledger.Rejected(f'unverified reach path for contact_{f}')
            failed_ids = sorted(r['id'] for r in hits if r.get('ok') is not True)
            on_pad = td.get('on_pad') or {}
            rejected[f'pinch_{f}'] = dict(
                ok=False,
                gated=True,
                reason=f'unverified reach path for contact_{f}, pinch excluded',
                failed_paths=failed_ids,
                exact_gap_mm=float(td['exact_gap_mm']),
                contact_mode=td.get('contact_mode'),
                on_pad=on_pad,
                finger_angles_deg={k: td['finger'][k] for k in ('lateral_deg', 'pitch_deg') if k in td.get('finger', {})},
                thumb_angles_deg={k: td['thumb'][k] for k in ('lateral_deg', 'pitch_deg') if k in td.get('thumb', {})},
            )
            continue
        for r in hits:
            _verify_route(r)
            _verify_contact(witness(r), f, contacts_poses['pinch_'+f])
        pt = np.asarray(td['world_point_mm'], dtype=float)
        n_ft = np.asarray(td['normal_finger_to_thumb'], dtype=float)
        ledger.need(abs(norm(n_ft) - 1.0) < 1e-4, f'non-unit reach normal for contact_{f}')
        n_ft = n_ft / norm(n_ft)
        for r in hits[1:]:
            other = witness(r)
            ledger.need(np.allclose(other['world_witness_mm'], td['world_witness_mm'], atol=1e-6, rtol=0)
                        and np.allclose(other['normal_finger_to_thumb'], td['normal_finger_to_thumb'], atol=1e-6, rtol=0),
                        f'inconsistent reach touchdown across paths for contact_{f}')
        pose_key = f'pinch_{f}'
        pose_q = contacts_poses.get(pose_key)
        if pose_q is not None:
            pflags = P.motion_warnings(pose_q)
            if pflags:
                raise ledger.Rejected(f'contacts.json pose {pose_key}: {"; ".join(pflags)}')
        out[pose_key] = dict(
            point_m=pt / 1000.0,
            witness_m=np.asarray(td['world_witness_mm']) / 1000.,
            world_witness_mm=td['world_witness_mm'],
            world_point_mm=pt.tolist(),
            normal_ft=n_ft,
            normal_finger_to_thumb=td['normal_finger_to_thumb'],
            exact_gap_mm=float(td['exact_gap_mm']),
            contact_mode=td['contact_mode'],
            pair=list(td['pair']),
            finger_local_mm=list(td['finger']['point_mm']),
            thumb_local_mm=list(td['thumb']['point_mm']),
            pose_q=pose_q,
        )
    return out, rejected, geom.get('key')


def reach_pinch_contacts(reach_dir=None):
    """Strict default loader: returns (contacts_by_pose, geometry_key) or raises ledger.Rejected."""
    out, _, key = reach_pinch_contacts_detailed(reach_dir, strict=True)
    return out, key


def assess(model, *, reach_contacts=None, reach_dir=None, allow_partial_reach=False):
    joints, tips, wrist = [], [], []
    if reach_contacts is None:
        reach_contacts, _, _ = reach_pinch_contacts_detailed(reach_dir, strict=not allow_partial_reach)
    scope = 'complete' if model.complete else f'WITHOUT {" and ".join(ledger.missing(model))}'
    for label, q_default in POSES.items():
        q = (reach_contacts.get(label) or {}).get('pose_q') or q_default
        flags = P.motion_warnings(q)
        if flags:
            raise ledger.Rejected(f'pose {label}: {"; ".join(flags)}')
        S = {d: chain(d, q, model) for d in P.DIGITS}
        F = P.frames(q)
        total = sum(m for m, _ in model.links.values())
        com = sum(m * world(F[k], c) for k, (m, c) in model.links.items()) / total
        press, pads = np.zeros(6), {}
        partner = label.split('_')[1] if label.startswith('pinch_') else None
        for d, s in S.items():
            hold = G * norm(np.cross(s['a'], s['h']), axis=1)
            bend_g = np.array([worst_bend(u, h) for u, h in zip(s['u'], s['fh'])])
            points = contacts(d, s['F'], model.tips)
            if label in reach_contacts and d in (partner, 'thumb'):
                rc = reach_contacts[label]
                # normal_finger_to_thumb points from finger toward thumb:
                # finger pushes thumb along +n_ft; thumb pushes finger along -n_ft.
                points['pinch_surface'] = (rc['witness_m'][int(d == 'thumb')],
                                           rc['normal_ft'] if d == 'thumb' else -rc['normal_ft'])
            for name, (p, n) in {**points, 'any': (points['end'][0], None)}.items():
                r = p - s['o']
                arm = np.cross(s['a'], r)
                face = r - FACE * s['u']
                if n is None:                  # least favourable direction for each drive
                    slope = norm(arm, axis=1)
                    # r x n can reach length |r| along u x r, which is pure tilt.
                    bend = norm(face, axis=1)
                else:
                    slope = abs(arm @ n)
                    bend = norm(np.cross(s['u'], np.cross(face, n)), axis=1)
                row = dict(pose=label, digit=d, contact=name)
                for cap_name, cap in CAPS.items():
                    row[f'{cap_name}_N'], row[f'{cap_name}_joint'] = ceiling(s['names'], hold, slope, cap)
                row['rated_no_gravity_N'], _ = ceiling(s['names'], 0 * hold, slope, RATED)
                tilt = bend_g + bend * row['rated_N']
                i = int(np.argmax(tilt))
                row.update(tilt_at_rated_Nm=tilt[i], tilt_joint=s['names'][i])
                tips.append(row)
                if name == 'pad':
                    pads = slope, bend
                    f = row['rated_no_gravity_N'] * n
                    press += np.r_[f, np.cross(p - MOUNT, f)]
            for i, j in enumerate(s['names']):
                joints.append(dict(
                    pose=label, joint=j, drive_sign=int(np.sign(s['a'][i] @ s['u'][i])),
                    distal_g=1000 * s['m'][i], gravity_Nm=hold[i], gravity_pct_rated=100 * hold[i] / RATED,
                    pad_lever_mm=1000 * pads[0][i], hold_at_2N_Nm=hold[i] + PROBE * pads[0][i],
                    face_weight_N=G * s['fm'][i], gravity_tilt_Nm=bend_g[i],
                    pad_tilt_lever_mm=1000 * pads[1][i], tilt_at_2N_Nm=bend_g[i] + PROBE * pads[1][i]))
        moment = total * G * norm(com - MOUNT)
        wrist.append(dict(pose=label, scope=scope,
                          mass_g=1000 * total, com_x_mm=1000 * com[0], com_y_mm=1000 * com[1],
                          com_z_mm=1000 * com[2], weight_N=total * G, gravity_mount_Nm=moment,
                          gravity_crease_Nm=total * G * norm(com),
                          five_pads_force_bound_N=total * G + norm(press[:3]),
                          five_pads_mount_bound_Nm=moment + norm(press[3:])))
    return dict(joints=joints, tips=tips, wrist=wrist)


def summary(result, model, source, live, *, reach_contacts=None, reach_geometry_key=None,
            rejected_reach_pinches=None, reach_dir=None, allow_partial_reach=False):
    if reach_contacts is None:
        reach_contacts, rejected_reach_pinches, reach_geometry_key = reach_pinch_contacts_detailed(
            reach_dir, strict=not allow_partial_reach
        )
    rejected_reach_pinches = rejected_reach_pinches or {}
    top = {}
    for r in result['joints']:
        if r['gravity_Nm'] > top.get(r['joint'], r | {'gravity_Nm': -1})['gravity_Nm']:
            top[r['joint']] = r
    low = {c: min((r for r in result['tips'] if r['contact'] == c), key=lambda r: r['rated_N'])
           for c in ('end', 'pad', 'any')}
    pinch = {}
    for r in result['tips']:
        if r['pose'] in rejected_reach_pinches:
            continue
        if r['contact'] == 'pinch_surface' and r['rated_N'] < pinch.get(r['pose'], {'rated_N': np.inf})['rated_N']:
            pinch[r['pose']] = r
    brief = ('pose', 'digit', 'rated_N', 'rated_joint', 'rated_no_gravity_N', 'peak_N')
    pinch_surface = {}
    for label, rc in reach_contacts.items():
        partner = label.split('_')[1]
        q = rc.get('pose_q') or POSES[label]
        rows_s = {r['digit']: r for r in result['tips'] if r['pose'] == label and r['contact'] == 'pinch_surface'}
        if set(rows_s) != {partner, 'thumb'}:
            continue
        arms = {}
        for d in (partner, 'thumb'):
            s = chain(d, q, model)
            n = rc['normal_ft'] if d == 'thumb' else -rc['normal_ft']
            arm = np.cross(s['a'], rc['witness_m'][int(d == 'thumb')] - s['o']) @ n
            arms[d] = {j: round(float(abs(a) * 1000.0), 3) for j, a in zip(s['names'], arm)}
        lim = min(rows_s.values(), key=lambda r: r['rated_N'])
        tilt_lim = max(rows_s.values(), key=lambda r: r['tilt_at_rated_Nm'])
        pinch_surface[label] = dict(
            pair=rc['pair'],
            contact_mode=rc['contact_mode'],
            exact_gap_mm=rc['exact_gap_mm'],
            world_point_mm=rc['world_point_mm'],
            world_witness_mm=rc['world_witness_mm'],
            normal_finger_to_thumb=rc['normal_finger_to_thumb'],
            limiting={b: lim[b] for b in brief},
            by_digit={d: {b: rows_s[d][b] for b in brief if b != 'pose'} | {
                'tilt_at_rated_Nm': rows_s[d]['tilt_at_rated_Nm'],
                'tilt_joint': rows_s[d]['tilt_joint'],
            } for d in (partner, 'thumb')},
            moment_arms_mm=arms,
            worst_tilt_at_rated_Nm=tilt_lim['tilt_at_rated_Nm'],
            worst_tilt_joint=tilt_lim['tilt_joint'],
        )
    profile_sha = profile_sha256()
    worst_tilt = max(result['tips'], key=lambda r: r['tilt_at_rated_Nm'])
    worst_grav_tilt = max(result['joints'], key=lambda r: r['gravity_tilt_Nm'])
    worst_2n_tilt = max(result['joints'], key=lambda r: r['tilt_at_2N_Nm'])
    reach_status = (
        'partial_unqualified_pinches_gated' if rejected_reach_pinches
        else ('complete' if len(pinch_surface) == len(P.FINGERS) else 'none')
    )
    return dict(
        scope=result['wrist'][0]['scope'] + ', bare mechanism',
        released=False, live_cad_checked=live, **source,
        profile_sha256=profile_sha, skeleton_sha256=ledger.skeleton_hash(),
        reach_geometry_key=reach_geometry_key,
        reach_pinch_status=reach_status,
        rejected_reach_pinches=rejected_reach_pinches,
        material_advisories=list(model.advisories),
        torque_Nm=CAPS, massed_parts=model.massed_parts,
        total_mass_g=round(sum(model.groups.values()), 4),
        mass_g_by_group=model.groups, mass_g_from_assumed_density=model.densities,
        density_g_cm3_used=model.density_table,
        moving_g={d: 1000 * sum(model.links[j.name][0] for j in c) for d, c in CHAINS.items()},
        hard_tip_mm=model.tips, soft_layer_mm=SOFT, pad_radius_mm=PAD_R,
        unweighed_reference_parts=len(model.skipped),
        omitted_reference_by_role=model.omitted_by_role,
        omitted_reference_names=model.skipped,
        worst_gravity_Nm={j: [top[j]['gravity_Nm'], top[j]['pose']] for j in P.JOINTS},
        worst_tilt_Nm={
            'gravity': {'Nm': worst_grav_tilt['gravity_tilt_Nm'], 'joint': worst_grav_tilt['joint'], 'pose': worst_grav_tilt['pose']},
            'pad_2N': {'Nm': worst_2n_tilt['tilt_at_2N_Nm'], 'joint': worst_2n_tilt['joint'], 'pose': worst_2n_tilt['pose']},
            'at_rated_tip': {'Nm': worst_tilt['tilt_at_rated_Nm'], 'joint': worst_tilt['tilt_joint'],
                             'pose': worst_tilt['pose'], 'digit': worst_tilt['digit'], 'contact': worst_tilt['contact']},
        },
        lowest_tip={c: {k: r[k] for k in brief} for c, r in low.items()},
        pinch={k: {b: r[b] for b in brief} for k, r in pinch.items()},
        pinch_surface=pinch_surface,
        pinch_model='pinch summarizes the limiting digit of pinch_surface, using the verified CAD normal.',
        pinch_scope='Unloaded gap. Equal and opposite hypothetical forces act at the two CAD witnesses. '
                    'No elastic contact, grip force, pressure, bearing or motor approval.',
        sphere_control={f'pinch_{f}': sphere_control(P.pose('pinch_'+f), f) for f in P.FINGERS},
        worst_wrist=max(result['wrist'], key=lambda r: r['gravity_mount_Nm']))


def write(out, result, brief):
    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    for name, rows in result.items():
        with (out / f'{name}.csv').open('w', newline='') as f:
            w = csv.DictWriter(f, rows[0], lineterminator='\n')
            w.writeheader()
            w.writerows({k: f'{v:.5g}' if isinstance(v, float) else v for k, v in r.items()} for r in rows)

    def tidy(v):
        if isinstance(v, dict):
            return {k: tidy(x) for k, x in v.items()}
        if isinstance(v, list):
            return [tidy(x) for x in v]
        return float(f'{v:.5g}') if isinstance(v, float) else v
    summary_doc = tidy(brief)
    # Preserve the exact reach witness when downstream evidence is joined by value.
    for pose, row in brief['pinch_surface'].items():
        for k in ('exact_gap_mm', 'world_point_mm', 'world_witness_mm', 'normal_finger_to_thumb'):
            summary_doc['pinch_surface'][pose][k] = row[k]
    (out / 'summary.json').write_text(json.dumps(summary_doc, indent=1, allow_nan=False) + '\n')


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--manifest', type=Path, required=True, help='strict neutral Slim mechanism export')
    p.add_argument('--out', type=Path, required=True)
    p.add_argument('--partial', action='store_true', help='allow missing palm or electronics')
    p.add_argument('--skip-live', action='store_true', help='do not rebuild the CAD to look for later edits')
    p.add_argument('--reach-dir', type=Path, default=None,
                   help='optional verified reach results dir (defaults to slim/reach/results)')
    p.add_argument('--table', type=Path, help='program table if stored separately from reach results')
    p.add_argument('--allow-partial-reach', action='store_true',
                   help='gate unqualified reach pinches (no force claim) instead of aborting qualified ones')
    a = p.parse_args(argv)
    try:
        rc, rej, rkey = reach_pinch_contacts_detailed(a.reach_dir, strict=not a.allow_partial_reach)
        root = a.reach_dir or Path(P.__file__).resolve().parent / 'reach' / 'results'
        table = a.table or root/'waypoints.json'
        geo = json.loads((root/'geometry.json').read_text())
        need_sha = lambda path: hashlib.sha256(path.read_bytes()).hexdigest()
        manifest_sha = need_sha(a.manifest)
        ledger.need(table.is_file() and need_sha(table) == geo.get('waypoints_sha256'),
                    'stale or missing registered program')
        if not a.partial:
            ledger.need(manifest_sha == geo.get('exports', {}).get('bare', {}).get('manifest_sha256'),
                        'manifest differs from the neutral mechanism used by the reach binding')
        model = ledger.load(a.manifest, partial=a.partial, live=not a.skip_live)
        ledger.need(need_sha(a.manifest) == manifest_sha, 'manifest changed during CAD check')
        result = assess(model, reach_contacts=rc)
    except ledger.Rejected as e:
        p.exit(1, f'rejected: {e}\n')
    source = dict(manifest_sha256=manifest_sha, reach_verify_sha256=geo['verify_sha256'],
                  reach_contacts_sha256=geo['contacts_sha256'], waypoints_sha256=geo['waypoints_sha256'],
                  reach_binding_sha256=need_sha(root/'geometry.json'), wire_stamp=geo['wire_stamp'])
    brief = summary(result, model, source, not a.skip_live,
                    reach_contacts=rc, reach_geometry_key=rkey, rejected_reach_pinches=rej)
    write(a.out, result, brief)
    print(json.dumps({k: brief[k] for k in ('scope', 'reach_pinch_status', 'mass_g_by_group',
                                            'lowest_tip', 'pinch', 'worst_wrist')}, indent=1))


if __name__ == '__main__':
    main()
