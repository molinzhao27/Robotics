"""Verify the current working envelope and the two program fixtures offline."""
from __future__ import annotations

import argparse
from pathlib import Path

import numpy as np

from slim import profile as P
from tools.working_program.common import digest, fingerprint, read, require, write
from tools.working_program.reader import Program
from . import binding as B
from . import check as C
from . import receipts
from .scene import SIX, behind, local, loom_of

HERE = Path(__file__).resolve().parent
RECEIPT_FILE = HERE / 'wire_evidence.json'
RECEIPT_SHA256 = 'e59f777730945dc614de477883c703c0040dbcbf0a309184a9ebc41d07cdf988'
FIXTURES = B.ROOT / 'tools' / 'thumbaudit' / 'fixtures'


def wire_record(source=RECEIPT_FILE):
    require(digest(source) == RECEIPT_SHA256, 'changed wire evidence')
    r = read(source)
    require(r['source_sha256'] == receipts.FILES and r['rear']['source_sha256'] == receipts.REAR
            and r['method_sha256'] == C.code() and r['wire_stamp'] == B.STAMP
            and r['rear']['manifest_sha256'] == B.WORKING['manifest.json'], 'unbound wire evidence')
    return r


def program_knots(data):
    """Every ordered route, also in reverse with the opposite sign. No generated trajectories."""
    player = Program(data)
    stations = {'native': {}, 'display': {}}
    cases = counts = 0
    for key in player.paths():
        route = data['routes'][key]
        kind = 'native' if route['standard'] else 'display'
        a, b = key.split('>')
        for sign in (0, -10, 10):
            fwd = player.path(a, b, route['fan'], sign)
            rev = player.path(b, a, route['fan'], -sign)
            require(fwd['id'] == key and not fwd['reversed'] and rev['reversed']
                    and fwd['checked_parent_leg'] == rev['checked_parent_leg'][::-1]
                    and fwd['pad_permission_per_segment'] == rev['pad_permission_per_segment'][::-1]
                    and B.FAILED not in fwd['checked_parent_leg'], 'reversal or permission ' + key)
            for i, (w, back) in enumerate(zip(fwd['waypoints'], rev['waypoints'][::-1], strict=True)):
                q = w['q_deg']
                require(q == back['q_deg'] and abs(w['s'] + back['s'] - 1.) < 1.e-12,
                        'reverse geometry ' + key)
                counts += 2
                stations[kind].setdefault(tuple(q[j] for j in P.JOINTS), (key, sign, i, q))
            cases += 2
    require(cases == data['summary']['timing_cases'] == 336, 'incomplete signed program')
    return stations, cases, counts


def sampled_reach(data):
    """Free span in the first motor frame, at all unique registered and signed knots."""
    stations, cases, counts = program_knots(data)
    cache = {}
    result = {}
    for group, poses in stations.items():
        samples = {}
        for joint in SIX:
            worst = None
            for key, sign, i, q in poses.values():
                a = q[joint]
                if (joint, a) not in cache:
                    p = local(joint, a)
                    d = behind(p)
                    require(np.isfinite(d).all(), 'nonfinite curve ' + joint)
                    lane, ix = np.unravel_index(np.round(d, 9).argmax(), d.shape)
                    cache[joint, a] = float(d[lane, ix]), int(lane) + 1, p[lane, ix]
                over, lane, point = cache[joint, a]
                if worst is None or round(over, 9) > round(worst[0], 9):
                    world = P.drive_frame(joint, q) @ np.r_[point, 1.]
                    worst = over, dict(over=round(over, 6), at_deg=a, lane=lane,
                                       route=key, stress_percent=sign, knot_index=i,
                                       centre_world_mm=np.round(world[:3], 6).tolist())
            samples[joint] = worst[1]
        result[group] = dict(distinct_poses=len(poses), peak_by_crossing=samples)
    return dict(directed_timing_cases=cases, ordered_knots=counts, distinct_joint_angles=len(cache),
                free_span_sag_mm=.0005, design_plane_mm=round(-C.routes.OUTER_X, 6),
                sampling='Every listed knot including signed timing breaks. No bound between knots.',
                **result)


def build(data, witness, manifest, wires):
    parts = {p['name']: p['stl_sha256'] for p in manifest['parts']}
    rear = wires['rear']
    require(parts['palm_frame'] == rear['palm_at_85_deg']['stl_sha256']
            and all(parts[x['part']] == x['stl_sha256'] for x in wires['opposition_foil_contacts'].values())
            and rear['cad_tap_intersections'].keys() <= parts.keys()
            and all(loom_of(j) in parts for j in SIX), 'unregistered mesh witness')
    strict = wires['strict_10_85']
    missed = [k for k in SIX if not strict[k]['passed']]
    trial = wires['cmc_cut_window_study']
    require(missed == list(SIX[:-1]) and trial['cut_authorized'] is False
            and trial['pocket_failures'] and trial['fixed_cap_fits'] < trial['cases'], 'lost physical hold')
    info = B.provenance(data)
    info.update(profile_sha256=B.SKELETON, method_sha256=C.code(), wire_evidence_sha256=RECEIPT_SHA256,
                report_sources_sha256={p.name: digest(p) for p in map(Path, (__file__, B.__file__, receipts.__file__))})
    return dict(schema='hand20.working_envelope.v3', inputs=info,
                scope='Nominal 416 working hand, verified motion receipts and sampled G1 rear reach.',
                physical_release=False, motor_approval=False, room_ok=False, cut_authorized=False,
                strict_10_85_passed=not missed, strict_10_85=strict, failed_crossings=missed,
                monitored_crossings=len(SIX), moving_crossings=15,
                working_rules=dict(cup_curl_gap_mm=C.CURL, required_gap_mm=C.G.NEED),
                program=data['summary'], raw_motion_witnesses=data['measurements']['smallest_sampled_gap'],
                program_rear_reach=sampled_reach(data),
                round_ok=dict(display_only=True, strict_contact_released=False,
                              thumb_pitch_deg=witness['thumb']['pitch_deg'],
                              max_pitch_deg=witness['limits_deg']['pitch'][1],
                              legs=B.display.BATCH, blocked_leg=B.FAILED, blocked_stress_percent=-10,
                              blocked_stage=2, blocked_pair=B.PADS),
                sampled_external_clearance_mm=dict(rigid=rear['sampled_external_rigid']['mm'],
                                                    loom=rear['sampled_external_loom']['mm']),
                cad_overlap_counts=dict(terminals=len(rear['cad_tap_intersections']),
                                        bundles=len(rear['cad_jacket_gaps_mm'])),
                cmc_cut_window_study=trial, palm_at_85_deg=rear['palm_at_85_deg'],
                exclusions=['No physical measurements, fatigue, loads or motor qualification.',
                            'No optional guard or cover included. No qualification of build tolerances.',
                            'Signed timing checks cover only the registered offsets and routes.'])


def verify_report(report, expected):
    require(fingerprint(report) == fingerprint(expected), 'stale or altered working envelope or tip fixture')


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--working-export', type=Path, required=True)
    cli.add_argument('--wire-results', type=Path, help='Optional original wire receipt folder')
    cli.add_argument('--rear-proof', type=Path, help='Optional original rear receipt folder')
    cli.add_argument('--out', type=Path, help='Write a fresh report and fixtures here instead of comparing')
    a = cli.parse_args()
    if bool(a.wire_results) != bool(a.rear_proof):
        cli.error('supply both original receipt folders or neither')
    from tools.thumbaudit.audit_ok_tips import fixtures
    data, _, witness = B.load()
    manifest = B.verify_export(a.working_export)
    wires = wire_record()
    if a.wire_results:
        require(fingerprint(wires) == fingerprint(receipts.extract(a.wire_results, a.rear_proof)),
                'wire evidence differs from original receipts')
    result = build(data, witness, manifest, wires)
    poses = fixtures(data, witness)
    outputs = {HERE / 'results.json': result, FIXTURES / 'fit_index.json': poses['pinch_index'],
               FIXTURES / 'round_ok_pose.json': poses['round_ok']}
    for path, record in outputs.items():
        if a.out:
            write(a.out / path.relative_to(B.ROOT), record)
        else:
            verify_report(read(path), record)
    print('416 inputs verified, 44 native + 12 display routes. Strict 10.85 failures:',
          ', '.join(result['failed_crossings']), 'Physical release held.')


if __name__ == '__main__':
    main()
