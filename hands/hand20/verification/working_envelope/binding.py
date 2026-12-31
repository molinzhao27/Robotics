"""Read the sealed 416-part program and match its measurements to the neutral export."""
from __future__ import annotations

from pathlib import Path

import numpy as np

from slim import profile as P
from slim.architecture import motion_guard as G
from slim.reach import paths
from tools.working_hand import motion_reader
from tools.working_program import assemble, display, export_check, reader, synchronized
from tools.working_program.active import SKELETON, STAMP, WIRES
from tools.working_program.common import GUARD, TITLE, digest, read, require, verify
from tools.working_program.production_files import WORKING
from tools.working_program.sweep import ramp, vector

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
PROOF = HERE.parent / 'working416'
RELEASE = '696bce0fa6a28483e06f910e1e8b3313f636890a8177af33b9cecbc9f815acf7'
FAILED = 'near_ok>round_ok'
CONTACT = 'near_index>pinch_index'
PADS = ['plate_index_dip_cup', 'thumb_ip_pad']


def check_control(program, old):
    """Recover the measured thumb-late collision knot. Never add it to a route."""
    failure = program['refused_legs'][FAILED]
    case = old['signed']['-1']
    stage = case['stages'][1]
    require(set(program['refused_legs']) == {FAILED} and FAILED not in program['edges']
            and all('near_ok' not in r['nodes'] for r in program['routes'].values())
            and old['passed'] is False and failure['synchronized'] == 'clear'
            and failure['timing_holds'] == [dict(stress_percent=-10, stage=2, measurement=stage)]
            and stage['state'] == 'blocked' and stage['cause'] == 'contact'
            and stage['contact'] == dict(gap_mm=0., pair=PADS, t=1., kind='pads')
            and np.array_equal(case['q'], ramp(vector(old['q0']), vector(old['q1']), -1)),
            'missing or altered thumb-late contact')
    return dict(zip(P.JOINTS, case['q'][2], strict=True))


def load(proof=PROOF):
    """Replay evidence and exact signed vectors without running the native collision engine."""
    proof = Path(proof)
    require(Path(P.__file__).resolve().parents[1] == ROOT and
            Path(reader.__file__).resolve().parents[2] == ROOT, 'mixed source roots')
    require(digest(proof / 'release.json') == RELEASE, 'unrecognized 416 release')
    player = reader.load(proof)  # verifies every installed input, program source and evidence digest
    pins = read(proof / 'release.json')
    sealed = pins['evidence']
    data = read(proof / 'program256.json')
    require(digest(proof / 'program256.json') == sealed['program256.json']
            and player.paths() == list(data['routes']) and player.summary() == data['summary']
            and data['model'] == TITLE and data['manifest_sha256'] == WORKING['manifest.json']
            and data['wire_stamp'] == STAMP and data['motor_approval'] is False
            and data['physical_release'] is False and pins['physical_release'] is False
            and pins['motor_approval'] is False, 'program differs from measured legs')
    meta = read(proof / 'active.hinges.json')['identity']
    table = paths.load_table()
    require(assemble.native_paths(table, data['positions'], data['edges']) ==
            {k: r for k, r in data['routes'].items() if r['standard']}, 'changed native waypoints')
    # Check recorded edge vectors, terminal permissions and the signed reverse geometry.
    for group in ('display', 'contacts'):
        valid, held, controls = assemble.audit_batch(proof, group, data['positions'], meta,
                                                     sealed['active.hinges.json'])
        require(not held and all(data['edges'][k] == r for k, r in valid.items())
                and all(r['verdict'] == 'blocked' for r in controls.values()), 'signed legs ' + group)
    for start in ('neutral', 'open', 'personal', 'rest'):
        route = data['routes'][start + '>round_ok']
        require(route['standard'] is False and route['nodes'] == [start, display.ENTRY, 'round_ok']
                and [e['edge'] for e in route['legs']] == [start + '>ready_ok', display.TERMINAL]
                and [e['pad'] for e in route['legs']] == [None, 'index'], 'unregistered Round OK route')
    native, _ = synchronized.measurements(proof, sealed['native.synchronized.json'], meta)
    replay = read(proof / 'native_replay.json')
    rec = read(proof / 'native_readback.json')
    require(rec['clear'] == len(native['rows']) == 44 and rec['readbacks'] == 88 and rec['hinges'] == 20
            and rec['scene'] == data['scene'] == replay['scene']
            and rec['method'] == data['method'] == replay['method_sha256']
            and rec['manifest_sha256'] == data['manifest_sha256'] and rec['motor_approval'] is False
            and set(native['rows']) == set(replay['movements'])
            and {k.replace('contact_', 'pinch_') for k in native['rows']} ==
                {k for k, r in data['routes'].items() if r['standard']}, 'native route identity')
    for key, row in native['rows'].items():
        record = replay['movements'][key]
        route = data['routes'][key.replace('contact_', 'pinch_')]
        require(record['legs'] == route['legs'] and record['samples'] == row['guard']['samples']
                and record['angles_sha256'] == row['guard']['waypoints_sha256'], 'native replay ' + key)
    negative = check_control(data, display.original(proof, data['positions']))
    target = read(proof / 'targets.json')['round_ok']
    witness = target['pad_witness']
    require(witness['strict_contact_released'] is False and witness['load_qualified'] is False
            and witness['both_pad_angles'] is False and witness['thumb']['within_angles'] is False
            and witness['thumb']['pitch_deg'] > witness['limits_deg']['pitch'][1] == 80.
            and player.pose('round_ok')['q_deg'] == target['q'] != player.pose('pinch_index')['q_deg']
            and player.pose('pinch_index')['q_deg'] == P.pose('pinch_index') == P.pose('pinch'),
            'Round OK pitch hold or contact separation lost')
    for digit, tip in P.tips(target['q']).items():
        require(np.allclose(tip, target['tips_mm'][digit], rtol=0, atol=1e-9), 'tip frame ' + digit)
    return data, negative, witness


def verify_export(export, proof=PROOF):
    """Hash the real STEP, GLB, parent receipt and 416 STLs. Check neutral transforms and scene."""
    root = Path(export)
    verify(root, WORKING)
    m = read(root / 'manifest.json')
    parent = read(root / 'working_hand.json')
    rec = read(proof / 'native_readback.json')
    require(not motion_reader.identity_errors(m) and m['profile'] == 'slim'
            and parent['manifest_sha256'] == WORKING['manifest.json']
            and parent['parents'] == rec['parents'] and WORKING['working_hand.json'] == rec['parent_receipt_sha256'],
            'foreign assembly or parent receipt')
    report = dict(variant='working', manifest_sha256=WORKING['manifest.json'], parents=parent['parents'])
    export_check.check_pin(m, report)
    for part in m['parts']:
        path = (root / part['stl']).resolve()
        require(path.is_relative_to(root.resolve()) and digest(path) == part['stl_sha256'],
                'wrong assembly mesh ' + part['name'])
    items = [[p['name'], p['link'], p['stl_sha256'], np.round(p['world_from_stl'], 9).tolist()]
             for p in m['parts']]
    require(m['step_readback']['solids'] == 631 and all(rec[k] == v for k, v in report.items())
            and G._sha([SKELETON, items + [WIRES['slim/wiring/shapes.npz']]]) == rec['scene'],
            'unregistered mesh transforms or parent receipt')
    return m


def provenance(data):
    release = read(PROOF / 'release.json')
    sources = release['installed']
    return dict(mount=TITLE, variant='working', parts=416, skeleton_sha256=SKELETON,
                profile_file_sha256=sources['slim/architecture/profile.json'],
                working_manifest_sha256=data['manifest_sha256'], working_files_sha256=WORKING,
                core_manifest_sha256=data['parents']['bare_manifest_sha256'],
                plate_manifest_sha256=data['parents']['plate_manifest_sha256'],
                wire_stamp=STAMP, wire_shapes_sha256=WIRES['slim/wiring/shapes.npz'], guard_sha256=GUARD,
                scene_sha256=data['scene'], motion_method_sha256=data['method'],
                inventory_file_sha256=sources['tools/working_hand/motion_inventory.json'],
                allowlist_file_sha256=sources['tools/working_hand/motion_allowlist.json'],
                waypoints_sha256=data['waypoints_sha256'],
                contacts_sha256=sources['slim/reach/results/contacts.json'],
                release_sha256=RELEASE, program_sha256=release['evidence']['program256.json'])
