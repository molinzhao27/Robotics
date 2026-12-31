"""Tests for passive_kit CLI (physical R120 L8 washer assembly, plate metrology and guards)."""
from __future__ import annotations

import hashlib
import json
import os
import re
import sys
from pathlib import Path

import numpy as np
import pytest
import trimesh

HERE = Path(__file__).resolve().parent
HAND20 = HERE.parents[1]
if str(HAND20) not in sys.path:
    sys.path.insert(0, str(HAND20))

from slim import profile as P
from tools.passive_kit import build as PK, compare_3mf as projects, plates, target


def _step_without_export_time(p: Path) -> bytes:
    """Remove only the OCCT FILE_NAME timestamp, leaving the geometry unchanged."""
    a = p.read_bytes().split(b'DATA;', 1)
    hdr, num = re.subn(rb"(?<=Shape Model',')\d{4}-\d\d-\d\dT\d\d:\d\d:\d\d", b'<EXPORT_TIME>', a[0])
    assert num == 1, (p.name, num)
    return hdr + b'DATA;' + a[1]


def _step_signature(path: Path) -> tuple[str, int]:
    """Keep all geometry IDs. Resolve only OCCT's variably ordered colour records."""
    raw = _step_without_export_time(path)
    rootkind = b'MECHANICAL_DESIGN_GEOMETRIC_PRESENTATION_REPRESENTATION'
    start = raw.find(b' = ' + rootkind)
    if start < 0:
        return hashlib.sha256(raw).hexdigest(), 0
    cut = raw.rindex(b'\n#', 0, start)
    records = raw[cut:].split(b';')
    assert records[-3:] == [b'\nENDSEC', b'\nEND-ISO-10303-21', b'\n']
    styles = dict(tuple(r.strip().split(b' = ', 1)) for r in records[:-3])
    assert len(styles) == len(records) - 3
    seen = set()

    def resolve(key):
        if key not in styles:
            return key
        seen.add(key)
        return re.sub(rb'#\d+', lambda m: resolve(m[0]), styles[key])

    roots = sorted(resolve(k) for k in styles if styles[k].startswith(rootkind))
    assert set(styles) == seen
    return hashlib.sha256(raw[:cut] + b'\n'.join(roots)).hexdigest(), len(roots)


def test_part_inventory_is_exact_23_hand_plus_1_gauge():
    hand = [
        *PK.MOCKUP_BODY_PARTS,
        *(f'passive_{d}_tip' for d in PK.SWEPT_TIP_DIGITS),
        *PK.TRUE_CUFF_WRIST_PARTS,
    ]
    assert len(hand) == 23
    assert len(set(hand)) == 23
    for excluded in ('wrist', 'stand', 'gauge', 'passive_cuff_shoe', 'true_cuff_coupon_base'):
        assert excluded not in hand
    assert not any(n.endswith(('_4_tip', '_4_short')) or 'drive' in n for n in hand)


def test_rejects_wrong_washer_placement_and_hardware_set(tmp_path: Path):
    # Reject standard DIN 125 M3 (OD 7.0 mm > Ø6.20 mm counterbore)
    with pytest.raises(ValueError, match='does not fit'):
        PK.validate_washer_spec({'id_mm': 3.2, 'od_mm': 7.0, 'thickness_mm': 0.50}, counterbore_id_mm=6.20)
    # Reject washer under nut or on wrist/spread
    with pytest.raises(ValueError, match='15 flexion socket HEADS only'):
        PK.validate_washer_spec(PK.DIN433_M3, placement='nut')
    with pytest.raises(ValueError, match='15 flexion socket HEADS only'):
        PK.validate_washer_spec(PK.DIN433_M3, placement='wrist')
    # Reject unknown hardware set
    with pytest.raises(ValueError, match='Unknown hardware_set'):
        PK.build_kit(tmp_path / 'bad', hardware_set='invalid-set')
    # Reject stale gauge / legacy tips in assembly.step
    with pytest.raises(ValueError, match='Invalid 23-part assembly inventory'):
        PK._export_and_verify_assemblies(tmp_path, [{'name': 'gauge'}], None, None, with_hardware=False)
    with pytest.raises(ValueError, match='Invalid 23-part assembly inventory'):
        PK._export_and_verify_assemblies(tmp_path, [{'name': 'index_4_tip'}], None, None, with_hardware=False)


def test_default_82_solid_washer_assembly_without_cache(tmp_path: Path):
    """Default revised-18-14-washer builds 23-solid + 82-solid STEPs with 59 verified fastener tags."""
    out = tmp_path / 'out'
    rc = PK.build_kit(out, export_step=True, with_hardware=True, hardware_set='revised-18-14-washer')
    assert rc == 0
    manifest = json.loads((out / 'manifest.json').read_text())
    assert manifest['schema'] == 'hand20.passive_kit.manifest.v4'
    assert manifest['target']['model'] == 'R120 L8'
    physical = manifest['target']
    assert (physical['roll_deg'], physical['lift_deg']) == (-120, 8)
    assert physical['thumb_axis_to_apex_mm'] == 28.396
    for label in ('physical_bores', 'step_bores'):
        for joint in ('CMC', 'MCP'):
            ears = physical[label][joint]
            assert len(ears) == 2
            assert {np.sign(e['ear_axial_mm']) for e in ears} == {-1, 1}
            assert max(e['offset_mm'] for e in ears) < 1.e-6
            assert max(e['direction_sine'] for e in ears) < 1.e-7
    plan = json.loads((out / 'reslice.json').read_text())
    assert plan == plates.layout(out)
    assert [p['project'] for p in plan['plates']] == [plates.PLATE4, plates.TIPS]
    assert [len(p['objects']) for p in plan['plates']] == [3, 5]
    assert all(p['min_brim_gap_mm'] >= 6 for p in plan['plates'])
    assert [o['name'] for o in plan['plates'][1]['objects']] == list(plates.FULL)
    assert [o['outer_brim_mm'] for o in plan['plates'][0]['objects']] == [3, 6, 3]
    assert manifest['reslice_sha256'] == hashlib.sha256((out / 'reslice.json').read_bytes()).hexdigest()
    for r in manifest['parts']:
        T = np.array(r['print_from_local'])
        assert np.linalg.det(T[:3, :3]) == pytest.approx(1.)
        assert np.allclose(T[:3, :3].T @ T[:3, :3], np.eye(3))
        if r['name'] in plates.FULL:
            m = trimesh.load(out / r['stl']).apply_transform(np.linalg.inv(T))
            d = r['name'].split('_')[1]
            assert np.allclose(m.bounds[:, 1], (-6.05, P.lengths(d)[2]), atol=1.e-4)
    assert 'v15' not in manifest['kit'].lower()
    instructions = (out / 'README.md').read_text()
    assert 'v15' not in instructions.lower()
    for phrase in ('Move the thumb first', 'Stop at first touch', 'Never use this sequence for motor control'):
        assert phrase in instructions
    plan['plates'][0]['objects'][1]['translate_mm'][0] += 2.
    layout_path = out / 'reslice.json'
    original = layout_path.read_bytes()
    try:
        layout_path.write_text(json.dumps(plan))
        with pytest.raises(ValueError, match='stale layout'):
            projects.checked_plan(out)
    finally:
        layout_path.write_bytes(original)
    live_profile_sha = hashlib.sha256((HAND20 / 'slim' / 'architecture' / 'profile.json').read_bytes()).hexdigest()
    live_skeleton_sha = hashlib.sha256(json.dumps(P.CONFIG, sort_keys=True).encode()).hexdigest()
    assert manifest['profile_sha256'] == live_profile_sha
    assert manifest['skeleton_sha256'] == live_skeleton_sha
    # Historic slim/mockup/inputs.json archive must remain untouched after live Option C build.
    import frames as MK
    assert MK.DATA['source']['sha256'] == '3fdec0ce035cdc95303b262168bad637825900c30dd35bb3f21c62804488e161'
    assert manifest['counts'] == {
        'active_hand_parts': 23,
        'separate_gauge_parts': 1,
        'total_stl_files': 24,
        'fastener_solids': 59,
        'total_assembled_solids': 82,
    }
    assert manifest['hardware_bom']['din433_m3_washers'] == 15
    assert manifest['hardware_bom']['long_screw_mm'] == 18
    assert manifest['hardware_bom']['short_screw_mm'] == 14

    asm = manifest['assemblies']['assembly_step']
    assert asm['verified_ok'] is True
    assert asm['readback_solids'] == 23

    hw = manifest['assemblies']['assembly_with_hardware_step']
    assert hw['verified_ok'] is True
    assert hw['readback_solids'] == 82
    assert hw['fastener_solids'] == 59
    assert hw['washer_count'] == 15
    assert hw['long_screw_count'] == 17
    assert hw['short_screw_count'] == 5
    assert hw['neutral_clashes'] == {}
    assert len(hw['fastener_tags']) == 59
    assert sum(t.endswith('_head_washer') for t in hw['fastener_tags']) == 15
    assert not any('wrist' in t or 'spread' in t or 'opposition' in t for t in hw['fastener_tags'] if t.endswith('_head_washer'))

    assert manifest['privacy_check']['clean'] is True
    assert not list(out.rglob('*.3mf'))
    assert not list(out.rglob('*.gcode'))

    if kit := os.environ.get('HAND20_PASSIVE_KIT'):
        reference = Path(kit)
        stls = sorted(p.relative_to(out) for p in out.rglob('*.stl'))
        steps = sorted(p.relative_to(out) for p in out.rglob('*.step'))
        assert len(stls) == 24 and len(steps) == 26
        for path in [*stls, 'README.md', 'bom.csv', 'fit.json', 'reslice.json']:
            assert (out / path).read_bytes() == (reference / path).read_bytes(), path
        for path in steps:
            assert _step_signature(out / path) == _step_signature(reference / path), path


def test_reject_superseded_hardware_and_mixed_output(tmp_path: Path):
    for hw_set in ('revised-18-14-bare', 'legacy-16-12'):
        with pytest.raises(ValueError, match='Unknown hardware_set'):
            PK.build_kit(tmp_path / hw_set, hardware_set=hw_set)
    stale = tmp_path / 'stale.stl'
    stale.write_text('stale')
    with pytest.raises(ValueError, match='empty kit directory'):
        PK.build_kit(tmp_path)
    assert stale.read_text() == 'stale'


def test_r120_requires_lift_before_roll_and_preserves_immutable_archive():
    PK._ensure_paths(HAND20)
    import frames as MK
    before = MK.DATA, MK.JOINTS, MK.POSES
    archive = MK.SNAPSHOT.read_bytes()
    assert hashlib.sha256(archive).hexdigest() == '72e9fa33c229a27f9b0ba41a2df7387b4cdbdcc5efbd498ba392e01b3215733d'
    with pytest.raises(ValueError, match='R120 L8'):
        target.registration(MK.DATA, MK)
    with pytest.raises(ValueError, match='lift before span'):
        with PK._use_live_mockup_frames(HAND20, MK) as live:
            ref = target.registration(live, MK)
            M = np.asarray(ref['cmc_from_mcp'])
            assert np.allclose(M[:3, 3], (0., 24.14075498, -3.39276186))
            assert np.allclose(M[:3, 0], (-.5, .120527441, .857597304))
            assert np.allclose(M, P._BY_NAME['thumb_mcp'].origin, rtol=0, atol=1.e-10)
            # A geometry with a rolled but horizontal fork must fail.
            MK.JOINTS['thumb_mcp']['origin'] = (MK.shift(y=24.378) @ MK.rot((0, 1, 0), -120)).tolist()
            target.registration(live, MK)
    assert all(a is b for a, b in zip(before, (MK.DATA, MK.JOINTS, MK.POSES)))
    assert MK.SNAPSHOT.read_bytes() == archive


def test_unchanged_bounding_box_and_volume_are_not_sufficient():
    # A keyed body and its mirror have the same volume and outside dimensions.
    m = trimesh.creation.box(extents=(8., 5., 4.)).apply_translation((0., 0., 2.))
    hole = trimesh.creation.cylinder(radius=.8, height=7.).apply_translation((2., 0., 2.))
    keyed = trimesh.boolean.difference([m, hole], engine='manifold')
    mirror = keyed.copy().apply_transform(np.diag((-1., 1., 1., 1.)))
    assert np.allclose(keyed.bounds, mirror.bounds) and keyed.volume == pytest.approx(mirror.volume)
    placed = keyed.copy().apply_translation((124., 130., 0.))
    assert projects.measure('keyed', keyed, placed)['match_ok']
    assert not projects.measure('keyed', keyed, mirror)['match_ok']


def test_project_units_and_matrices():
    from xml.etree import ElementTree
    tx = ElementTree.fromstring('<item transform="1 0 0 0 1 0 0 0 1 85 130 0"/>')
    assert np.array_equal(projects._matrix(tx)[:3, 3], [85., 130., 0.])
    for bad in ('-1 0 0 0 1 0 0 0 1 0 0 0', '1 0 0 0 1 0 0 0 1.25 0 0 0', '0 1 0 -1 0 0 0 0 1 0 0 0'):
        tx.set('transform', bad)
        with pytest.raises(ValueError, match='orientation'):
            projects._matrix(tx)


def test_plate_inventory_once():
    all_names = [n for group in projects.PLATE_PARTS.values() for n in group]
    wanted = {*PK.MOCKUP_BODY_PARTS, *PK.TRUE_CUFF_WRIST_PARTS, *plates.FULL, 'gauge'}
    assert len(all_names) == len(wanted) == 24 and set(all_names) == wanted
    assert len(projects.ACTIVE_PLATES) == 7
    assert all('short' not in p for p in projects.ACTIVE_PLATES)


@pytest.mark.skipif(not os.environ.get('HAND20_PASSIVE_KIT'), reason='set HAND20_PASSIVE_KIT for physical readback')
def test_reopened_bore_is_not_a_horizontal_or_a_roll_only_fork():
    import cadquery as cq
    PK._ensure_paths(HAND20)
    import frames as MK
    kit = Path(os.environ['HAND20_PASSIVE_KIT'])
    cross = cq.importers.importStep(str(kit / 'step' / 'thumb_2_cross.step')).val()
    assert cross.isValid() and len(cross.Solids()) == 1
    target.check_bores(cross, P._BY_NAME['thumb_mcp'].origin)
    for angle in (-120., MK.DATA['thumb_roll']):
        with pytest.raises(ValueError, match='physical MCP'):
            target.check_bores(cross, MK.shift(y=24.378) @ MK.rot((0, 1, 0), angle))

def test_3mf_nonmillimetre_and_nonprinting_models_are_rejected():
    from io import BytesIO
    from zipfile import ZipFile

    def model(unit, printing):
        doc = f'<model xmlns="{projects.CORE[1:-1]}" unit="{unit}"><build><item printable="{printing}"/></build></model>'
        data = BytesIO()
        with ZipFile(data, 'w') as z:
            z.writestr('3D/3dmodel.model', doc)
        return data

    with pytest.raises(ValueError, match='millimetres'):
        projects.read_plate(model('inch', 1))
    with pytest.raises(ValueError, match='nonprinting'):
        projects.read_plate(model('millimeter', 0))


def test_changed_bed_placement_is_detected():
    m = trimesh.creation.box(extents=(8., 5., 4.)).apply_translation((130., 130., 2.))
    plan = dict(translate_mm=[130., 130., 0.])
    assert projects.placement_error(m, plan) == 0.
    assert projects.placement_error(m.apply_translation((1., 0., 0.)), plan) == 1.

def test_live_shape_guard_ignores_pose_only_changes_but_detects_shifted_palm():
    import copy
    PK._ensure_paths(HAND20)
    import frames as MK
    with PK._use_live_mockup_frames(HAND20, MK) as live:
        test = copy.deepcopy(live)
        test['poses']['pinch_index']['thumb_ip'] = 11.
        assert target.registration(test, MK)['geometry_sha256'] == target.GEOMETRY_SHA256
        test['guard_xy'][3][1] += .01
        with pytest.raises(ValueError, match='geometry changed'):
            target.registration(test, MK)
