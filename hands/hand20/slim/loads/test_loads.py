"""python -m pytest slim/loads/test_loads.py, from the HAND20 root. No CAD needed."""
import copy
import hashlib
import json
from pathlib import Path

import numpy as np
import pytest
import trimesh

from slim import profile as P
from slim.loads import ledger as L
from slim.loads import statics as S

PARENT = {j.name: j.parent for j in P.joints()}
TIPS = {d: {'end': P.lengths(d)[2] - 2, 'palmar': -6.} for d in P.DIGITS}


@pytest.fixture(scope='module')
def manifest():
    """Drives and screws at their stations, one lump per group. Not real masses."""
    parts, F = [], P.frames()

    def add(name, link, T, local, group, material='stainless steel', **meta):
        parts.append(dict(name=name, link=link, center_mm=(T @ [*local, 1])[:3].tolist(), group=group,
                          material=material, process='buy', meta=meta, volume_mm3=100.,
                          pose_mode='rigid', builder='slim.test.build', stl=f'{name}.stl', quantity=1))
    for j in P.JOINTS:
        T, own = P.drive_frame(j), 'thumb' if 'thumb' in j else 'finger'
        for role, g, x in (('stator', 23.59, 0), ('rotor', 2.4, 8.5), ('contacts', .01, -9.5)):
            add(f'drive_{j}_{role}', j if role == 'rotor' else PARENT[j], T, (x, 0, 0), 'drive', role=role, mass_g=g)
        for i, yz in enumerate(L._pattern('output'), 1):
            add(f'{j}_rotor_screw_{i}', j, T, (9.5, *yz), own, mass_g=.05)
        for i, yz in enumerate(L._pattern('stator'), 1):
            add(f'{j}_ear_screw_{i}', PARENT[j], T, (0, *yz), 'palm' if PARENT[j] == 'palm' else own, mass_g=.06)
        add(f'{j}_lump', j, F[j], (1., 11., -.7), own, '7075-T6 aluminium')
    add('wrist_interposer', 'palm', np.eye(4), (3, 24, 3.6), 'electronics', 'FR-4')
    return dict(schema='hand20.export.v1', profile='slim', profile_schema=P.CONFIG['schema'],
                skeleton_sha256=L.skeleton_hash(), diagnostic=False, errors=[], units='mm', variant='mechanism',
                pose='neutral', joint_degrees=P.pose(), modules=list(L.MECHANISM), parts=parts,
                world_from_body={k: t.tolist() for k, t in F.items()})


@pytest.fixture(scope='module')
def model(manifest):
    return L.build(manifest['parts'], TIPS, True)


def test_good_export_is_accepted(manifest):
    assert L.check_header(manifest)
    L.check_stations({p['name']: p for p in manifest['parts']}, manifest['modules'])


@pytest.mark.parametrize('change,why', [
    (dict(profile=None), 'baseline'), (dict(skeleton_sha256='0'), 'stale'),
    (dict(profile_schema='hand20.slim.v0.1'), 'stale'), (dict(diagnostic=True), 'diagnostic'),
    (dict(errors=['x']), 'failed'), (dict(pose='rest'), 'neutral'), (dict(variant='organic'), 'bare'),
    (dict(modules=['fingers', 'thumb', 'drives']), 'missing'), (dict(units='m'), 'mm')])
def test_wrong_export_is_rejected(manifest, change, why):
    with pytest.raises(L.Rejected, match=why):
        L.check_header({**manifest, **change})


def test_partial_needs_the_flag_and_all_moving_modules(manifest):
    m = {**manifest, 'modules': ['fingers', 'thumb', 'drives'],
         'parts': [p for p in manifest['parts'] if p['group'] in ('finger', 'thumb', 'drive')]}
    assert L.check_header(m, partial=True) is False
    with pytest.raises(L.Rejected, match='required'):
        L.check_header({**m, 'modules': ['thumb', 'drives']}, partial=True)


@pytest.mark.parametrize('name,edit,why', [
    ('drive_ring_pip_stator', lambda p: p['center_mm'].__setitem__(0, p['center_mm'][0] - 5), 'off its Slim'),
    ('drive_ring_pip_rotor', lambda p: p.update(link='ring_mcp'), 'rides on'),
    ('little_dip_rotor_screw_5', lambda p: p.update(name='spare'), 'missing'),
    ('drive_thumb_ip_stator', lambda p: p['meta'].update(mass_g=30.), 'weighs')])
def test_mixed_parts_are_rejected(manifest, name, edit, why):
    parts = copy.deepcopy(manifest['parts'])
    edit(next(p for p in parts if p['name'] == name))
    with pytest.raises(L.Rejected, match=why):
        L.check_stations({p['name']: p for p in parts}, manifest['modules'])


def test_unknown_material_and_edited_mesh_are_rejected(tmp_path):
    with pytest.raises(L.Rejected, match='density'):
        L.grams(dict(name='x', material='mystery', meta={}, volume_mm3=1.))
    trimesh.creation.box((1, 1, 1)).export(tmp_path / 'a.stl')
    row = dict(name='a', link='palm', stl='a.stl', center_mm=[0, 0, 0],
               stl_sha256=hashlib.sha256((tmp_path / 'a.stl').read_bytes()).hexdigest())
    with pytest.raises(L.Rejected, match='hard tip'):      # mesh accepted, tips absent
        L.check_files(tmp_path, [row])
    with pytest.raises(L.Rejected, match='hard tip'):      # 0.15 mm NURBS quadrature drift accepted (< MESH_COM_MM)
        L.check_files(tmp_path, [{**row, 'center_mm': [0, 0, 0.15]}])
    with pytest.raises(L.Rejected, match='elsewhere'):     # >= MESH_COM_MM (0.25 mm) rejected
        L.check_files(tmp_path, [{**row, 'center_mm': [0, 0, 0.30]}])
    with pytest.raises(L.Rejected, match='elsewhere'):
        L.check_files(tmp_path, [{**row, 'center_mm': [0, 0, 1]}])
    (tmp_path / 'a.stl').write_bytes((tmp_path / 'a.stl').read_bytes() + b'0')
    with pytest.raises(L.Rejected, match='changed'):
        L.check_files(tmp_path, [row])


@pytest.mark.parametrize('label', S.POSES)
def test_moment_arms_match_finite_differences(model, label):
    """Virtual work: d(point)/dq and d(gravity work)/dq against the shared kinematics."""
    q, g, eps = S.POSES[label], np.array([2., -3., 6.]) / 7 * S.G, 1e-5
    for d in P.DIGITS:
        s = S.chain(d, q, model)
        for point, n in S.contacts(d, s['F'], TIPS, np.array([.01, .1, -.05])).values():
            local = np.linalg.solve(s['F'], [*point * 1000, 1])
            for i, j in enumerate(s['names']):
                x, w = [], []
                for sign in (1, -1):
                    F = P.frames({**q, j: q[j] + sign * np.degrees(eps)})
                    x.append((F[s['names'][-1]] @ local)[:3] / 1000)
                    w.append(sum(m * g @ S.world(F[k], c) for k, (m, c) in model.links.items()))
                torque = np.cross(s['a'][i], point - s['o'][i])
                assert np.allclose((x[0] - x[1]) / (2 * eps), torque, atol=1e-9)
                assert (w[0] - w[1]) / (2 * eps) == pytest.approx(np.cross(s['a'][i], s['h'][i]) @ g, abs=1e-8)


def test_soft_offsets(model):
    F = P.frames()['middle_dip']
    points = S.contacts('middle', F, TIPS)
    local = {k: np.linalg.solve(F, [*p * 1000, 1])[:3] for k, (p, _) in points.items()}
    assert local['end'] == pytest.approx([0, P.lengths('middle')[2], 0], abs=1e-9)
    assert local['pad'] == pytest.approx([0, P.lengths('middle')[2] - 8.5, -8], abs=1e-9)


def test_pinch_forces_are_equal_and_opposite(model):
    contacts, _ = S.reach_pinch_contacts()
    for f in P.FINGERS:
        rc = contacts[f'pinch_{f}']
        pa, pb = rc['witness_m']
        na, nb = -rc['normal_ft'], rc['normal_ft']
        assert np.allclose(na, -nb) and np.isclose(np.linalg.norm(nb), 1.)
        assert 0. < np.linalg.norm(pa-pb)*1000 <= .25
        assert np.allclose(np.cross(pa, na) + np.cross(pb, nb), 0., atol=1.e-10)
        assert np.allclose(1000*(pb-pa), rc['exact_gap_mm'] * nb)


def test_17mm_sphere_control_is_out_of_tolerance():
    for f in P.FINGERS:
        q = P.POSES[f'pinch_{f}']
        F = P.frames(q)
        a, b = S.pad_centre(f, F[f'{f}_dip']), S.pad_centre('thumb', F['thumb_ip'])
        (pa, na), (pb, nb) = (S.contacts(d, F[k], TIPS, o)['pinch'] for d, k, o in
                              ((f, f'{f}_dip', b), ('thumb', 'thumb_ip', a)))
        assert np.allclose(na, -nb)
        measured = S.sphere_control(q, f)
        assert measured['tolerance_mm'] == .6
        assert np.linalg.norm(pa-pb)*1000 == pytest.approx(measured['mismatch_mm'])
        assert measured['mismatch_mm'] >= .6 and not measured['tangent']


def test_worst_tilt_covers_sampled_gravity():
    rng = np.random.default_rng(1)
    u, h = np.array([0., .6, .8]), np.array([.02, -.01, .03])
    g = rng.normal(size=(20000, 3))
    g *= S.G / np.linalg.norm(g, axis=1)[:, None]
    seen = np.linalg.norm(np.cross(u, np.cross(h, g)), axis=1).max()
    assert seen <= S.worst_bend(u, h) + 1e-12 and seen == pytest.approx(S.worst_bend(u, h), rel=5e-3)


def test_straight_middle_by_hand(model):
    r = {(x['digit'], x['contact']): x for x in S.assess(model, reach_contacts={})['tips'] if x['pose'] == 'neutral'}
    row = r['middle', 'end']
    lever_m = sum(P.lengths('middle')) / 1000.0
    assert lever_m == pytest.approx(0.106987, abs=1e-9)
    assert row['rated_no_gravity_N'] == pytest.approx(.35 / lever_m) and row['rated_joint'] == 'middle_mcp'
    assert r['middle', 'pad']['rated_no_gravity_N'] == pytest.approx(.35 / (lever_m - .0085))
    assert row['40pct_N'] < row['60pct_N'] < row['rated_N'] < row['rated_no_gravity_N'] < row['peak_N']


def test_drive_sign(model):
    signs = {r['joint']: r['drive_sign'] for r in S.assess(model, reach_contacts={})['joints']}
    assert [j for j, s in signs.items() if s == 1] == ['thumb_opposition']


def test_section_properties_and_cantilever():
    from shapely import Polygon, box
    from slim.loads import sections as C

    hollow = Polygon(box(-3, -5, 3, 5).exterior, [box(-1, -2, 1, 2).exterior])
    A, x, z, J = C.properties([hollow])
    assert np.allclose([A, x, z], [52, 0, 0])
    assert np.allclose(J, np.diag([(6**3 * 10 - 2**3 * 4) / 12, (6 * 10**3 - 2 * 4**3) / 12]))
    # 1.25 x 14 web, 88 mm lever: both bending parts add at a corner.
    A, c, s, f = C.stress_per_newton([box(9.95, -7, 11.2, 7)], 7., np.array([10.575, 95., 0.]))
    assert np.allclose([A, *c], [17.5, 10.575, 7, 0])
    want = np.array([88 / (14 * 1.25**2 / 6), 1 / 17.5, 88 / (1.25 * 14**2 / 6)])
    assert np.isclose(s, np.linalg.norm(want)) and np.allclose(abs(f), want / s)


def _elec(name, link='palm', *, process='reference', material='FR-4', pose_mode='posed_world',
          builder='slim.electronics.build', group='electronics', volume_mm3=100., **meta):
    F = P.frames()
    return dict(
        name=name, link=link, body=link, center_mm=(F[link] @ [0, 0, 0, 1])[:3].tolist(),
        group=group, material=material, process=process, meta=meta, volume_mm3=volume_mm3,
        pose_mode=pose_mode, builder=builder, stl=f'reference/{name}.stl', quantity=1,
        body_from_stl=np.eye(4).tolist(), world_from_stl=F[link].tolist(),
    )


def test_posed_world_electronics_accepts_fixed_palm_and_explicit_references():
    F = P.frames()
    pcb = _elec('wrist_interposer', process='buy', material='FR-4', volume_mm3=1634.285,
                role='passive bench interposer')
    band = _elec('wrist_loom_band', process='cast', material='elastomer', volume_mm3=72.211,
                 role='saddle tie')
    keepout = _elec('interposer_j1', process='reference', material='connector keepout',
                    role='wrist', keepout=True)
    tap = _elec('tap_index_mcp', link='index_spread', process='reference',
                material='insulated tap envelope', role='rear tap', keepout=True)
    loom = _elec('loom_index_mcp', link='index_spread', process='reference',
                 material='four loose insulated wires', role='loom', deformable=True)
    for row in (pcb, band, keepout, tap, loom):
        L.check_part(row, F)
    # Fixed palm electronics also pass if a future assembly marks them rigid.
    L.check_part({**pcb, 'pose_mode': 'rigid'}, F)
    L.check_part({**band, 'pose_mode': 'rigid'}, F)

    model = L.build([pcb, band, keepout, tap, loom], TIPS, True)
    assert model.massed_parts == 2
    assert model.groups['electronics'] == pytest.approx(1634.285 * 1.85 / 1000 + 72.211 * 1.15 / 1000)
    assert model.skipped == ['interposer_j1', 'loom_index_mcp', 'tap_index_mcp']
    assert set(model.omitted_by_role) == {'loom', 'rear tap', 'wrist'}


@pytest.mark.parametrize('row,why', [
    # Moving non-reference posed_world part is forbidden.
    (_elec('moving_board', link='index_mcp', process='buy', role='sensor'), 'dynamic/moving'),
    # Unexpected non-reference posed_world part even on palm is forbidden.
    (_elec('mystery_pcb', link='palm', process='buy', role='extra'), 'unexpected posed_world'),
    # Non-electronics posed_world part (e.g. deformed cover or finger) is forbidden.
    (_elec('organic_skin', link='palm', process='cast', group='organic',
           builder='slim.organic.build'), 'outside slim.electronics'),
    # Deformable items can never be weighed or marked rigid.
    (_elec('loom_index_mcp', link='index_spread', process='buy', role='loom', deformable=True),
     'deformable'),
    (_elec('loom_index_mcp', link='index_spread', process='reference', pose_mode='rigid',
           role='loom', deformable=True), 'deformable'),
    # Keepouts can never be weighed.
    (_elec('interposer_j1', link='palm', process='buy', role='wrist', keepout=True), 'keepout'),
    (_elec('interposer_j1', link='palm', process='buy', pose_mode='rigid', role='wrist', keepout=True),
     'keepout'),
    # Unrecognized posed_world reference body is rejected.
    (_elec('stray_ref', link='palm', process='reference', role='unknown'), 'unrecognized'),
])
def test_posed_world_and_deformable_regressions_are_rejected(row, why):
    with pytest.raises(L.Rejected, match=why):
        L.check_part(row, P.frames())


def test_build_refuses_deformable_or_keepout_weighed_parts():
    deformable = _elec('bad_wire', link='palm', process='buy', deformable=True)
    keepout = _elec('bad_keepout', link='palm', process='buy', keepout=True)
    with pytest.raises(L.Rejected, match='deformable'):
        L.build([deformable], TIPS, True)
    with pytest.raises(L.Rejected, match='keepout'):
        L.build([keepout], TIPS, True)


def test_inconsistent_stl_transform_and_joint_limits_are_rejected(manifest):
    bad = _elec('wrist_interposer', process='buy', role='passive bench interposer')
    bad['world_from_stl'][0][3] += 0.5
    with pytest.raises(L.Rejected, match='transforms'):
        L.check_part(bad, P.frames())

    bad_limits = {**manifest, 'joint_limits_degrees': {j.name: list(j.limits) for j in P.joints()}}
    bad_limits['joint_limits_degrees']['middle_mcp'] = [0.0, 90.0]
    with pytest.raises(L.Rejected, match='joint limits'):
        L.check_header(bad_limits)


def test_a_a_52081_lacing_tape_normalization_advisory_and_strict_waxed_rejection():
    mat = 'waxed lacing tape (A-A-52081-C-3 Size 3, unconfirmed)'
    vol = 53.86916883614651
    band = _elec('wrist_loom_band', process='buy', material=mat, volume_mm3=vol, role='saddle tie')
    g, rho = L.grams(band)
    assert rho == 1.38
    assert g == pytest.approx(vol * 1.38 / 1000.0, abs=1e-9)

    # Generic or misleading "waxed" strings without A-A-52081 must stay strictly rejected.
    for bad in ('waxed lacing tape', 'waxed mystery cord', 'unconfirmed waxed band'):
        with pytest.raises(L.Rejected, match='no density'):
            L.grams(dict(name='wrist_loom_band', material=bad, meta={}, volume_mm3=vol))

    # Conflicting Finish C + "waxed" wording must surface a visible advisory on Model.
    m_conflict = L.build([band], TIPS, True)
    assert len(m_conflict.advisories) == 1
    assert 'Finish C' in m_conflict.advisories[0] and 'Finish B' in m_conflict.advisories[0]
    assert 'conservative solid-PET design estimate' in m_conflict.advisories[0]

    # Consistent Finish C wording emits no conflict advisory.
    clean = _elec('wrist_loom_band', process='buy',
                  material='braided polyester lacing tape (A-A-52081-C-3 Size 3, elastomer finish)',
                  volume_mm3=vol, role='saddle tie')
    m_clean = L.build([clean], TIPS, True)
    assert m_clean.advisories == ()


def test_h900_mcp_density_precedence_and_larger_total(manifest):
    g_h900, rho_h900 = L.grams(dict(name='middle_mcp_link', material='17-4PH H900 stainless steel',
                                    meta={}, volume_mm3=1000.0))
    g_steel, rho_steel = L.grams(dict(name='pin', material='Steel', meta={}, volume_mm3=1000.0))
    assert rho_h900 == pytest.approx(7.80) and g_h900 == pytest.approx(7.80)
    assert rho_steel == pytest.approx(7.90) and g_steel == pytest.approx(7.90)

    # Switching the four finger MCP links from 7075-T6 to 17-4PH H900 (~+71 g -> ~847 g) works cleanly.
    parts = copy.deepcopy(manifest['parts'])
    for p in parts:
        if p['name'] in {f'{f}_mcp_lump' for f in P.FINGERS}:
            p['material'] = '17-4PH H900 stainless steel'
            p['volume_mm3'] = 3600.0
    m = L.build(parts, TIPS, True)
    assert '17-4PH H900 stainless steel' in m.density_table
    assert m.density_table['17-4PH H900 stainless steel'] == pytest.approx(7.80)
    res = S.assess(m, reach_contacts={})
    assert res['wrist'][0]['mass_g'] > 600.0


RESULTS = Path(P.__file__).resolve().parent / 'reach' / 'results'


def test_reach_surface_pinch_contacts_virtual_work_and_staleness(model, tmp_path):
    rc, key = S.reach_pinch_contacts()
    assert key is not None
    assert set(rc) == {f'pinch_{d}' for d in P.FINGERS}
    res = S.assess(model, reach_contacts=rc)
    brief = S.summary(res, model, {'manifest_sha256': '0' * 64}, False,
                      reach_contacts=rc, reach_geometry_key=key)
    assert brief['reach_pinch_status'] == 'complete'
    assert set(brief['pinch']) == set(brief['pinch_surface']) == set(rc)
    assert not brief['rejected_reach_pinches'] and not brief['released']
    assert not any(r['contact'] == 'pinch' for r in res['tips'])
    S.write(tmp_path, res, brief)
    stored = json.loads((tmp_path / 'summary.json').read_text())
    eps = 1e-5
    for label, entry in rc.items():
        partner = label.split('_')[1]
        q, n_ft = S.POSES[label], entry['normal_ft']
        assert entry['pose_q'] == q
        assert np.isclose(np.linalg.norm(n_ft), 1.0)
        assert stored['pinch_surface'][label]['exact_gap_mm'] == entry['exact_gap_mm']
        assert stored['pinch'][label] == stored['pinch_surface'][label]['limiting']
        for d, n in ((partner, -n_ft), ('thumb', n_ft)):
            p = entry['witness_m'][int(d == 'thumb')]
            s = S.chain(d, q, model)
            local = np.linalg.solve(s['F'], [*p * 1000.0, 1.0])
            for i, j in enumerate(s['names']):
                x = []
                for sign in (1, -1):
                    F = P.frames({**q, j: q[j] + sign * np.degrees(eps)})
                    x.append((F[s['names'][-1]] @ local)[:3] / 1000.0)
                fd = float(((x[0] - x[1]) / (2 * eps)) @ n)
                ana = float(np.cross(s['a'][i], p - s['o'][i]) @ n)
                assert fd == pytest.approx(ana, abs=1e-8)
                arm = stored['pinch_surface'][label]['moment_arms_mm'][d][j]
                assert arm == pytest.approx(abs(ana)*1000, abs=.0011)


def edit_evidence(tmp_path, edit, refresh=True):
    # A negative control, always in the test directory. No existing ok=False row is made true.
    data = {k: json.loads((RESULTS/(k+'.json')).read_text()) for k in ('geometry','contacts','verify')}
    ring = next(r for r in data['verify'] if r['id'] == 'rest+fan>contact_ring+fan')
    edit(data, ring)
    for name in ('contacts', 'verify'):
        path = tmp_path / (name+'.json')
        path.write_text(json.dumps(data[name]))
        if refresh:
            data['geometry'][name+'_sha256'] = hashlib.sha256(path.read_bytes()).hexdigest()
    (tmp_path/'geometry.json').write_text(json.dumps(data['geometry']))


def test_rejected_fan_path_gates_ring_loads(model, tmp_path):
    edit_evidence(tmp_path, lambda doc,r:r.update(ok=False))
    with pytest.raises(L.Rejected, match='contact_ring'):
        S.reach_pinch_contacts(tmp_path)
    rc, rej, key = S.reach_pinch_contacts_detailed(tmp_path, strict=False)
    assert set(rc) == {'pinch_index', 'pinch_middle', 'pinch_little'}
    assert rej['pinch_ring']['gated'] and not rej['pinch_ring']['ok']
    assert rej['pinch_ring']['failed_paths'] == ['rest+fan>contact_ring+fan']
    partial = S.assess(model, reach_dir=tmp_path, allow_partial_reach=True)
    assert not any(r['pose'] == 'pinch_ring' and r['contact'].startswith('pinch') for r in partial['tips'])
    brief = S.summary(partial, model, {'manifest_sha256': '0' * 64}, False,
                      reach_contacts=rc, reach_geometry_key=key, rejected_reach_pinches=rej)
    assert brief['reach_pinch_status'] == 'partial_unqualified_pinches_gated'
    assert 'pinch_ring' not in brief['pinch_surface'] and 'pinch_ring' not in brief['pinch']
    assert 'pinch_ring' in brief['rejected_reach_pinches']


@pytest.mark.parametrize('edit,why', [
    (lambda d,r:d['contacts'].update(geometry='0'*64), 'stale contacts.json'),
    (lambda d,r:d['geometry']['source_sha256'].update({'slim/architecture/profile.json': '0'*64}), 'stale'),
    (lambda d,r:d['contacts']['poses']['pinch_ring']['ring'].__setitem__(1, 0.), 'contact angles'),
    (lambda d,r:d['verify'].remove(r), 'missing or duplicate'),
    (lambda d,r:r['touchdown']['finger'].update(lateral_deg=45.000001), 'invalid reach touchdown'),
    (lambda d,r:r['touchdown']['thumb'].update(pitch_deg=80.000001), 'invalid reach touchdown'),
    (lambda d,r:r['touchdown'].update(hard_core_gap_mm=.499999), 'invalid reach touchdown'),
    (lambda d,r:r['touchdown'].update(approach_deg=45.000001), 'invalid reach touchdown'),
    (lambda d,r:r['touchdown']['world_witness_mm'].reverse(), 'invalid reach touchdown'),
    (lambda d,r:r['touchdown']['thumb']['point_mm'].__setitem__(0, 0.), 'invalid reach touchdown'),
    (lambda d,r:r['lag']['signed']['thumb_lags']['gaps']['touch'].update(bound=0.), 'route evidence'),
    (lambda d,r:r['lag']['signed'].pop('fingers_lag'), 'route evidence'),
    (lambda d,r:r['reverse']['target'].update(bound=.4999), 'route evidence'),
    (lambda d,r:r.update(reverse_ok=False), 'route evidence'),
    (lambda d,r:next(x for x in d['verify'] if x['id'] == 'contact_ring>contact_little')
        ['reverse_touchdown']['thumb'].update(lateral_deg=45.01), 'invalid reach touchdown'),
])
def test_inconsistent_complete_evidence_rejected(tmp_path, edit, why):
    edit_evidence(tmp_path, edit)
    for strict in (True,False):
        with pytest.raises(L.Rejected, match=why):
            S.reach_pinch_contacts_detailed(tmp_path, strict=strict)


def test_unbound_files_rejected(tmp_path):
    edit_evidence(tmp_path, lambda d,r:r.update(ok=False), refresh=False)
    with pytest.raises(L.Rejected, match='evidence hash'):
        S.reach_pinch_contacts(tmp_path)
    (tmp_path/'contacts.json').unlink()
    with pytest.raises(L.Rejected, match='missing contacts'):
        S.reach_pinch_contacts_detailed(tmp_path, strict=False)
