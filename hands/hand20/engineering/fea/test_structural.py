"""Checks of the solver, native published steel fillets, load bookkeeping, and published results."""
import json
from pathlib import Path

import cadquery as cq
import numpy as np
import pytest

from slim.architecture import stack
from engineering.fea import crosscheck, fem, geometry as G, loads as L

HERE = Path(__file__).parent
E, NU = 197000., .272
D = fem.elasticity(E, NU)


@pytest.fixture(scope='module')
def strip():
    """Plate of the neck section, 14 x 1.25, long enough for beam theory."""
    return fem.mesh(cq.Solid.makeBox(1.25, 20, 14, (0, 0, -7)), lambda *_: 1.1)


def test_patch(strip):
    """A linear displacement field must give one exact constant stress."""
    H = np.array([[1., 2, 3], [4, 5, 6], [7, 8, 10]])*1e-5
    u = strip.xyz @ H.T
    e = (H + H.T)/2
    exact = D @ [e[0, 0], e[1, 1], e[2, 2], 2*e[0, 1], 2*e[1, 2], 2*e[0, 2]]
    s, scatter = fem.stress(strip, D, u)
    assert np.allclose(s, exact, atol=1e-7) and scatter.max() < 1e-7
    K, volume = fem.stiffness(strip, D)
    f = (K @ u.ravel() + K.T @ u.ravel() - K.diagonal()*u.ravel()).reshape(-1, 3)
    inside = np.setdiff1d(np.arange(len(strip.xyz)), strip.tri)
    assert volume == pytest.approx(1.25*20*14, rel=1e-9)
    assert abs(f[inside]).max() < 1e-7 if len(inside) else True


def test_cantilever(strip):
    """Surface stress and deflection of a clamped strip against beam theory."""
    root = fem.Patch.pick(strip, lambda p: p[:, 1] < 1e-6)
    end = fem.Patch.pick(strip, lambda p: p[:, 1] > 20 - 1e-6)
    M = 500.
    f = end.wrench((0, 0, 0), (0, 0, M), (0, 20, 0))
    K, _ = fem.stiffness(strip, D)
    fac = fem.Factor(K + root.springs(1e7))
    u, res = fac.solve(f)
    fac.close()
    s, _ = fem.stress(strip, D, u)
    x, y, z = strip.xyz.T
    mid = (x < 1e-6) & (abs(y - 10) < 2.5) & (abs(z) < 5)
    assert res.max() < 1e-7
    assert abs(s[mid, 1]).mean() == pytest.approx(6*M/(14*1.25**2), rel=.02)
    slope = np.linalg.norm(end.rigid(u, (0, 20, 0))[1])
    beam = M*20/(E*14*1.25**3/12)
    assert beam*(1 - NU**2)*.97 < slope < beam*1.02


def test_wrench_and_reaction(strip):
    end = fem.Patch.pick(strip, lambda p: p[:, 1] > 20 - 1e-6)
    F, M, p = (1., -2, 3), (40., 50, -60), (5., 130, 7)
    f, m = fem.resultant(strip.xyz, end.wrench(F, M, p), p)
    assert np.allclose(f, F) and np.allclose(m, M)


def test_rigid_body_load(strip):
    """A force on a tied rigid body must equal the same wrench on the face."""
    root = fem.Patch.pick(strip, lambda p: p[:, 1] < 1e-6)
    end = fem.Patch.pick(strip, lambda p: p[:, 1] > 20 - 1e-6)
    K, _ = fem.stiffness(strip, D)
    p, F = (0., 60, 0), np.array([3., 0, 0])
    A = fem.with_body(K + root.springs(1e6) + end.springs(1e7), *end.rigid_body(1e7, p))
    f = np.zeros(strip.dofs + 6)
    f[-6:-3] = F
    fac = fem.Factor(A)
    u = fac.solve(f)[0].ravel()
    fac.close()
    fac = fem.Factor(K + root.springs(1e6))
    v = fac.solve(end.wrench(F, (0, 0, 0), p))[0].ravel()
    fac.close()
    assert u[-6] == pytest.approx(end.rigid(v, p)[0][0], rel=.02)
    assert np.allclose(root.w @ root.displacement(u[:-6])*1e6, F, atol=1e-6)


def test_levers_and_split():
    p, n = L.tip_in_drive('middle_spread', 'press')
    assert np.allclose(p, (0, 130.987, 0), atol=1e-6) and np.allclose(n, (1, 0, 0))
    s = L.split(p, 5*n)
    assert s['face_moment_Nmm'] == pytest.approx(654.9, abs=.1) and abs(s['motor_torque_Nmm']) < 1e-6
    p, n = L.tip_in_drive('index_mcp', 'side')
    assert L.section(p, 10*n, 8.5, 1.25, 14)['thin_bending_MPa'] == pytest.approx(249.6, abs=1)


def test_published_steel_fillets_not_doubled():
    """Verify native R0.3 land + rolled R0.5/R1.00 palmar sweep (+ R1.35 exit) and published materials."""
    for joint, expected_mat, expects_rolled in (
        ('middle_mcp', '17-4PH H900', True),
        ('middle_pip', '7075-T651', True),
        ('middle_spread', '17-4PH H900', False),
    ):
        solid, _, mat_key, _, info = crosscheck.published(joint)
        assert solid.isValid()
        assert mat_key == expected_mat
        assert info['verified'] is True
        assert info['added_fillets'] is False
        assert info['sharp_arm_edges'] == 0
        assert info['arm_fillet_faces'] >= 1
        assert info['re_fuse_land_volume_delta_mm3'] < 1e-3
        if expects_rolled:
            assert info['rolled_torus_faces'] >= 1 and info['runout_cyl_faces'] >= 1
            assert info['native_arm_yz_r_mm'] == pytest.approx(1.0, abs=1e-4)


def test_geometry_is_the_contract():
    assert (stack.ROOT_BACK, stack.NECK_BACK, stack.FRONT, stack.FLANGE_R) == (9.55, 9.95, 11.2, 7.3)
    assert stack.ROOT_R == pytest.approx(6.57, abs=1e-5)
    box = G.contract(G.DRAWN).BoundingBox()
    assert box.xmax == pytest.approx(11.2, abs=1e-5) and box.zmax == pytest.approx(7.3, abs=1e-5)
    added = G.contract(G.BASE).Volume() - G.contract(G.DRAWN).Volume()
    assert 0 < added < 4
    assert G.barrel_gap(.8) == pytest.approx(.376, abs=.001)


def test_published_results():
    r = json.loads((HERE/'results.json').read_text())
    assert r['geometry_source']['land_diameter_mm'] == pytest.approx(13.14, abs=1e-4)
    assert r['release'] is False
    for link in r['published_links_10N']:
        expected_mat = '7075-T651' if link['joint'].endswith('_pip') else '17-4PH H900'
        assert link['part_material'] == expected_mat
        assert link['fillet_check']['verified'] is True and link['fillet_check']['added_fillets'] is False
        assert link['relative_residual'] < 1e-6 and link['force_balance_error'] < 1e-6
        assert link['mesh_volume_mm3'] == pytest.approx(link['cad_volume_mm3'], rel=2e-3)
    for c in r['published_contact_models']:
        assert c['relative_residual'] < 1e-6
        if c['friction'] == 'frictionless':
            assert c['converged'] is True
        if c['converged']:
            assert abs(c['axial_balance_N']) < 1e-4 and c['shear_balance_N'] < 1e-4
    sc = r['crosscheck_solver_published']
    assert max(sc['peak_difference'].values()) < 1e-3 and sc['displacement_field_difference'] < 1e-4
    for yoke in r['thumb']['yoke_fea']:
        assert yoke['relative_residual'] < 1e-6 and yoke['force_balance_error'] < 1e-6
        assert yoke['mesh_volume_mm3'] == pytest.approx(yoke['cad_volume_mm3'], rel=2e-3)
    assert len(r['little_dip_screening']) >= 2
    for ld in r['little_dip_screening']:
        assert ld['mesh_volume_mm3'] == pytest.approx(ld['cad_volume_mm3'], rel=2e-3)
        for case in ld['cases']:
            assert case['relative_residual'] < 1e-6 and case['force_balance_error'] < 1e-6


def test_r120_hashes_and_provisional_pinch_poses():
    """Bind the assembly and provisional pinch screening to the frozen R120 profile."""
    import hashlib
    from slim import profile as P
    r = json.loads((HERE/'results.json').read_text())
    root = Path(stack.__file__).parents[2]
    for rel, expected in r['inputs_sha256'].items():
        actual = hashlib.sha256((root/rel).read_bytes()).hexdigest()
        assert actual == expected, f'{rel} hash mismatch: {actual} != {expected}'
    assert r['inputs_sha256']['slim/architecture/profile.json'] == '065c7ac18f44363fc9144e2e4ec0b74dd28e2f8f62b390d5ad4f671f95edc6c5'
    skel_sha = hashlib.sha256(json.dumps(P.CONFIG, sort_keys=True).encode()).hexdigest()
    assert skel_sha == 'f73037e5c20567623caaef7aa307417fd6bacef3d74b0de211ba2c0d6f29072e'
    assert r['skeleton_config_sha256'] == skel_sha

    # Compare the provisional middle MCP cases with the 5 N side reach.
    reach_5s = next(c for c in r['bent_combined_gravity_cases'] if 'side 5N + gravity' in c['label'])
    pinch_blk = r['provisional_pinch_poses_vs_5N_side_reach']
    assert 'PROVISIONAL' in pinch_blk['status']
    pinch_cases = pinch_blk['middle_3d_fea_cases']
    assert len(pinch_cases) == 5
    for pc in pinch_cases:
        if pc['joint'] == 'middle_mcp':
            assert pc['peak_vm_MPa'] < reach_5s['peak_vm_MPa']


def test_no_private_paths_in_portable_fea():
    forbidden = ('/home/', '/mnt/', '/Users/', 'molinpc', 'mac-mini')
    for p in sorted(HERE.iterdir()):
        if p.is_file() and p.suffix in ('.py', '.md', '.json') and p.name != 'test_structural.py':
            txt = p.read_text(errors='ignore')
            for tok in forbidden:
                assert tok not in txt, f'Forbidden private path token {tok!r} in {p.name}'


def test_r120_input_boundary_and_wrench_conservation():
    from engineering.fea import r120 as r, r120_screen as sc
    from slim import profile as P
    report = json.loads((HERE/'results.json').read_text())
    assert report['inputs_sha256']['slim/thumb.py'] == 'c62b3e0c058dc9abf371126fabf0ef564e41d4e6a8c562e538b28abfc81c8817'
    assert report['inputs_sha256']['slim/profile.py'] == '85401675aad6b11430091d92f962a61e7e2d0baa33983d4d9cdffbec99c4dad1'
    assert r.fingerprint()['geometry_sha256'] == '5b62cd5d89d37b4805a94886587d9773322ae654663a7a739206cab823948a52'
    assert len(P.POSES) == 12 and P.pose('pinch') == P.pose('pinch_index')
    r.require_selected()
    assert np.allclose(r.REF[:3, 0], [-.5, .12052744095487, .85759730408675])
    assert np.linalg.norm(r.REF[:3, 3]) == pytest.approx(24.378)
    assert not any('thumb' in k for k in report['finger_reference']['files_sha256'])
    for name, pattern in [('rotor', stack.ROTOR_YZ), ('ear', stack.EAR_YZ)]:
        f, m = np.array([4., -2., 1.]), np.array([350., 81., -92.])
        demand = sc.screw_group(name, f, m)['demand_xyz_N']
        assert np.allclose(demand.sum(0), f)
        assert np.allclose(np.cross(np.column_stack((np.zeros(len(pattern)), pattern)), demand).sum(0), m)
    # The absent sixth station makes the rotor centroid eccentric.
    assert np.allclose(np.mean(stack.ROTOR_YZ, axis=0), [0., -1.02], atol=1e-10)


def test_r120_envelope_exact_principal_direction():
    from engineering.fea.r120_screen import spectrum
    rng = np.random.default_rng(256)
    unit = rng.normal(size=(16, 3, 6))
    lam, vec = spectrum(unit)
    peak = np.sqrt(lam[:, -1])
    assert np.allclose(fem.von_mises(np.einsum('ni,nij->nj', vec[:, :, -1], unit)), peak)
    for x in rng.normal(size=(48, 3)):
        vm = fem.von_mises(np.einsum('i,nij->nj', x/np.linalg.norm(x), unit))
        assert np.all(vm <= peak+1e-10)


def test_r120_canted_sections_and_neutral_stress():
    from engineering.fea import r120 as r
    report = json.loads((HERE/'results.json').read_text())
    thumb = report['thumb']
    assert {v['joint'] for v in thumb['yoke_fea']} == {r.CMC, 'thumb_opposition'}
    for row in thumb['yoke_fea']:
        assert row['thumb_py_sha256'] == report['inputs_sha256']['slim/thumb.py']
    solves = [v for v in thumb['yoke_fea'] if v['joint'] == r.CMC]
    assert len({v['h_mm'] for v in solves}) >= 2
    for v in solves:
        assert all(v[k] == x for k, x in r.fingerprint().items())
        assert v['material'] == '17-4PH H900'
        assert v['moment_balance_error_Nmm'] < 1e-5
        assert v['cad_volume_mm3'] == pytest.approx(1504.486853, abs=.001)
        assert v['gravity_mass_g'] == pytest.approx(v['mesh_volume_mm3'] * .0078)
        for key in ('land_step','cheek_transition','rear_web','web_lip','ear_clearance','seat_plate'):
            zone = v['zones'][key]
            assert 0 < zone['volume_rms_MPa'] <= zone['upper_7N_plus_any_g_MPa']
            assert np.linalg.norm(zone['direction_CMC']) == pytest.approx(1.)
    sections = thumb['sections_2N'][r.CMC]
    neck = next(s for s in sections if s['y'] == 6.58)
    assert neck['area_mm2'] == pytest.approx(14.*1.25, abs=1e-5)
    assert any(s['pieces'] > 1 and 'bending_MPa' not in s for s in sections)
    neutral = thumb['cmc_neutral']
    assert np.allclose(neutral['tip_CMC_mm'], [0., 82.7755176, -11.63334034])
    assert neutral['shaft_arm_singular_values_mm'][-1] < 1.e-8
    for sign in ('pull', 'push'):
        axial = neutral['cases'][f'axial_{sign}_10N']
        assert max(map(abs, axial['torque_Nmm'].values())) < 1.e-7
        assert axial['peak_vm_MPa'] > 0.
    for kind, joint in [('press', 'thumb_opposition'), ('side', 'thumb_cmc')]:
        rated = neutral['ratings'][kind]['350']
        assert rated['limiting_joint'] == joint and 0 < rated['force_N'] < 5
        case = neutral['cases'][kind+'_350Nmm_lim_'+joint]
        assert max(map(abs, case['torque_Nmm'].values())) == pytest.approx(350., abs=1e-6)
    fine = min(solves,key=lambda x:x['h_mm'])
    vm = fine['zones']['whole']['peak_vm_MPa']
    assert neutral['cases']['worst_5N']['peak_vm_MPa'] == pytest.approx(2.5*vm)
    assert neutral['cases']['worst_7N']['peak_vm_MPa'] == pytest.approx(3.5*vm)


def test_r120_numerical_gates():
    from engineering.fea import r120 as r
    thumb = json.loads((HERE/'results.json').read_text())['thumb']
    m = next(v for v in thumb['yoke_fea'] if v['joint']==r.CMC)
    for bad in ({'material':'7075-T651'}, {'geometry_sha256':'stale'},
                {'seat_area_mm2':0.}, {'moment_balance_error_Nmm':.1}):
        with pytest.raises(ValueError):
            r.validate({**m, **bad})
