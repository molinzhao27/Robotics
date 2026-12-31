"""Fast guards: archived historic s0.2 kit integrity + live Option C (Rack197) CAD & negative controls."""
import csv
import hashlib
import json

import manifold3d as mf
import numpy as np
import pytest
from OCP.BRepClass3d import BRepClass3d_SolidClassifier
from OCP.gp import gp_Pnt
from OCP.StdFail import StdFail_NotDone
from OCP.TopAbs import TopAbs_IN, TopAbs_OUT

import cad as C
import export as E
import frames as K

CHECKS = json.loads((K.HERE / 'data/checks.json').read_text())
MANIFEST = json.loads((K.HERE / 'data/manifest.json').read_text())
FIST = json.loads((K.HERE / 'data/fist.json').read_text())
HISTORIC_S02_SOURCE_SHA = 'd73aa7af074587fc905ab4f84c4e8764977949ff74d59a5bb066e8f832b95b66'


def test_archived_s02_results_belong_together():
    """Committed inputs.json, stl/*.stl, and data/*.json are preserved intact as the historic s0.2 archive."""
    assert CHECKS['source_sha256'] == MANIFEST['source_sha256'] == FIST['source_sha256'] == HISTORIC_S02_SOURCE_SHA
    assert CHECKS['profile_sha256'] == FIST['profile_sha256'] == K.DATA['source']['sha256']
    assert CHECKS['skeleton_sha256'] == FIST['skeleton_sha256'] == K.DATA['source']['skeleton_sha256']
    # Updated Option C-parametrized cad.py intentionally differs from the historic archive hash.
    assert E.source_hash() != HISTORIC_S02_SOURCE_SHA


def test_every_section_ran_and_passed():
    assert set(CHECKS['summary']) == {'print', 'hinge', 'pose', 'screw', 'insert', 'thumb', 'slim', 'reach'}
    assert all(v['checked'] and not v['failed'] for v in CHECKS['summary'].values())
    assert CHECKS['summary']['pose']['checked'] == len(K.POSES)


def test_manual_fist_alternative_passed():
    for kind in ('full', 'short'):
        r = FIST[kind]
        assert not r['final_hits']
        assert all(v == 'clear' for v in r['curl'].values())
        assert all(s['reached_percent'] == 100 and not s['own_thumb_hits'] and s['least_gap_mm'] > 0 for s in r['thumb'])
        assert r['sloppy']['touching'] == 0
    assert FIST['least_margin_to_limit_deg'] >= 5.0
    assert (K.HERE / 'guide/fist.png').exists()


def test_stl_files_are_the_checked_ones():
    assert MANIFEST['source_sha256'] == 'd73aa7af074587fc905ab4f84c4e8764977949ff74d59a5bb066e8f832b95b66'
    for r in MANIFEST['parts']:
        assert r['stl_ok'] and r['step_ok'] and r['solid_ok']
        data = (K.HERE / 'stl' / f"{r['name']}.stl").read_bytes()
        assert hashlib.sha256(data).hexdigest() == r['stl_sha256']
    plate0 = (K.HERE / 'plate_0_test.3mf').read_bytes()
    assert hashlib.sha256(plate0).hexdigest() == '90177ccf1002202e52d66f01c1106994bc94490cd06262cf9cc12f84bae5ce6d'


def test_revised_pinches_have_no_non_tip_interference():
    poses = CHECKS['results']['pose']
    for name in ('pinch_index', 'pinch_middle', 'pinch_ring', 'pinch_little', 'pinch'):
        d = 'index' if name == 'pinch' else name.split('_')[1]
        assert not (set(poses[name]['full']['hits']) - {f'{d}_4_tip x thumb_4_tip'})
        assert not (set(poses[name]['short']['hits']) - {f'{d}_4_short x thumb_4_short'})
    assert not poses['pinch_little']['full']['hits']
    assert not poses['pinch_little']['short']['hits']
    assert poses['pinch_little']['routes']['fingers first'] == 'clear'
    assert poses['pinch_little']['routes']['thumb first'] == 'clear'


def test_plates_hold_every_part_once():
    placed = [n for names in E.PLATES.values() for n in names]
    assert sorted(placed) == sorted(C.makers())


def test_twenty_hinges_and_bom():
    screws = C.screws()
    assert {s.joint for s in screws if s.joint} == set(K.JOINTS) and len(K.JOINTS) == 20
    rows = list(csv.DictReader((K.HERE / 'bom.csv').open()))
    # Approved passive-hand BOM: 17 M3x18 (15 flexion + 2 wrist), 5 M3x14 (5 base pivots),
    # 0/4 M3x12 (optional stand only), 22/26 DIN 985 M3 locknuts, 15/15 DIN 433 M3 0.50 mm washers = 59 hand fasteners.
    assert 'M3 x 18' in rows[0]['item']
    assert (int(rows[0]['qty hand']), int(rows[0]['qty with stand'])) == (17, 17)
    assert int(rows[0]['qty with stand']) == sum(s.length == 18. for s in screws)
    assert sum(s.length == 16. for s in screws) == 0  # legacy 16 mm lengths removed from cad.screws()

    assert 'M3 x 14' in rows[1]['item']
    assert (int(rows[1]['qty hand']), int(rows[1]['qty with stand'])) == (5, 5)
    assert int(rows[1]['qty with stand']) == sum(s.length == 14. for s in screws)

    assert 'M3 x 12' in rows[2]['item'] and 'optional stand' in rows[2]['item'].lower()
    assert (int(rows[2]['qty hand']), int(rows[2]['qty with stand'])) == (0, 4)
    assert int(rows[2]['qty with stand']) == sum(s.length == 12. for s in screws)

    assert 'DIN 985' in rows[3]['item']
    assert (int(rows[3]['qty hand']), int(rows[3]['qty with stand'])) == (22, 26)
    assert int(rows[3]['qty with stand']) == len(screws)

    assert 'DIN 433' in rows[4]['item']
    assert (int(rows[4]['qty hand']), int(rows[4]['qty with stand'])) == (15, 15)
    assert int(rows[4]['qty with stand']) == sum(s.washer == 0.50 for s in screws)

    assert sum(int(r['qty hand']) for r in rows[:5]) == 59


def test_snapshot_and_live_option_c_parametrization():
    root = K.HERE.parents[1]
    if not (root / 'slim/profile.py').exists():
        pytest.skip('no live slim/ beside this folder')
    live = json.loads(json.dumps(K.read_slim(root)))
    # Historic s0.2 snapshot keeps baseline guard_4 (30.0, 31.0).
    assert C.guard_xy()[3] == (30.0, 31.0)
    # Live Option C (Rack197) pulls guard_4 from slim.palm.guard_xy() -> (30.0, 27.5).
    assert tuple(tuple(xy) for xy in live['guard_xy'])[3] == (30.0, 27.5)
    # Negative control: hardcoded baseline guard_4 must NOT match live Option C slim.palm.guard_xy().
    assert C.GUARD_XY_BASE[3] != tuple(live['guard_xy'][3])
    # Shared structural invariants between historic s0.2 and live Option C remain identical.
    assert live['thumb_roll'] == -120 and live['thumb_roll'] != K.DATA['thumb_roll']
    assert live['thumb_seat_cant_deg'] == 8
    for key in ('spread_offset', 'cmc_offset', 'drive_stack_x', 'tip_allowance', 'pip_derate'):
        assert live[key] == K.DATA[key]


def test_option_c_real_cad_palm_guard_screws_and_negative_controls():
    """Build real Option C CAD solids (palm, wrist, stand, little digit) and verify fit + negative controls."""
    root = K.HERE.parents[1]
    if not (root / 'slim/profile.py').exists():
        pytest.skip('no live slim/ beside this folder')
    live = json.loads(json.dumps(K.read_slim(root)))
    old_data, old_joints, old_poses = K.DATA, K.JOINTS, K.POSES
    try:
        K.DATA = live
        K.JOINTS = {j['name']: j for j in live['joints']}
        K.POSES = live['poses']

        assert C.guard_xy()[3] == (30.0, 27.5)

        # 1. Real Option C palm must build as a single valid watertight manifold solid.
        palm_s = C.palm()
        palm_m = E.mesh(palm_s)
        assert palm_s.isValid() and len(list(palm_s.clean().Solids())) == 1
        assert palm_m.is_watertight
        palm_mf = mf.Manifold(mf.Mesh(np.asarray(palm_m.vertices, np.float32), np.asarray(palm_m.faces, np.uint32)))
        assert palm_mf.status() == mf.Error.NoError

        # 2. Negative control NC1: guard_4 bore is drilled at Option C (30.0, 27.5), solid at old (30.0, 31.0).
        def state_at(x, y, z):
            return BRepClass3d_SolidClassifier(palm_s.wrapped, gp_Pnt(x, y, z), 1e-4).State()

        assert state_at(30.0, 27.5, C.BACK - 2.0) == TopAbs_OUT
        assert state_at(30.0, 31.0, C.BACK - 2.0) == TopAbs_IN
        assert state_at(-21.0, 44.0, C.BACK - 2.0) == TopAbs_OUT

        # 3. Negative control NC2: unshifted baseline OUTLINE_BASE breaks Option C dorsal chamfer
        #    while Option C palm_outline() succeeds watertight under the exact same construction.
        def _dorsal_blank(outline):
            s = C.plan(outline, C.FRONT, C.BACK, 4.)
            for n, T in C.base_frames().items():
                z = C.lap(n)
                sh = C.cz(C.DISC, z, 24.)
                if not n.startswith('thumb'):
                    sh = sh.fuse(C.box(-10.6, 10.6, -12, 0, z, 24.))
                s = s.fuse(C.place(sh, T).intersect(C.box(-C.B, C.B, -C.B, 2 * C.B, C.FRONT, C.BACK)))
            s = s.clean()
            rim_edges = [
                e for e in s.Edges()
                if abs(e.BoundingBox().zmin - C.BACK) < 1e-4 and abs(e.BoundingBox().zmax - C.BACK) < 1e-4
            ]
            assert s.isValid() and len(list(s.Solids())) == 1 and rim_edges
            return s, rim_edges

        s_good, rim_good = _dorsal_blank(C.palm_outline())
        ch_good = s_good.chamfer(1.6, None, rim_good)
        assert ch_good.isValid() and len(list(ch_good.clean().Solids())) == 1 and E.mesh(ch_good).is_watertight

        s_bad, rim_bad = _dorsal_blank(C.OUTLINE_BASE)
        try:
            ch_bad = s_bad.chamfer(1.6, None, rim_bad)
        except StdFail_NotDone:
            bad_fault_detected = True
        else:
            bad_fault_detected = not (
                ch_bad.isValid() and len(list(ch_bad.clean().Solids())) == 1 and E.mesh(ch_bad).is_watertight
            )
        assert bad_fault_detected, 'NC2 failed: unshifted OUTLINE_BASE unexpectedly produced a valid watertight chamfer'

        # 4. Option C little tip reaches 25.455 mm (+4.0 mm vs historic s0.2 21.455 mm)
        #    and follows the verified Option C silhouette (not the old stub bevel).
        assert 'tip_profile_c' in live and set(live['tip_profile_c']) == {'index', 'middle', 'ring', 'little'}
        ltip = C.piece('little_4_tip')
        lm = E.mesh(ltip.shape)
        assert abs(lm.bounds[1, 1] - live['lengths']['little'][2]) <= 0.05
        # At y=24.0 mm (near nose), Option C swept tip must match target palmar/dorsal within 0.25 mm
        # (old stub proxy was >4.0 mm proud palmar and >2.9 mm low dorsal).
        sec = lm.section(plane_origin=[0.0, 24.0, 0.0], plane_normal=[0.0, 1.0, 0.0])
        assert sec is not None and len(sec.vertices) > 0
        pts24 = np.asarray(sec.vertices, dtype=float)
        st24 = min(live['tip_profile_c']['little']['stations'], key=lambda r: abs(r[0] - 24.0))
        assert abs(float(pts24[:, 2].max()) - st24[1]) <= 0.25
        assert abs(float(pts24[:, 2].min()) - st24[2]) <= 0.25
        # Thumb tip stays on dorsal-down historic profile (unchanged).
        assert C.piece('thumb_4_tip').down.tolist() == C.DORSAL_DOWN.tolist()

        # 5. Real 3D boolean check: zero clash for BOM M3x18+0.5w / M3x14 / M3x18 / M3x12 screws on Option C.
        F = K.frames('neutral')
        W = {'palm': ('palm', palm_mf)}
        for name in ('wrist', 'stand', 'little_1_knuckle', 'little_2_proximal', 'little_3_middle', 'little_4_tip'):
            pc = C.piece(name)
            mm = E.mesh(pc.shape)
            assert mm.is_watertight
            W[name] = (
                pc.link,
                mf.Manifold(mf.Mesh(np.asarray(mm.vertices, np.float32), np.asarray(mm.faces, np.uint32)))
                .transform(np.asarray(F[pc.link])[:3]),
            )
        for sc in C.screws():
            if sc.link not in {v[0] for v in W.values()}:
                continue
            if sc.joint and sc.joint.split('_')[0] not in ('little',):
                continue
            bolt_s, nut_s = C.screw_solids(sc)
            bm, nm = E.mesh(bolt_s), E.mesh(nut_s)
            bolt_mf = mf.Manifold(mf.Mesh(np.asarray(bm.vertices, np.float32), np.asarray(bm.faces, np.uint32))).transform(np.asarray(F[sc.link])[:3])
            nut_mf = mf.Manifold(mf.Mesh(np.asarray(nm.vertices, np.float32), np.asarray(nm.faces, np.uint32))).transform(np.asarray(F[sc.link])[:3])
            for pn, (_, pm) in W.items():
                if not sc.name.startswith('stand') and pn == 'stand':
                    continue
                assert (pm ^ bolt_mf).volume() + (pm ^ nut_mf).volume() <= 1e-3
    finally:
        K.DATA, K.JOINTS, K.POSES = old_data, old_joints, old_poses


def test_hinge_axes_are_the_slim_axes():
    """Screw axis and joint axis coincide for all 20 joints."""
    F = K.frames('rest')
    for s in C.screws():
        if not s.joint:
            continue
        S, J, j = F[s.link] @ s.T, F[s.joint], K.JOINTS[s.joint]
        axis = J[:3, :3] @ np.array(j['axis'])
        assert abs(abs(axis @ S[:3, 2]) - 1) < 1e-9
        assert np.linalg.norm(np.cross(S[:3, 3] - J[:3, 3], axis)) < 1e-9


def test_manual_pinch_solver_importable_and_passive_only():
    """Passive manual pinch solver is scoped to slim/mockup and enforces [0.10, 0.40] mm stand-off band."""
    import manual_pinch as MP
    assert MP.TARGET_GAP_LO == 0.10 and MP.TARGET_GAP_HI == 0.40
    assert callable(MP.solve_one) and callable(MP.solve_all)
