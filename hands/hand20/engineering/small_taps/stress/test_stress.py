"""Portable tests for engineering.small_taps.stress (little_pip_link pad stress comparison)."""
from __future__ import annotations

from pathlib import Path

import cadquery as cq
import numpy as np
import pytest

from engineering.fea import crosscheck
from engineering.small_taps.stress import pc_fea, study as S


def test_j1506_envelopes_and_7075_properties():
    mat = S.load_7075_properties()
    assert mat['E_MPa'] == 71700 and mat['nu'] == 0.33 and mat['yield_MPa'] == 372

    env = S.j1506_load_envelopes()
    for j in ('little_spread', 'little_mcp', 'little_pip'):
        lev_m = env[j]['lever_mm'] / 1000.0
        assert env[j]['rated_N'] == pytest.approx(0.35 / lev_m, abs=1e-2)
        assert env[j]['peak_N'] == pytest.approx(0.90 / lev_m, abs=1e-2)
    assert env['little_spread']['lever_mm'] > env['little_mcp']['lever_mm'] > env['little_pip']['lever_mm']


def test_cad_pad_geometry_section_reduction_and_sharp_step_detection():
    res = S.run_study()
    g = res['geometry']
    assert res['production_cad_changed'] is False
    assert g['added_volume_mm3'] == pytest.approx(3.934, abs=0.02)
    assert len(g['sharp_x_step_edges']) == 2
    assert all(e['length_mm'] == pytest.approx(3.718, abs=0.05) for e in g['sharp_x_step_edges'])

    by_y = {r['y_mm']: r for r in res['sections']}
    assert by_y[14.20]['pad_area_mm2'] > by_y[14.20]['base_area_mm2'] + 5.0
    assert by_y[14.20]['pad_MPa_per_N'] < by_y[14.20]['base_MPa_per_N']
    assert by_y[6.50]['pad_MPa_per_N'] > 5.0 * by_y[14.20]['pad_MPa_per_N']

    md = S.format_report(res)
    assert 'BUILD HOLD' in md and 'pc-only' in md.lower()
    assert '/Users/' not in md and '/home/' not in md


def test_pc_fea_region_masks_separate_seat_face_x075_and_x175_step():
    _, _, _, _, fillets = crosscheck.published(pc_fea.JOINT)
    pts = np.array([
        [pc_fea.SEAT, pc_fea.END + 0.1, 4.35],           # seat_face_x075 (X=0.75)
        [pc_fea.CANDIDATE_TOP, pc_fea.END, 4.35],        # pad_x_step_zone (X=1.75)
        [1.15, pc_fea.END + 0.1, 4.35],                  # pad_yz_blend & pad_tap_ligament
        [0.0, pc_fea.END + 1.5, 0.0],                    # seat_web
    ])
    regs = pc_fea.pad_and_root_regions(pts, fillets, pad_top_x=1.75, pad_r=1.24)
    # Seat-face X=0.75 and pad step X=1.75 MUST be cleanly separated (non-overlapping)
    assert regs['seat_face_x075'][0] and not regs['pad_x_step_zone'][0]
    assert regs['pad_x_step_zone'][1] and not regs['seat_face_x075'][1]
    assert regs['pad_yz_blend'][2] and regs['pad_tap_ligament'][2]
    assert regs['seat_web'][3]


def test_step_triple_anchored_alignment_hashing_and_provenance_guard(tmp_path: Path):
    base, _, _, _, _ = crosscheck.published(pc_fea.JOINT)
    p_plain = tmp_path / 'plain.step'
    cq.exporters.export(base, str(p_plain))

    sol, info = pc_fea.load_step_variant(p_plain, 'plain', base)
    assert info['anchored_frame_verified'] is True
    assert info['filename'] == 'plain.step'
    assert len(info['step_sha256']) == 64
    assert sol.Volume() == pytest.approx(base.Volume(), rel=1e-4)

    # Shifted STEP MUST be rejected by anchored frame validation
    shifted = base.translate((5.0, 0.0, 0.0))
    p_bad = tmp_path / 'shifted.step'
    cq.exporters.export(shifted, str(p_bad))
    with pytest.raises(ValueError, match='not anchored'):
        pc_fea.load_step_variant(p_bad, 'shifted', base)

    # Provenance guard MUST forbid counting legacy stress186 procedural data for the new STEP candidate
    legacy_doc = dict(geometry_source='procedural_legacy_83657505', input_steps={})
    with pytest.raises(ValueError, match='Refusing non-STEP evidence'):
        pc_fea.check_candidate_provenance(legacy_doc, {'plain': info['step_sha256']})

    # Matching STEP + profile provenance passes; mismatched STEP or stale pre-C profile fails
    prof = pc_fea.profile_provenance()
    assert len(prof['profile_sha256']) == 64
    good_doc = dict(geometry_source='external_step_triple', profile=prof, input_steps={'plain': info})
    assert pc_fea.check_candidate_provenance(
        good_doc, {'plain': info['step_sha256']}, expected_profile_sha256=prof['profile_sha256'],
    )['verified'] is True
    with pytest.raises(ValueError, match='SHA-256 mismatch'):
        pc_fea.check_candidate_provenance(good_doc, {'plain': '0' * 64})
    with pytest.raises(ValueError, match='Stale profile provenance'):
        pc_fea.check_candidate_provenance(
            good_doc, {'plain': info['step_sha256']}, expected_profile_sha256='e' * 64,
        )


def test_spatial_scale_probes_and_weighted_quantile():
    _, _, _, _, fillets = crosscheck.published(pc_fea.JOINT)
    pts = np.array([
        [1.75, pc_fea.END, 4.35],        # step_x175_r030, step_x175_r050, step_root_x180_225_box
        [2.20, pc_fea.END, 4.35],        # step_root_x180_225_box (not step_x175_r030)
        [pc_fea.SEAT, pc_fea.END, 4.35], # seat_x075_r030, seat_x075_r050, seat_x075_pad_box
        [1.20, pc_fea.END + 0.1, 4.35],  # tap_wall_past_seat
    ])
    probes = pc_fea.spatial_scale_probes(pts, fillets, pad_top_x=1.75, pad_r=1.24)
    assert probes['step_x175_r030'][0] and not probes['step_x175_r030'][1]
    assert probes['step_root_x180_225_box'][0] and probes['step_root_x180_225_box'][1]
    assert probes['seat_x075_r030'][2] and not probes['step_x175_r030'][2]
    assert probes['tap_wall_past_seat'][3]

    vals = np.array([10.0, 20.0, 30.0, 40.0])
    weights = np.array([1.0, 1.0, 1.0, 7.0])
    assert pc_fea._weighted_quantile(vals, weights, 0.50) == 40.0
    assert pc_fea._weighted_quantile(vals, weights, 0.25) == 30.0


def test_material_consistency_pc_fea_api_and_no_trimesh_in_pc_fea():
    mc = S.verify_material_consistency()
    assert mc['consistent'] is True
    assert mc['live_cad_material'] == '7075-T6 aluminium'
    assert mc['fea_material_key'] == '7075-T651'
    assert mc['sections_csv_materials'] == ['7075-T6 aluminium']

    # pc_fea.py must not import trimesh or engineering.small_taps.stress.study (PC root-fea/env portability)
    pc_src = Path(pc_fea.__file__).read_text(encoding='utf-8')
    assert 'import trimesh' not in pc_src
    assert 'from engineering.small_taps.stress import study' not in pc_src
    assert '/Users/' not in pc_src

    # Focused mesh sizing refines seat-face X=0.75 and X=1.75..2.25 root while keeping mid-body coarse
    _, _, _, _, fillets = crosscheck.published(pc_fea.JOINT)
    sz = pc_fea.make_size_fn(0.18, fillets, pad_top_x=1.75, pad_r=1.24)
    assert sz(1.75, pc_fea.END, pc_fea.Z_TAP) <= 0.14
    assert sz(2.25, pc_fea.END, pc_fea.Z_TAP) <= 0.14
    assert sz(pc_fea.SEAT, pc_fea.END, pc_fea.Z_TAP) <= 0.15
    assert sz(5.0, 11.0, 0.0) > 0.35
